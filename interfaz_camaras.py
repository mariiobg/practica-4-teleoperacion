"""Interfaz del operador con cámaras (v2, ui:=camaras). Lado del operador.

Diseño (petición del profesor: la interfaz anterior era demasiado técnica):
- Una cámara grande y tres pequeñas debajo. Por defecto la grande es la vista
  general; con un clic en una pequeña (o TAB) se intercambian.
- A la derecha, solo lo que hace falta para operar: estado, distancia de la
  pinza al objeto más cercano, pinza y avisos.
- El resto (posiciones, articulaciones, fuerzas, retardo) en secciones
  desplegables, cerradas por defecto. Solo puede haber una abierta.
- Con retardo, sobre las imágenes se dibuja la posición PREDICHA de la pinza
  (círculo amarillo), porque el vídeo llega tarde.
- Fuerza de contacto como barra que se llena (0-30 N): verde por debajo de
  5 N, ámbar hasta el límite del control de fuerza (15 N, marcado) y rojo
  por encima.
- En la cámara grande, un anillo sobre cada objeto; el objetivo (el más
  cercano, o el elegido con un clic en la imagen) en amarillo con su distancia.
- Ancho de banda (propuesta del profesor): botón ON/OFF en cada cámara
  pequeña (apagada = el robot la borra de Gazebo y no manda nada), tamaño de
  captura baja/media/alta, y medida de los KB/s de vídeo que llegan frente a
  lo que ocuparían sin comprimir. La configuración viaja en las órdenes.

Solo dibuja: lee el estado del nodo (TeleopP4V2) y la telemetría retardada.
"""
import math
import time

import os
# pygame no necesita OpenGL; con las variables PRIME de la NVIDIA a veces falla al crear
# la ventana («BadValue ... X_GLXCreateContext»). Así dibuja sin aceleración GL.
os.environ.setdefault('SDL_FRAMEBUFFER_ACCELERATION', '0')
import pygame

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = np = None

import camaras_gazebo as cg
try:
    from control_fuerza import F_MAX as F_LIMITE   # fuerza máxima que pide el control de fuerza
except ImportError:
    F_LIMITE = 15.0

FONDO = (20, 24, 30)
PANEL = (34, 40, 50)
PANEL_2 = (44, 52, 64)
TEXTO = (235, 239, 245)
SUAVE = (150, 160, 175)
AZUL = (112, 177, 246)
VERDE = (100, 210, 140)
ROJO = (240, 100, 100)
AMARILLO = (245, 205, 95)

ANCHO, ALTO = 1280, 800
GRANDE = pygame.Rect(12, 12, 880, 495)
Y_PEQ, ALTO_PEQ, HUECO = 517, 165, 9
ANCHO_PEQ = (GRANDE.w - 2 * HUECO) // 3
LADO = pygame.Rect(904, 12, ANCHO - 904 - 12, ALTO - 24)
DIST_MAX_BARRA = 0.30         # m: la barra de distancia está vacía a partir de aquí
F_MAX_BARRA = 30.0            # N: la barra de fuerza se llena del todo aquí
F_SUAVE = 5.0                 # N: por debajo, contacto suave (verde)

SECCIONES = ['Posición (Omni y robot)', 'Articulaciones', 'Fuerzas y háptica',
             'Retardo y compensación']


VENTANA_BW = 2.0              # s para medir el ancho de banda


class EstadoUI:
    def __init__(self):
        self.grande = 'principal'
        self.activas = set(cg.ORDEN)  # cámaras que pide el operador
        self.res = 'media'
        self.abierta = None          # índice de la sección desplegada
        self.rect_peq = {}           # nombre -> Rect de las miniaturas
        self.rect_onoff = {}         # nombre -> Rect del botón ON/OFF
        self.rect_res = {}           # 'baja'/'media'/'alta' -> Rect del botón
        self.rect_sec = []           # Rect de cada cabecera de sección
        self.fotos = {}              # nombre -> (Surface, t_captura)
        self.activas_robot = []      # las que el robot dice tener creadas
        self.pose_pinza = None
        self.historial = []          # (t, bytes jpeg, bytes crudos)
        self.escaladas = {}          # nombre -> (Surface original, tamaño, Surface escalada)
        self.t_grande = []           # instantes en que llegan fotos de la grande (fps)
        self.objetivo = None         # objeto elegido con clic (None = el más cercano)
        self.botones = {}            # acción -> Rect de los botones de abajo
        self.acciones = []           # acciones pulsadas, se aplican en dibujar()
        self.salir = False           # botón «Parar y salir»
        self.ha_movido = False       # para la guía de arranque
        self.fuentes = None          # fuentes propias, un punto más grandes que las de la v2
        self.marcas = []             # (nombre, (x, y), radio) de los objetos en la cámara grande

    # ---- lo que se manda al robot en cada orden
    def config(self):
        return {'activas': sorted(self.activas | {self.grande}), 'grande': self.grande,
                'res': self.res}

    # ---- telemetría (llamado por la v2 con cada paquete que llega): solo estado
    def recibir(self, cam):
        if not cam:
            return
        self.activas_robot = cam['activas']
        for nombre in list(self.fotos):
            if nombre not in self.activas_robot:
                del self.fotos[nombre]

    # ---- vídeo (se recoge en cada dibujo, a la frecuencia de la interfaz)
    def recibir_video(self, fotos):
        ahora = time.monotonic()
        for f in fotos:
            nombre = f['nombre']
            self.historial.append((ahora, len(f['jpeg']), f['crudos']))
            if nombre == self.grande:
                self.t_grande.append(ahora)
            img = cv2.imdecode(np.frombuffer(f['jpeg'], dtype=np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                continue
            rgb = np.ascontiguousarray(img[:, :, ::-1])
            s = pygame.image.frombuffer(rgb.tobytes(), (rgb.shape[1], rgb.shape[0]), 'RGB')
            self.fotos[nombre] = (s, f['t'])
            if f['pose'] is not None:
                self.pose_pinza = f['pose']

    def fps_grande(self):
        ahora = time.monotonic()
        self.t_grande = [t for t in self.t_grande if ahora - t < VENTANA_BW]
        return len(self.t_grande) / VENTANA_BW

    def ancho_banda(self):
        """(KB/s recibidos en JPEG, KB/s que serían sin comprimir)."""
        ahora = time.monotonic()
        self.historial = [h for h in self.historial if ahora - h[0] < VENTANA_BW]
        return (sum(h[1] for h in self.historial) / VENTANA_BW / 1024,
                sum(h[2] for h in self.historial) / VENTANA_BW / 1024)

    # ---- ratón y teclado
    def pequenas(self):
        return [n for n in cg.ORDEN if n != self.grande]

    def clic(self, pos):
        for accion, r in self.botones.items():
            if r.collidepoint(pos):
                self.acciones.append(accion)
                return
        for nombre, centro, radio in self.marcas:    # objeto en la cámara grande
            if math.dist(pos, centro) <= max(radio, 14):
                self.objetivo = None if self.objetivo == nombre else nombre
                return
        for nombre, r in self.rect_onoff.items():
            if r.collidepoint(pos):
                self.activas ^= {nombre}
                return
        for nombre, r in self.rect_peq.items():
            if r.collidepoint(pos):
                self.activas.add(self.grande)   # la que deja de ser grande sigue encendida
                self.grande = nombre
                return
        for res, r in self.rect_res.items():
            if r.collidepoint(pos):
                self.res = res
                return
        for i, r in enumerate(self.rect_sec):
            if r.collidepoint(pos):
                self.abierta = None if self.abierta == i else i
                return

    def siguiente_camara(self):
        self.activas.add(self.grande)
        self.grande = cg.ORDEN[(cg.ORDEN.index(self.grande) + 1) % len(cg.ORDEN)]


def texto(pant, fuente, msg, x, y, color=TEXTO):
    pant.blit(fuente.render(str(msg), True, color), (x, y))


def nombre_bonito(n):
    return n.replace('_teleop', '').replace('_', ' ').replace('pequena', 'pequeña').replace('movil', 'móvil').capitalize()


# ------------------------------------------------------------------ cámaras
def pose_y_fov(nombre, ui):
    if nombre == 'pinza':
        pp = ui.pose_pinza
        return (pp[0], pp[1], cg.FOV_PINZA) if pp else None
    _, pos, mira, fov = cg.FIJAS[nombre]
    return pos, cg.quat_mirar(pos, mira), fov


def dibujar_camara(pant, ui, nodo, nombre, rect, fuentes, grande):
    titulo, normal, peq = fuentes
    pygame.draw.rect(pant, PANEL, rect, border_radius=8)
    foto = ui.fotos.get(nombre)
    encendida = grande or nombre in ui.activas
    if not encendida:
        texto(pant, normal, 'Apagada', rect.x + 16, rect.centery - 22, SUAVE)
        texto(pant, peq, 'No se recibe nada de esta cámara', rect.x + 16, rect.centery + 4, SUAVE)
    elif foto is None:
        texto(pant, normal, 'Encendiendo...', rect.x + 16, rect.centery - 10, SUAVE)
    else:
        s, t_foto = foto
        # Escalar solo cuando llega un fotograma nuevo o cambia el tamaño (no en cada dibujo).
        previa = ui.escaladas.get(nombre)
        if previa is None or previa[0] is not s or previa[1] != rect.size:
            previa = (s, rect.size, pygame.transform.smoothscale(s, rect.size))
            ui.escaladas[nombre] = previa
        pant.blit(previa[2], rect.topleft)
        # Con retardo: posición predicha de la yema sobre la imagen (llega tarde).
        pose = pose_y_fov(nombre, ui)
        if nodo.yema_pred is not None and nodo.rtt > 0.0 and pose is not None:
            uv = cg.proyectar(nodo.yema_pred, *pose)
            if uv is not None:
                x, y = rect.x + uv[0] * rect.w, rect.y + uv[1] * rect.h
                if rect.collidepoint(x, y):
                    pygame.draw.circle(pant, AMARILLO, (int(x), int(y)), 12 if grande else 7, 2)
        if grande and pose is not None:
            marcar_objetos(pant, ui, nodo, rect, pose, peq)
        if time.monotonic() - t_foto > 1.5 + nodo.rtt:
            texto(pant, peq, 'imagen congelada', rect.right - 140, rect.bottom - 24, ROJO)
    if not grande:                         # botón ON/OFF
        b = pygame.Rect(rect.right - 52, rect.y + 8, 44, 22)
        ui.rect_onoff[nombre] = b
        pygame.draw.rect(pant, VERDE if encendida else PANEL_2, b, border_radius=11)
        texto(pant, peq, 'ON' if encendida else 'OFF', b.x + (11 if encendida else 9), b.y + 3,
              FONDO if encendida else SUAVE)
    # Etiqueta
    f = normal if grande else peq
    etiqueta = f.render(cg.titulo(nombre), True, TEXTO)
    fondo = pygame.Rect(rect.x + 8, rect.y + 8, etiqueta.get_width() + 12, etiqueta.get_height() + 4)
    pygame.draw.rect(pant, (0, 0, 0), fondo, border_radius=6)
    pant.blit(etiqueta, (fondo.x + 6, fondo.y + 2))
    if grande and nombre == 'pinza' and nodo.dist_cercano:
        d, _, obj = nodo.dist_cercano
        texto(pant, titulo, f'{nombre_bonito(obj)}: {max(0.0, d) * 100:.1f} cm',
              rect.x + 14, rect.bottom - 36, color_distancia(d))
    if grande:                             # borde: cercanía al objetivo
        t = nodo.tele
        if t is not None and t.get('contacto'):
            borde = ROJO
        elif nodo.dist_cercano:
            borde = color_distancia(nodo.dist_cercano[0])
        else:
            borde = AZUL
        pygame.draw.rect(pant, borde, rect, 4, border_radius=8)
    else:
        pygame.draw.rect(pant, PANEL_2, rect, 2, border_radius=8)


def marcar_objetos(pant, ui, nodo, rect, pose, fuente):
    """Anillo sobre cada objeto en la cámara grande (amarillo y con la distancia en
    el objetivo); guarda dónde está cada uno para poder elegirlo con un clic."""
    pos, quat, fov = pose
    arriba = cg.rotar((0.0, 0.0, 1.0), quat)
    ui.marcas = []
    objetivo = nodo.dist_cercano[2] if nodo.dist_cercano else None
    for obj in nodo.objetos:
        c = obj['centro']
        r3 = obj['radio'] if obj['tipo'] == 'esfera' else 0.6 * max(obj['tam'])
        uv = cg.proyectar(c, pos, quat, fov)
        uv2 = cg.proyectar([c[i] + r3 * arriba[i] for i in range(3)], pos, quat, fov)
        if uv is None or uv2 is None:
            continue
        x, y = rect.x + uv[0] * rect.w, rect.y + uv[1] * rect.h
        radio = max(10, math.hypot((uv2[0] - uv[0]) * rect.w, (uv2[1] - uv[1]) * rect.h) * 1.3)
        if not rect.collidepoint(x, y):
            continue
        ui.marcas.append((obj['nombre'], (x, y), radio))
        if obj['nombre'] == objetivo:
            d = nodo.dist_cercano[0]
            pygame.draw.circle(pant, AMARILLO, (int(x), int(y)), int(radio), 3)
            etq = fuente.render(f'{nombre_bonito(obj["nombre"])} · {max(0.0, d) * 100:.1f} cm',
                                True, TEXTO)
            caja = etq.get_rect(midbottom=(int(x), int(y - radio - 4))).inflate(10, 4)
            pygame.draw.rect(pant, (0, 0, 0), caja, border_radius=6)
            pant.blit(etq, etq.get_rect(center=caja.center))
        else:
            pygame.draw.circle(pant, (255, 255, 255), (int(x), int(y)), int(radio), 1)


# ------------------------------------------------------------------ panel lateral
def color_distancia(d):
    return ROJO if d < 0.01 else (AMARILLO if d < 0.05 else VERDE)


def color_fuerza(f):
    return VERDE if f < F_SUAVE else (AMARILLO if f < F_LIMITE else ROJO)


def tarjeta(pant, y, alto):
    r = pygame.Rect(LADO.x, y, LADO.w, alto)
    pygame.draw.rect(pant, PANEL, r, border_radius=8)
    return r


def dibujar_lado(pant, ui, nodo, fuentes):
    titulo, normal, peq = fuentes
    t = nodo.tele
    x = LADO.x + 14

    # Estado
    r = tarjeta(pant, LADO.y, 92)
    if nodo.homing:
        estado, col = 'Yendo a la posición inicial', AMARILLO
    elif nodo.mando_habilitado:
        estado, col = 'MOVIENDO', VERDE
    else:
        estado, col = 'PARADO', SUAVE
    texto(pant, titulo, estado, x, r.y + 10, col)
    texto(pant, peq, 'Mantén el botón del stylus para mover', x, r.y + 42, SUAVE)
    rtt = nodo.rtt * 1000
    texto(pant, peq, f'Retardo ida y vuelta: {rtt:.0f} ms' if rtt else 'Sin retardo', x, r.y + 64,
          AMARILLO if rtt else SUAVE)

    # Distancia
    r = tarjeta(pant, LADO.y + 100, 118)
    texto(pant, normal, 'Distancia pinza → ' + ('objetivo' if ui.objetivo else 'objeto'),
          x, r.y + 10, AZUL)
    if nodo.dist_cercano:
        d, _, obj = nodo.dist_cercano
        col = color_distancia(d)
        texto(pant, titulo, f'{max(0.0, d) * 100:.1f} cm', x, r.y + 38, col)
        texto(pant, normal, nombre_bonito(obj), x + 130, r.y + 42, TEXTO)
        barra = pygame.Rect(x, r.y + 80, r.w - 28, 14)
        pygame.draw.rect(pant, PANEL_2, barra, border_radius=7)
        lleno = 1.0 - min(1.0, max(0.0, d) / DIST_MAX_BARRA)
        if lleno > 0:
            pygame.draw.rect(pant, col, (barra.x, barra.y, int(barra.w * lleno), barra.h),
                             border_radius=7)
        if nodo.yema_pred is not None:
            texto(pant, peq, f'Altura sobre el suelo: {nodo.yema_pred[2] * 100:.1f} cm', x,
                  r.y + 96, SUAVE)
    else:
        texto(pant, normal, 'Sin datos del robot', x, r.y + 40, ROJO)

    # Fuerza de contacto (sensor de la muñeca, tarado, en base)
    r = tarjeta(pant, LADO.y + 226, 70)
    texto(pant, normal, 'Fuerza de contacto', x, r.y + 8, AZUL)
    barra = pygame.Rect(x, r.y + 42, r.w - 28, 14)
    fr = t['f_res'] if t is not None else None
    if fr is None:
        texto(pant, peq, 'Calibra el sensor sin tocar nada' if t is not None else 'Sin datos',
              x, r.y + 40, AMARILLO)
    else:
        pygame.draw.rect(pant, PANEL_2, barra, border_radius=7)
        f = math.sqrt(sum(c * c for c in fr))
        col = color_fuerza(f)
        texto(pant, normal, f'{f:.1f} N', barra.right - 62, r.y + 8, col)
        lleno = min(1.0, f / F_MAX_BARRA)
        if lleno > 0.005:
            pygame.draw.rect(pant, col, (barra.x, barra.y, max(8, int(barra.w * lleno)), barra.h),
                             border_radius=7)
        xm = barra.x + int(barra.w * F_LIMITE / F_MAX_BARRA)       # marca del límite
        pygame.draw.line(pant, TEXTO, (xm, barra.y - 3), (xm, barra.bottom + 2), 2)

    # Pinza y háptica
    r = tarjeta(pant, LADO.y + 304, 62)
    if t is not None and t.get('sujeto'):
        pinza, col = 'Sujetando objeto', VERDE
    elif nodo.pinza > 0.5:
        pinza, col = 'Cerrada', TEXTO
    else:
        pinza, col = 'Abierta', TEXTO
    texto(pant, normal, f'Pinza: {pinza}', x, r.y + 8, col)
    if nodo.pub_haptic is None:
        hap, col = 'no disponible', SUAVE
    elif nodo.haptica_armada:
        hap, col = 'activa', VERDE
    else:
        hap, col = 'apagada', SUAVE
    texto(pant, normal, f'Háptica: {hap}', x, r.y + 34, col)

    # Vídeo: tamaño de captura y ancho de banda
    r = tarjeta(pant, LADO.y + 374, 92)
    texto(pant, normal, 'Vídeo', x, r.y + 8, AZUL)
    ui.rect_res = {}
    bx = x + 70
    for res in ('baja', 'media', 'alta'):
        w, h = cg.RESOLUCIONES[res]
        b = pygame.Rect(bx, r.y + 6, 84, 26)
        ui.rect_res[res] = b
        sel = ui.res == res
        pygame.draw.rect(pant, AZUL if sel else PANEL_2, b, border_radius=6)
        etq = peq.render(f'{w}×{h}', True, FONDO if sel else SUAVE)
        pant.blit(etq, etq.get_rect(center=b.center))
        bx += 90
    kb, crudo = ui.ancho_banda()
    n = len(ui.activas | {ui.grande})
    texto(pant, peq, f'{n} cámara{"s" if n > 1 else ""} · {kb:.0f} KB/s · grande a '
          f'{ui.fps_grande():.0f} fps', x, r.y + 42)
    texto(pant, peq, f'Sin comprimir serían {crudo / 1024:.1f} MB/s' if crudo else '', x, r.y + 64,
          SUAVE)

    # Avisos (solo si hay)
    avisos = []
    if nodo.omni is None or time.monotonic() - nodo.t_omni > 0.5:
        avisos.append(('No llegan datos del Omni (¿está conectado?)', ROJO))
    if t is None:
        avisos.append(('Sin conexión con el robot', ROJO))
    else:
        if t.get('bloqueo') or t.get('contacto'):
            avisos.append(('Contacto con un objeto', ROJO))
        if t.get('aviso_tope'):
            avisos.append(('Brazo cerca de un tope', AMARILLO))
        if not t.get('tarado'):
            avisos.append(('Sensor de fuerza sin calibrar', AMARILLO))
        if t.get('error_tf') or nodo.error_tf:
            avisos.append(('Error de TF', ROJO))
    y = LADO.y + 474
    if avisos:
        r = tarjeta(pant, y, 12 + 24 * len(avisos))
        for i, (a, c) in enumerate(avisos):
            texto(pant, peq, '• ' + a, x, r.y + 8 + 24 * i, c)
        y = r.bottom + 8

    # Secciones desplegables
    ui.rect_sec = []
    fondo_pant = LADO.bottom
    for i, nombre in enumerate(SECCIONES):
        cab = pygame.Rect(LADO.x, y, LADO.w, 30)
        ui.rect_sec.append(cab)
        abierta = ui.abierta == i
        pygame.draw.rect(pant, PANEL_2 if abierta else PANEL, cab, border_radius=8)
        texto(pant, peq, ('▾ ' if abierta else '▸ ') + nombre, x, cab.y + 6,
              TEXTO if abierta else SUAVE)
        y = cab.bottom + 4
        if abierta:
            lineas = contenido_seccion(i, nodo)
            alto = min(fondo_pant - y - 34 * (len(SECCIONES) - i - 1), 10 + 20 * len(lineas))
            caja = pygame.Rect(LADO.x, y, LADO.w, max(0, alto))
            pygame.draw.rect(pant, PANEL, caja, border_radius=8)
            clip = pant.get_clip()
            pant.set_clip(caja)
            for k, (lin, col) in enumerate(lineas):
                texto(pant, peq, lin, x, caja.y + 6 + 20 * k, col)
            pant.set_clip(clip)
            y = caja.bottom + 4



def fmt(v, d=3, u=' m'):
    return '  '.join(f'{c:+.{d}f}' for c in v) + u if v is not None else 'sin datos'


def contenido_seccion(i, nodo):
    t = nodo.tele
    if i == 0:
        return [('Omni (local):', AZUL), (fmt(nodo.omni), TEXTO),
                ('Pinza del robot (remoto):', AZUL),
                (fmt(t['yema'] if t else None), TEXTO),
                ('Extremo (end_effector_link):', AZUL),
                (fmt(t['ee'] if t else None), TEXTO),
                ('Pinza predicha (con retardo):', AZUL),
                (fmt(nodo.yema_pred) if nodo.rtt > 0 else '-', AMARILLO)]
    if i == 1:
        q = t['q'] if t is not None and t['q'] else None
        if not q:
            return [('Sin datos', ROJO)]
        return [(f'Articulación {k + 1}:  {math.degrees(v):+7.1f}°', TEXTO) for k, v in enumerate(q)]
    if i == 2:
        fr = t['f_res'] if t is not None else None
        n = math.sqrt(sum(c * c for c in fr)) if fr is not None else None
        return [('Fuerza del entorno (base):', AZUL),
                (fmt(fr, 1, ' N') if fr is not None else 'sin calibrar', TEXTO),
                (f'Módulo: {n:.1f} N' if n is not None else '', TEXTO),
                ('Fuerza en la muñeca (sensor):', AZUL),
                (fmt(t['f_raw'] if t else None, 1, ' N'), TEXTO),
                (f'Modo háptico (M): {nodo.modo_efectivo()}', TEXTO),
                (f'Fuerza al Omni: {math.sqrt(sum(c * c for c in nodo.fuerza_publicada)):.2f} N'
                 f' (máx {nodo.fmax:.2f})', TEXTO)]
    edad = (time.monotonic() - t['t_envio']) * 1000 if t is not None else None
    return [(f'Ida {nodo.canal_ida.retardo_ms} ms · vuelta {nodo.canal_vuelta.retardo_ms} ms', TEXTO),
            (f'Jitter {nodo.canal_ida.jitter_ms:.0f} ms · pérdidas {nodo.canal_ida.perdida:.0%}', TEXTO),
            (f'Edad de la telemetría: {edad:.0f} ms' if edad is not None else 'Sin telemetría', TEXTO),
            (f'Velocidad máx.: {nodo.v_max:.2f} → {nodo.v_max_efectiva:.3f} m/s', TEXTO),
            ('+/- cambia el retardo', SUAVE)]


# ------------------------------------------------------------------ principal
# ------------------------------------------------------------------ botones y guía
BOTONES = [('home', 'Posición inicial', 'I'), ('orientar', 'Pinza hacia abajo', 'O'),
           ('tarar', 'Calibrar sensor', 'B'), ('haptica', 'Háptica', 'H'),
           ('salir', 'Parar y salir', 'Esc')]


def aplicar_acciones(ui, nodo):
    """Botones pulsados con el ratón: hacen lo mismo que su tecla."""
    for a in ui.acciones:
        if a == 'home':
            nodo.iniciar_home()
        elif a == 'orientar':
            nodo.orientar = not nodo.orientar
        elif a == 'tarar':
            nodo.tarar()
        elif a == 'haptica':
            nodo.alternar_haptica()
        elif a == 'salir':
            ui.salir = True
    ui.acciones = []


def pasos_guia(ui, nodo):
    """[(texto, hecho)] de la guía de arranque."""
    t = nodo.tele
    pasos = [('Posición inicial', t is not None and not nodo.homing),
             ('Calibrar sensor (sin tocar nada)', t is not None and bool(t.get('tarado')))]
    if nodo.pub_haptic is not None:
        pasos.append(('Activar háptica', nodo.haptica_armada))
    pasos.append(('Mantén el botón del stylus para mover', ui.ha_movido))
    return pasos


def dibujar_franja(pant, ui, nodo, fuentes):
    """Botones grandes debajo de las cámaras y, debajo, la guía de arranque."""
    titulo, normal, peq, fboton = fuentes
    y = Y_PEQ + ALTO_PEQ + 12
    ancho = (GRANDE.w - 4 * 8) // 5
    activo = {'home': nodo.homing, 'orientar': nodo.orientar,
              'tarar': nodo.tele is not None and bool(nodo.tele.get('tarado')),
              'haptica': nodo.haptica_armada}
    ui.botones = {}
    for k, (accion, etiqueta, tecla) in enumerate(BOTONES):
        r = pygame.Rect(GRANDE.x + k * (ancho + 8), y, ancho, 40)
        ui.botones[accion] = r
        deshabilitado = accion == 'haptica' and nodo.pub_haptic is None
        if accion == 'salir':
            fondo, color = (90, 40, 46), TEXTO
        elif activo.get(accion):
            fondo, color = AZUL, FONDO
        else:
            fondo, color = PANEL, SUAVE if deshabilitado else TEXTO
        pygame.draw.rect(pant, fondo, r, border_radius=8)
        etq = fboton.render(etiqueta, True, color)
        pant.blit(etq, etq.get_rect(midleft=(r.x + 12, r.centery)))
        tk = peq.render(tecla, True, FONDO if activo.get(accion) else SUAVE)
        if 12 + etq.get_width() + 10 + tk.get_width() + 10 <= r.w:   # tecla solo si cabe
            pant.blit(tk, tk.get_rect(midright=(r.right - 10, r.centery)))
    # Guía de arranque (se esconde cuando está todo hecho)
    y += 54
    pasos = pasos_guia(ui, nodo)
    if all(h for _, h in pasos):
        texto(pant, peq, 'Clic en una cámara pequeña para verla en grande  ·  clic en un objeto '
              'de la imagen para fijarlo como objetivo', GRANDE.x, y + 4, SUAVE)
        return
    x = GRANDE.x
    etq = normal.render('Para empezar:', True, AZUL)
    pant.blit(etq, (x, y))
    x += etq.get_width() + 12
    actual = next(i for i, (_, h) in enumerate(pasos) if not h)
    for i, (paso, hecho) in enumerate(pasos):
        if hecho:
            msg, col, f = '✓ ' + paso, VERDE, peq
        elif i == actual:
            msg, col, f = '→ ' + paso, AMARILLO, normal
        else:
            msg, col, f = '○ ' + paso, SUAVE, peq
        etq = f.render(msg, True, col)
        pant.blit(etq, (x, y + (0 if f is normal else 2)))
        x += etq.get_width() + 8
        if i < len(pasos) - 1:
            sep = peq.render('›', True, SUAVE)
            pant.blit(sep, (x, y + 2))
            x += sep.get_width() + 8


def dibujar(pant, nodo, fuentes, ui):
    if ui.fuentes is None:                 # letra un punto más grande que la v2 clásica
        ui.fuentes = (pygame.font.SysFont('dejavusans', 22, bold=True),
                      pygame.font.SysFont('dejavusans', 18),
                      pygame.font.SysFont('dejavusans', 15),
                      pygame.font.SysFont('dejavusans', 16))
    fuentes = ui.fuentes
    aplicar_acciones(ui, nodo)
    ui.ha_movido = ui.ha_movido or nodo.mando_habilitado
    canal = nodo.canal_video
    canal.retardo_ms = nodo.canal_vuelta.retardo_ms     # mismo retardo que la telemetría
    ui.recibir_video(canal.recibir(time.monotonic()))
    pant.fill(FONDO)
    dibujar_camara(pant, ui, nodo, ui.grande, GRANDE, fuentes[:3], True)
    ui.rect_peq = {}
    ui.rect_onoff = {}
    for k, nombre in enumerate(ui.pequenas()):
        r = pygame.Rect(GRANDE.x + k * (ANCHO_PEQ + HUECO), Y_PEQ, ANCHO_PEQ, ALTO_PEQ)
        ui.rect_peq[nombre] = r
        dibujar_camara(pant, ui, nodo, nombre, r, fuentes[:3], False)
    dibujar_lado(pant, ui, nodo, fuentes[:3])
    dibujar_franja(pant, ui, nodo, fuentes)
    pygame.display.flip()

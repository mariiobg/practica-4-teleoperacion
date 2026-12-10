"""Cámaras de Gazebo para la interfaz de la v2 (ui:=camaras). Lado del robot.

Crea en Gazebo hasta cuatro modelos estáticos e invisibles con un sensor de
cámara y recibe sus imágenes por gz.transport (sin ROS ni ros_gz_bridge):

- principal: picada desde la derecha del robot (lado −Y), ve el brazo entero.
- eje_x:     desde el eje +X mirando al robot (plano Y-Z).
- eje_y:     desde el eje +Y mirando al robot (plano X-Z).
- pinza:     en end_effector_link mirando hacia donde apunta la pinza; su pose
             se actualiza con /world/<mundo>/set_pose siguiendo la TF.

Ahorro de ancho de banda (propuesta del profesor, 2026-12-10). El operador
manda en sus órdenes (canal de ida, con retardo) qué cámaras quiere, cuál va
en grande y el tamaño de captura:
- Una cámara apagada se BORRA de Gazebo: deja de dibujarse y de publicar su
  topic. Al encenderla se vuelve a crear.
- El tamaño de captura (baja/media/alta) es el del sensor: al cambiarlo se
  vuelven a crear las cámaras.
- Al operador solo se mandan fotogramas NUEVOS, en JPEG. La grande va a
  tamaño completo y a la frecuencia del sensor; las pequeñas a mitad de
  tamaño y a HZ_MINI.
- Las llamadas a servicios de Gazebo (crear, borrar, mover la cámara de la
  pinza) van en un PROCESO aparte: gz.transport no suelta el GIL mientras
  espera la respuesta (medido: otro hilo pasa de 944 a 10 vueltas/s) y, desde
  un hilo, congelaba la interfaz y el control 1-2 s cada poco.
- Cada fotograma se manda EN CUANTO llega de Gazebo, por un canal de vídeo
  propio con el mismo retardo que la telemetría (no espera al paquete de
  telemetría de 20 Hz, que con cámaras a otra frecuencia daba tirones).

Requisitos (comprobado el 2026-12-10 en un portátil con RTX 3050):
- GPU NVIDIA en el contenedor (ver lanzar_sim_camaras.sh).
- Lanzar Gazebo con `lanzar_sim_camaras.sh` (el mundo y el robot cargan cada
  uno su sistema Sensors y, con una cámara, Gazebo se cae).
"""
import json
import math
import queue
import subprocess
import sys
import threading
import time

try:
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.pose_pb2 import Pose
    from gz.transport13 import Node as NodoGz
    DISPONIBLE = True
except ImportError:          # sin bindings de gz (p. ej. fuera de la docker)
    DISPONIBLE = False
try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = np = None

RESOLUCIONES = {'baja': (320, 180), 'media': (640, 360), 'alta': (960, 540)}
HZ = 30                      # frecuencia del sensor (y de la cámara grande)
HZ_MINI = 5                  # frecuencia con la que se mandan las pequeñas
CALIDAD_JPEG = 70
HZ_POSE_PINZA = 20
# Cámara de la pinza respecto a end_effector_link: un poco por delante de la
# base de la pinza, mirando a lo largo de su eje z (hacia donde apunta).
OFFSET_PINZA = (0.0, 0.0, 0.03)

# nombre -> (título, posición, punto al que mira, campo de visión horizontal en rad)
FIJAS = {
    'principal': ('Vista general', (0.55, -1.30, 1.05), (0.32, 0.0, 0.30), 1.0),
    'eje_x': ('Desde el eje X', (1.55, 0.0, 0.40), (0.35, 0.0, 0.30), 0.9),
    'eje_y': ('Desde el eje Y', (0.35, 1.45, 0.40), (0.35, 0.0, 0.30), 0.9),
}
FOV_PINZA = 1.4
TITULO_PINZA = 'Cámara de la pinza'
ORDEN = ['principal', 'eje_x', 'eje_y', 'pinza']
CONFIG_DEFECTO = {'activas': list(ORDEN), 'grande': 'principal', 'res': 'media'}


def titulo(nombre):
    return TITULO_PINZA if nombre == 'pinza' else FIJAS[nombre][0]


def quat_mirar(desde, hacia):
    """Cuaternión (x, y, z, w) de una cámara de Gazebo (mira por su +X, +Z arriba)."""
    dx, dy, dz = (hacia[i] - desde[i] for i in range(3))
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    return (-sy * sp, cy * sp, sy * cp, cy * cp)


def mult_quat(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def rotar(v, q):
    x, y, z, w = q
    m = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    return [sum(m[i][j] * v[j] for j in range(3)) for i in range(3)]


# Giro de −90° sobre y: lleva el +X de la cámara al +Z de la pinza.
GIRO_PINZA = (0.0, -math.sin(math.pi / 4), 0.0, math.cos(math.pi / 4))


def pose_pinza(p_ee, q_ee):
    p = [p_ee[i] + d for i, d in enumerate(rotar(OFFSET_PINZA, q_ee))]
    return p, mult_quat(q_ee, GIRO_PINZA)


def proyectar(punto, pos, quat, fov, aspecto=16 / 9):
    """Posición (u, v) normalizada (0..1) de un punto 3D (base) en la imagen, o None si queda detrás."""
    d = [punto[i] - pos[i] for i in range(3)]
    x, y, z, w = quat
    c = rotar(d, (-x, -y, -z, w))          # al frame de la cámara: +X delante, +Y izq., +Z arriba
    if c[0] <= 0.01:
        return None
    f = 0.5 / math.tan(fov / 2)            # en unidades del ancho de la imagen
    return (0.5 - f * c[1] / c[0], 0.5 - f * aspecto * c[2] / c[0])


def rpy(q):
    x, y, z, w = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def sdf_camara(nombre, pos, quat, fov, ancho, alto):
    roll, pitch, yaw = rpy(quat)
    return (f'<?xml version="1.0"?><sdf version="1.6"><model name="p4cam_{nombre}">'
            f'<static>true</static><pose>{pos[0]} {pos[1]} {pos[2]} {roll} {pitch} {yaw}</pose>'
            f'<link name="l"><sensor name="c" type="camera"><camera>'
            f'<horizontal_fov>{fov}</horizontal_fov><image><width>{ancho}</width>'
            f'<height>{alto}</height></image><clip><near>0.01</near><far>20</far></clip>'
            f'</camera><always_on>1</always_on><update_rate>{HZ}</update_rate>'
            f'<topic>/p4/camara/{nombre}</topic></sensor></link></model></sdf>')


def jpeg(data, ancho, alto, mitad, calidad=CALIDAD_JPEG):
    """Imagen RGB cruda -> bytes JPEG (opcionalmente a mitad de tamaño)."""
    img = np.frombuffer(data, dtype=np.uint8).reshape(alto, ancho, 3)
    if mitad:
        img = cv2.resize(img, (ancho // 2, alto // 2), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode('.jpg', np.ascontiguousarray(img[:, :, ::-1]),
                           [cv2.IMWRITE_JPEG_QUALITY, calidad])
    return buf.tobytes() if ok else None


def servidor(mundo):
    """Proceso aparte (python3 camaras_gazebo.py --servidor <mundo>) que hace las
    llamadas bloqueantes a Gazebo. Lee órdenes JSON por stdin, una por línea:
    ["crear", sdf] | ["borrar", modelo] | ["pose", modelo, pos, quat].
    De las poses solo aplica la última que haya pendiente."""
    ordenes = queue.Queue()

    def leer():
        for linea in sys.stdin:
            ordenes.put(json.loads(linea))
        ordenes.put(['fin'])
    threading.Thread(target=leer, daemon=True).start()
    nodo = NodoGz()
    while True:
        lote = [ordenes.get()]
        while True:
            try:
                lote.append(ordenes.get_nowait())
            except queue.Empty:
                break
        pose = None
        for o in lote:
            try:
                if o[0] == 'fin':
                    return
                if o[0] == 'crear':
                    req = EntityFactory()
                    req.sdf = o[1]
                    req.allow_renaming = False
                    nodo.request(f'/world/{mundo}/create', req, EntityFactory, Boolean, 5000)
                elif o[0] == 'borrar':
                    req = Entity()
                    req.name = o[1]
                    req.type = Entity.MODEL
                    nodo.request(f'/world/{mundo}/remove/blocking', req, Entity, Boolean, 5000)
                elif o[0] == 'pose':
                    pose = o
            except Exception as exc:      # noqa: BLE001
                print(f'camaras_gazebo: {o[0]}: {exc}', file=sys.stderr)
        if pose is not None:
            req = Pose()
            req.name = pose[1]
            req.position.x, req.position.y, req.position.z = pose[2]
            req.orientation.x, req.orientation.y, req.orientation.z, req.orientation.w = pose[3]
            try:
                nodo.request(f'/world/{mundo}/set_pose', req, Pose, Boolean, 300)
            except Exception as exc:      # noqa: BLE001
                print(f'camaras_gazebo: pose: {exc}', file=sys.stderr)


class CamarasGazebo:
    """pose_ee(): devuelve (p, quat) de end_effector_link en base, o (None, None).
    enviar(foto): manda un fotograma al operador (canal de vídeo con retardo)."""

    def __init__(self, mundo, pose_ee, enviar):
        if not DISPONIBLE:
            raise RuntimeError('no están las bindings de Python de gz (gz.transport13)')
        if cv2 is None:
            raise RuntimeError('hace falta OpenCV (cv2) para comprimir las imágenes')
        self.mundo = mundo
        self.pose_ee = pose_ee
        self.enviar = enviar
        self.nodo = NodoGz()
        self.cerrojo = threading.Lock()
        self.config = dict(CONFIG_DEFECTO)    # lo que pide el operador
        self.creadas = {}                     # nombre -> resolución con la que se creó
        self.imagenes = {}                    # nombre -> (ancho, alto, bytes RGB, t)
        self.enviado = {}                     # nombre -> t de la última imagen mandada
        self.pose_pinza = None
        self.error = ''
        self.activo = True
        for nombre in ORDEN:
            self.nodo.subscribe(Image, f'/p4/camara/{nombre}',
                                lambda msg, n=nombre: self._recibir(n, msg))
        self.servidor = subprocess.Popen([sys.executable, __file__, '--servidor', mundo],
                                         stdin=subprocess.PIPE, text=True, bufsize=1)
        threading.Thread(target=self._bucle, daemon=True).start()

    # ---- configuración pedida por el operador (llega con el retardo de ida)
    def configurar(self, cfg):
        if cfg and cfg != self.config:
            self.config = dict(cfg)

    def _recibir(self, nombre, msg):
        """Hilo de gz.transport: comprime y manda el fotograma si toca."""
        if nombre not in self.creadas:
            return
        ahora = time.monotonic()
        with self.cerrojo:
            self.imagenes[nombre] = (msg.width, msg.height, msg.data, ahora)
        mini = nombre != self.config.get('grande', 'principal')
        if mini and ahora - self.enviado.get(nombre, -1e9) < 1.0 / HZ_MINI:
            return
        self.enviado[nombre] = ahora
        j = jpeg(msg.data, msg.width, msg.height, mini)
        if j is not None:
            crudos = (msg.width // 2) * (msg.height // 2) * 3 if mini else msg.width * msg.height * 3
            self.enviar({'nombre': nombre, 'jpeg': j, 't': ahora, 'crudos': crudos,
                         'pose': self.pose_pinza if nombre == 'pinza' else None})

    # ---- crear / borrar / mover cámaras en Gazebo (hilo aparte: son llamadas bloqueantes)
    def _crear(self, nombre, res):
        if nombre == 'pinza':
            p, q = self.pose_ee()
            if p is None:
                return False
            pos, quat = pose_pinza(p, q)
            fov = FOV_PINZA
        else:
            _, pos, mira, fov = FIJAS[nombre]
            quat = quat_mirar(pos, mira)
        self._orden(['crear', sdf_camara(nombre, pos, quat, fov, *RESOLUCIONES[res])])
        self.creadas[nombre] = res
        return True

    def _borrar(self, nombre):
        self.creadas.pop(nombre, None)
        with self.cerrojo:
            self.imagenes.pop(nombre, None)
        self.enviado.pop(nombre, None)
        self._orden(['borrar', f'p4cam_{nombre}'])

    def _bucle(self):
        for nombre in ORDEN:               # restos de una ejecución anterior
            self._borrar(nombre)
        while self.activo:
            cfg = self.config
            res = cfg['res'] if cfg.get('res') in RESOLUCIONES else 'media'
            activas = set(cfg.get('activas', ())) | {cfg.get('grande', 'principal')}
            for nombre in ORDEN:
                quiere = nombre in activas
                if nombre in self.creadas and (not quiere or self.creadas[nombre] != res):
                    self._borrar(nombre)
                if quiere and nombre not in self.creadas:
                    self._crear(nombre, res)
            if 'pinza' in self.creadas:
                p, q = self.pose_ee()
                if p is not None:
                    pos, quat = pose_pinza(p, q)
                    self._orden(['pose', 'p4cam_pinza', list(pos), list(quat)])
                    self.pose_pinza = (pos, quat)
            time.sleep(1.0 / HZ_POSE_PINZA)

    # ---- telemetría (solo el estado; las imágenes van por el canal de vídeo)
    def paquete(self):
        return {'activas': sorted(self.creadas), 'res': self.config.get('res')}

    def _orden(self, o):
        try:
            self.servidor.stdin.write(json.dumps(o) + '\n')
        except (BrokenPipeError, ValueError) as exc:
            self.error = f'servidor de cámaras: {exc}'

    def cerrar(self):
        self.activo = False
        try:
            self.servidor.stdin.close()
        except Exception:                 # noqa: BLE001
            pass


if __name__ == '__main__' and len(sys.argv) == 3 and sys.argv[1] == '--servidor':
    servidor(sys.argv[2])

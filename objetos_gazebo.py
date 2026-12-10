"""Lectura de los objetos de Gazebo (geometría + pose en vivo) para la v2.

Lo usa el LADO REMOTO de teleop_omni_kinova_p4_v2.py: en un montaje real
estaría en el ordenador del robot, que es el que ve la simulación. El operador
recibe la lista por el canal de vuelta, con el mismo retardo que el resto de la
telemetría.

- Geometría y color: servicio /world/<mundo>/scene/info (gz.msgs.Scene), en un
  hilo aparte, al arrancar y cuando pose/info trae un objeto que no se conoce.
  Antes se pedía cada 2 s, pero la llamada bloquea todo el proceso de Python
  mientras espera, y con las cámaras de la interfaz (escena más pesada) eso
  congelaba la v2 1-3 s cada vez (medido el 2026-12-10).
- Pose: topic /world/<mundo>/pose/info (gz.msgs.Pose_V), en vivo; sirve para
  el cubo móvil cuando se empuja o se agarra.

Solo se tienen en cuenta modelos con una caja o una esfera (como los que crea
objetos_teleop/crear_objetos.py); se ignoran el robot y el suelo. Devuelve los
objetos con el mismo formato que objetos.json, más 'quat' (x, y, z, w).
"""
import threading
import time

PERIODO_ESCENA = 0.5          # cada cuánto se mira si hace falta pedir la escena
IGNORAR = {'gen3', 'ground_plane'}
SUFIJO = '_teleop'
TIPO_CAJA = 0      # gz.msgs.Geometry.Type
TIPO_ESFERA = 2

try:
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.scene_pb2 import Scene
    from gz.transport13 import Node as NodoGz
    DISPONIBLE = True
except ImportError:          # sin bindings de gz (p. ej. fuera de la docker)
    DISPONIBLE = False


def objeto_desde_modelo(m):
    """gz.msgs.Model -> dict de objeto, o None si no es una caja/esfera."""
    if m.name in IGNORAR:
        return None
    for link in m.link:
        for v in link.visual:
            g = v.geometry
            col = v.material.diffuse
            color = [int(255 * c) for c in (col.r, col.g, col.b)] if col.a > 0 else [150, 150, 150]
            nombre = m.name[:-len(SUFIJO)] if m.name.endswith(SUFIJO) else m.name
            base = {'nombre': nombre, 'modelo': m.name, 'color': color,
                    'centro': [m.pose.position.x, m.pose.position.y, m.pose.position.z]}
            if g.type == TIPO_CAJA and g.box.size.x > 0:
                return dict(base, tipo='caja', tam=[g.box.size.x, g.box.size.y, g.box.size.z])
            if g.type == TIPO_ESFERA and g.sphere.radius > 0:
                return dict(base, tipo='esfera', radio=g.sphere.radius)
    return None


class LectorObjetosGazebo:
    def __init__(self, mundo='default'):
        if not DISPONIBLE:
            raise RuntimeError('no están las bindings de Python de gz (gz.transport13)')
        self.mundo = mundo
        self.nodo = NodoGz()
        self.cerrojo = threading.Lock()
        self.geometria = {}          # modelo -> objeto (sin pose)
        self.poses = {}              # modelo -> (centro, quat, t)
        self.t_escena = 0.0
        self.pedir_escena = True     # al arrancar y cuando aparece un objeto nuevo
        self.vistos = set()          # todos los modelos de la última escena
        self.error = ''
        self.activo = True
        if not self.nodo.subscribe(Pose_V, f'/world/{mundo}/pose/info', self._recibir_poses):
            self.error = 'no se pudo suscribir a pose/info'
        self.hilo = threading.Thread(target=self._bucle_escena, daemon=True)
        self.hilo.start()

    def _recibir_poses(self, msg):
        t = time.monotonic()
        with self.cerrojo:
            for p in msg.pose:
                if p.name.endswith(SUFIJO) and p.name not in self.vistos:
                    self.pedir_escena = True
                if p.name in self.geometria or p.name.endswith(SUFIJO):
                    o = p.orientation
                    self.poses[p.name] = ([p.position.x, p.position.y, p.position.z],
                                          [o.x, o.y, o.z, o.w], t)

    def _bucle_escena(self):
        while self.activo:
            if not self.pedir_escena:
                time.sleep(PERIODO_ESCENA)
                continue
            try:
                ok, esc = self.nodo.request(f'/world/{self.mundo}/scene/info', Empty(), Empty,
                                            Scene, 2000)
            except Exception as exc:          # noqa: BLE001
                ok, esc = False, None
                self.error = f'scene/info: {exc}'
            if ok:
                geo = {}
                self.vistos = {m.name for m in esc.model}
                for m in esc.model:
                    o = objeto_desde_modelo(m)
                    if o is not None:
                        q = m.pose.orientation
                        o['quat'] = [q.x, q.y, q.z, q.w]
                        geo[m.name] = o
                with self.cerrojo:
                    self.geometria = geo
                    self.t_escena = time.monotonic()
                self.pedir_escena = False
                self.error = ''
            elif not self.error:
                self.error = 'Gazebo no responde a scene/info'
            time.sleep(PERIODO_ESCENA)

    def objetos(self):
        """Lista actual de objetos (pose en vivo si la hay), o None si aún no hay escena."""
        with self.cerrojo:
            if not self.t_escena:
                return None
            salida = []
            for nombre, o in sorted(self.geometria.items()):
                o = dict(o)
                if nombre in self.poses:
                    o['centro'], o['quat'], _ = self.poses[nombre]
                    o['centro'] = list(o['centro'])
                    o['quat'] = list(o['quat'])
                salida.append(o)
            return salida

    def cerrar(self):
        self.activo = False

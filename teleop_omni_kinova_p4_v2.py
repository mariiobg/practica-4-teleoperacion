#!/usr/bin/env python3
"""Práctica 4 (ROS 2 Jazzy) — VERSIÓN 2: retardo bidireccional + opción 2.

Phantom Omni REAL -> Kinova Gen3 SIMULADO en Gazebo (paquete gen3_ft_sim).

Arquitectura (todo en un nodo, pero separado como si fueran dos máquinas):

    LADO OPERADOR                     canal IDA (retardo)        LADO REMOTO
    Omni + botones -> orden ---------------------------------> reflejo de contacto,
    (deadman, v, orientar, pinza)                             orientación, watchdog
                                                              -> /tool_twist_vel
    pantalla + háptica <------------------------------------- telemetría (pose
                                     canal VUELTA (retardo)   extremo, eslabones,
                                                              articulaciones, fuerza)

Compensación del retardo:
  1. Ganancia/velocidad máxima adaptadas al RTT: v_max_ef = v_max / (1 + RTT/T0).
  2. Display predictivo: extremo predicho = extremo retardado + integral de las
     órdenes enviadas que el robot aún no ha reflejado en la telemetría.
  3. Reflejo de contacto en el LADO REMOTO (sin retardo): anula la velocidad
     contra el objeto y cede si aprieta demasiado.
  4. Háptica mediada por modelo: con retardo, la fuerza del Omni se calcula en
     local con un modelo del entorno (cubo, esfera, suelo) y la yema PREDICHA,
     así el lazo háptico no tiene retardo (estable). Sin retardo se usa el
     sensor de fuerza real (/wrist_ft).

Opción 2 (sin ver Gazebo): vista superior (X-Y) y lateral (X-Z) del robot,
los objetos, la yema real/predicha, la fuerza y la distancia al objeto.

Topics (comprobados en el código de gen3_ft_sim):
  /tool_twist_vel  geometry_msgs/Twist   (lineal y angular en base_link)
  /gripper_cmd     std_msgs/Float64      (0 abierta, 1 cerrada)
  /wrist_ft        geometry_msgs/Wrench  (sin header; frame bracelet_link;
                   child_to_parent -> tras tarar = fuerza del entorno)
  /arm/measured_cp PoseStamped, /arm/front Joy, /arm/servo_cf WrenchStamped
"""

import json
import math
import os
import random
import sys
import time
from collections import deque

import pygame
import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Wrench, WrenchStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Float64
try:
    from tf2_ros import Buffer, TransformListener
except ImportError:
    Buffer = TransformListener = None

DIR_SCRIPT = os.path.dirname(os.path.abspath(__file__))
if DIR_SCRIPT not in sys.path:
    sys.path.insert(0, DIR_SCRIPT)
try:
    import objetos_gazebo
except ImportError:
    objetos_gazebo = None
try:
    import guardia_topes
except ImportError:
    guardia_topes = None
import agarre
import control_fuerza
try:
    import camaras_gazebo
    import interfaz_camaras
except ImportError:          # sin bindings de gz: solo la interfaz clásica
    camaras_gazebo = interfaz_camaras = None


# ---------------------------------------------------------------- constantes
AXIS_MAP_DEFECTO = [-1.0, 0.0, 0.0,
                    0.0, 0.0, 1.0,
                    0.0, 1.0, 0.0]
CONFIG_COMPARTIDA = '/alumno/gravity_well_config.json'
ARM_JOINTS = [f'joint_{i}' for i in range(1, 8)]
ESLABONES = ['base_link', 'shoulder_link', 'half_arm_1_link', 'half_arm_2_link',
             'forearm_link', 'spherical_wrist_1_link', 'spherical_wrist_2_link',
             'bracelet_link', 'end_effector_link']
YEMAS = ['left_inner_finger_pad', 'right_inner_finger_pad']

TASA_ORDEN = 20.0             # Hz, lado operador
TASA_REMOTO = 50.0            # Hz, lado remoto (publica /tool_twist_vel)
TASA_TELEMETRIA = 20.0        # Hz
TASA_HAPTICA = 50.0           # Hz
GANANCIA = 2.0                # (m/s)/m
ZONA_MUERTA = 0.005           # m
VELOCIDAD_MAX = 0.10          # m/s
VELOCIDAD_TOPE = 0.2
T0_RETARDO = 0.6              # s; v_max_ef = v_max / (1 + RTT/T0) (0.25 dejaba 1 cm/s con RTT 2 s: no se movía)
V_MIN_COMP = 0.025            # m/s: la compensación nunca baja de aquí
WATCHDOG_REMOTO = 0.30        # s sin órdenes -> el remoto para
MAX_ANTIGUEDAD_OMNI = 0.30
RETARDO_PASO_MS = 50
RETARDO_MAX_MS = 1000
VELOCIDAD_PINZA = 1.0         # recorrido/s
PASO_PINZA = 0.025

# Fuerza (lado remoto)
UMBRAL_CONTACTO = 1.5         # N
ALFA_FILTRO = 0.25
MAX_ANTIGUEDAD_FUERZA = 0.25
NORMA_FT_ABSURDA = 5000.0
FUERZA_CONTACTO_OBJ = 5.0     # N; por encima, cede
K_ADMITANCIA = 0.0006         # (m/s)/N
V_RETIRADA_MAX = 0.02
KP_ORIENTACION = 1.0
W_MAX_ORIENTACION = 0.4
# Posición inicial con la pinza hacia abajo (recomendación del profesor).
HOME_INTERMEDIO = [0.40, 0.0, 0.70]
HOME_DEFECTO = [0.45, 0.0, 0.45]
KP_HOME = 1.0
V_HOME = 0.08
TIMEOUT_HOME = 120.0

# Háptica (lado operador)
FMAX_HAPTICA = 0.15
FMAX_HAPTICA_TOPE = 1.0
GANANCIA_HAPTICA = 0.05       # N Omni / N medidos (antes 0.015, no se notaba)
AMORT_LIBRE = 1.5             # N/(m/s) al mover el brazo en vacío
AMORT_CARGA = 3.0             # N/(m/s) extra con la pinza cerrada
T_FONDO_AGARRE = 1.0          # s: con objeto agarrado, se resta su peso
RIGIDEZ_MODELO = 30.0         # N/m de penetración de la yema predicha
RADIO_YEMA = 0.015            # m
MODOS_HAPTICA = ('AUTO', 'MODELO', 'SENSOR', 'ONDAS')
# Variables de onda (Niemeyer y Slotine): impedancia de onda b y ganancia de
# la fuerza reflejada (N Omni / N robot). Ver la sección 5.2 de CONTEXTO.
IMPEDANCIA_ONDA = 40.0        # N·s/m
GANANCIA_ONDA = 0.05

# Respaldo si no se puede leer Gazebo ni objetos_teleop/objetos.json.
OBJETOS_DEFECTO = [
    {'nombre': 'cubo', 'tipo': 'caja', 'centro': [0.52, 0.16, 0.06],
     'tam': [0.12, 0.12, 0.12], 'color': [38, 133, 224]},
    {'nombre': 'esfera', 'tipo': 'esfera', 'centro': [0.54, -0.16, 0.075],
     'radio': 0.075, 'color': [224, 97, 59]},
]
OBJETOS_JSON = os.path.join(DIR_SCRIPT, 'objetos_teleop', 'objetos.json')

FONDO = (18, 24, 34)
PANEL = (32, 43, 59)
TEXTO = (232, 238, 247)
SUAVE = (160, 179, 201)
AZUL = (112, 177, 246)
VERDE = (114, 224, 164)
ROJO = (248, 120, 120)
AMARILLO = (245, 205, 95)
REJILLA = (44, 57, 76)


# ---------------------------------------------------------------- utilidades
def norma(v):
    return math.sqrt(sum(x * x for x in v))


def limitar(x, a, b):
    return max(a, min(b, x))


def transformar(p, m):
    return [sum(m[3 * i + j] * p[j] for j in range(3)) for i in range(3)]


def rotar_por_cuaternion(v, q):
    qn = math.sqrt(sum(float(c) * float(c) for c in q))
    if qn < 1e-9 or not math.isfinite(qn):
        raise ValueError('Quaternion inválido')
    x, y, z, w = (float(t) / qn for t in q)
    return [
        (1-2*(y*y+z*z))*v[0] + 2*(x*y-z*w)*v[1] + 2*(x*z+y*w)*v[2],
        2*(x*y+z*w)*v[0] + (1-2*(x*x+z*z))*v[1] + 2*(y*z-x*w)*v[2],
        2*(x*z-y*w)*v[0] + 2*(y*z+x*w)*v[1] + (1-2*(x*x+y*y))*v[2],
    ]


def es_matriz_ortogonal(m):
    if not isinstance(m, list) or len(m) != 9:
        return False
    f = [m[0:3], m[3:6], m[6:9]]
    return all(abs(sum(f[i][k]*f[j][k] for k in range(3)) - (1.0 if i == j else 0.0)) < 1e-3
               for i in range(3) for j in range(3))


def leer_axis_map():
    for ruta in (os.environ.get('OMNI_GRAVITY_CONFIG'), CONFIG_COMPARTIDA):
        if ruta and os.path.isfile(ruta):
            try:
                with open(ruta, encoding='utf-8') as f:
                    m = json.load(f).get('axis_map')
                if es_matriz_ortogonal(m):
                    return [float(v) for v in m], ruta
            except (OSError, ValueError, AttributeError):
                pass
    return AXIS_MAP_DEFECTO[:], 'predeterminada'


def conjugado(q):
    return (-q[0], -q[1], -q[2], q[3])


def distancia_objeto(p, obj):
    """Distancia con signo de p a la superficie del objeto y normal saliente.

    Las cajas pueden estar giradas ('quat' x, y, z, w, como las da Gazebo):
    se pasa p a los ejes de la caja y la normal se devuelve en ejes base."""
    c = obj['centro']
    q = obj.get('quat')
    if obj['tipo'] != 'esfera' and q is not None and abs(abs(q[3]) - 1.0) > 1e-6:
        local = rotar_por_cuaternion([p[i] - c[i] for i in range(3)], conjugado(q))
        d, n = distancia_objeto(local, dict(obj, centro=[0.0, 0.0, 0.0], quat=None))
        return d, rotar_por_cuaternion(n, q)
    if obj['tipo'] == 'esfera':
        d = [p[i] - c[i] for i in range(3)]
        n = norma(d)
        if n < 1e-9:
            return -obj['radio'], [0.0, 0.0, 1.0]
        return n - obj['radio'], [x / n for x in d]
    h = [t / 2.0 for t in obj['tam']]
    q = [abs(p[i] - c[i]) - h[i] for i in range(3)]
    fuera = [max(x, 0.0) for x in q]
    nf = norma(fuera)
    if nf > 0.0:
        normal = [math.copysign(fuera[i], p[i] - c[i]) / nf for i in range(3)]
        return nf, normal
    i = max(range(3), key=lambda k: q[k])
    normal = [0.0, 0.0, 0.0]
    normal[i] = math.copysign(1.0, p[i] - c[i])
    return q[i], normal


class CanalRetardo:
    """Canal de comunicación simulado: retardo fijo + jitter + pérdidas.

    Mantiene el orden de los paquetes (como TCP/DDS fiable): un paquete nunca
    adelanta al anterior aunque su jitter sea menor.
    """

    def __init__(self, jitter_ms=0.0, perdida=0.0):
        self.cola = deque()
        self.retardo_ms = 0
        self.jitter_ms = jitter_ms
        self.perdida = perdida
        self.ultimo_t = 0.0

    def enviar(self, dato, ahora):
        if self.perdida > 0.0 and random.random() < self.perdida:
            return
        d = self.retardo_ms
        if self.jitter_ms > 0.0 and d > 0:
            d += random.uniform(-self.jitter_ms, self.jitter_ms)
        t = max(ahora + max(0.0, d) / 1000.0, self.ultimo_t)
        self.ultimo_t = t
        self.cola.append((t, dato))

    def recibir(self, ahora):
        salida = []
        while self.cola and self.cola[0][0] <= ahora:
            salida.append(self.cola.popleft()[1])
        return salida


# ---------------------------------------------------------------- nodo
class TeleopP4V2(Node):
    def __init__(self):
        super().__init__('teleop_omni_kinova_p4_v2')
        dp = self.declare_parameter
        dp('enable_haptics', False)
        dp('haptic_sign', 1.0)
        dp('haptic_max_force', FMAX_HAPTICA)
        dp('model_stiffness', RIGIDEZ_MODELO)
        dp('omni_pose_topic', '/arm/measured_cp')
        dp('omni_force_topic', '/arm/servo_cf')
        dp('omni_buttons_topic', '/arm/front')
        dp('deadman_button', 0)
        # Cada botón del Omni va en su topic (/arm/front y /arm/back, índice 0);
        # comprobado con el Omni real el 2026-12-03.
        dp('gripper_buttons_topic', '/arm/back')
        dp('gripper_button', 0)
        dp('pos_scale', 1.0)
        dp('gain', GANANCIA)
        dp('deadzone', ZONA_MUERTA)
        dp('v_max', VELOCIDAD_MAX)
        dp('ft_topic', '/wrist_ft')
        dp('ft_frame', 'bracelet_link')
        dp('control_frame', 'base_link')
        dp('ee_frame', 'end_effector_link')
        dp('contact_block', True)
        dp('orient_down', False)
        dp('home_on_start', True)
        dp('home_position', HOME_DEFECTO)
        dp('delay_ms', 0)             # retardo de UN sentido (ida = vuelta)
        dp('compensation', True)      # false: sin reducir v_max con el RTT (prueba 2.5)
        dp('jitter_ms', 0.0)
        dp('packet_loss', 0.0)        # 0..0.5
        dp('objects_file', '')        # JSON de objetos (por defecto objetos_teleop/objetos.json)
        dp('objects_source', 'gazebo')  # gazebo: geometría y pose leídas de Gazebo; file: JSON
        dp('gz_world', 'default')
        dp('wave_impedance', IMPEDANCIA_ONDA)
        dp('joint_limit_guard', True)     # reflejo de tope (guardia_topes.py), lado remoto
        dp('grip_detect', True)           # agarre con detección (agarre.py), lado remoto
        dp('grip_squeeze', agarre.APRIETE)
        dp('haptic_mode', 'AUTO')       # AUTO, MODELO, SENSOR u ONDAS
        # SOLO para experimentos (pruebas_sim/prueba_v2_ondas.py): permite el modo
        # SENSOR con retardo para medir por qué está bloqueado. No usar con el Omni.
        dp('experimental_sensor_delay', False)
        # Interfaz: 'clasica' (vistas 2D) o 'camaras' (cámaras de Gazebo; necesita
        # GPU NVIDIA y lanzar Gazebo con lanzar_sim_camaras.sh, ver camaras_gazebo.py).
        dp('ui', 'clasica')
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.enable_haptics = bool(g('enable_haptics'))
        self.haptic_sign = float(g('haptic_sign'))
        if self.haptic_sign not in (-1.0, 1.0):
            raise ValueError('haptic_sign tiene que ser +1 o -1')
        self.fmax = limitar(float(g('haptic_max_force')), 0.0, FMAX_HAPTICA_TOPE)
        self.k_modelo = max(0.0, float(g('model_stiffness')))
        self.b_onda = max(1.0, float(g('wave_impedance')))
        self.sensor_con_retardo = bool(g('experimental_sensor_delay'))
        self.guardia = bool(g('joint_limit_guard')) and guardia_topes is not None
        self.aviso_tope = ''
        self.pos_scale = float(g('pos_scale'))
        self.gain = float(g('gain'))
        self.deadzone = max(0.0, float(g('deadzone')))
        self.v_max = limitar(float(g('v_max')), 0.0, VELOCIDAD_TOPE)
        self.compensacion = bool(g('compensation'))
        self.boton_deadman = int(g('deadman_button'))
        self.boton_pinza = int(g('gripper_button'))
        self.ft_frame = str(g('ft_frame')).strip('/')
        self.base = str(g('control_frame')).strip('/')
        self.ee_frame = str(g('ee_frame')).strip('/')
        self.contact_block = bool(g('contact_block'))
        self.axis_map, self.axis_origen = leer_axis_map()
        self.objetos, self.fuente_objetos = self.cargar_objetos(str(g('objects_file')))
        self.lector_objetos = None
        if str(g('objects_source')).lower() == 'gazebo':
            try:
                if objetos_gazebo is None:
                    raise RuntimeError('no se encuentra objetos_gazebo.py')
                self.lector_objetos = objetos_gazebo.LectorObjetosGazebo(str(g('gz_world')))
                self.fuente_objetos += ' (esperando a Gazebo)'
            except Exception as exc:          # noqa: BLE001
                self.get_logger().warning(f'No se leen los objetos de Gazebo ({exc}); '
                                          f'uso {self.fuente_objetos}')

        self.ui = str(g('ui')).lower()
        self.camaras = None
        self.estado_ui = None         # lado operador de la interfaz con cámaras
        if self.ui == 'camaras':
            if camaras_gazebo is None:
                raise RuntimeError('ui:=camaras necesita camaras_gazebo.py y las bindings de gz')
            # Canal de vídeo: como el de vuelta (mismo retardo, jitter y pérdidas),
            # pero cada fotograma se manda en cuanto llega de Gazebo.
            self.canal_video = CanalRetardo(float(g('jitter_ms')),
                                            limitar(float(g('packet_loss')), 0.0, 0.5))
            self.camaras = camaras_gazebo.CamarasGazebo(
                str(g('gz_world')), lambda: (getattr(self, 'ee_pos', None), getattr(self, 'ee_quat', None)),
                lambda foto: self.canal_video.enviar(foto, time.monotonic()))
            self.estado_ui = interfaz_camaras.EstadoUI()

        perdida = limitar(float(g('packet_loss')), 0.0, 0.5)
        jitter = max(0.0, float(g('jitter_ms')))
        self.canal_ida = CanalRetardo(jitter, perdida)
        self.canal_vuelta = CanalRetardo(jitter, perdida)
        self.fijar_retardo(int(g('delay_ms')))

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub_vel = self.create_publisher(Twist, '/tool_twist_vel', 10)
        self.pub_pinza = self.create_publisher(Float64, '/gripper_cmd', 10)
        self.pub_haptic = (self.create_publisher(WrenchStamped, str(g('omni_force_topic')), 10)
                           if self.enable_haptics else None)
        self.create_subscription(PoseStamped, str(g('omni_pose_topic')), self.recibir_omni, qos)
        self.create_subscription(Joy, str(g('omni_buttons_topic')), self.recibir_botones, 10)
        self.topic_pinza = str(g('gripper_buttons_topic'))
        self.pinza_mismo_topic = (not self.topic_pinza or
                                  self.topic_pinza == str(g('omni_buttons_topic')))
        self.botones_pinza = []
        if not self.pinza_mismo_topic:
            self.create_subscription(Joy, self.topic_pinza, self.recibir_boton_pinza, 10)
        self.create_subscription(Wrench, str(g('ft_topic')), self.recibir_fuerza, qos)
        self.create_subscription(JointState, '/joint_states', self.recibir_articulaciones, qos)
        self.tf_buffer = Buffer() if Buffer is not None else None
        self.tf_listener = (TransformListener(self.tf_buffer, self, spin_thread=False)
                            if self.tf_buffer is not None else None)

        # ---- estado LADO OPERADOR
        self.omni = None
        self.t_omni = 0.0
        self.frame_omni = ''
        self.referencia = None
        self.signos = [1, 1, 1]
        self.antes_habilitado = False
        self.habilitado = False
        self.deadman_omni = False
        self.botones = []
        self.pinza = 0.0
        self.objetivo_pinza = None
        self.orientar = bool(g('orient_down'))
        self.home = [float(v) for v in g('home_position')]
        self.homing = False
        self.home_id = 0
        self.t_home = 0.0
        if bool(g('home_on_start')):
            self.iniciar_home()
        self.tarar_id = 0
        self.v_orden = [0.0, 0.0, 0.0]
        self.historial_ordenes = deque(maxlen=200)   # (t_envio, v, dt)
        self.tele = None                              # última telemetría recibida
        self.t_tele = 0.0
        self.haptica_armada = False
        modo = str(g('haptic_mode')).upper()
        self.modo_haptica = MODOS_HAPTICA.index(modo) if modo in MODOS_HAPTICA else 0
        self.f_onda = [0.0, 0.0, 0.0]        # fuerza reflejada por las ondas (N robot)
        self.u_onda = [0.0, 0.0, 0.0]
        self.fuerza_publicada = [0.0, 0.0, 0.0]
        self.fuente_haptica = '-'
        self.penetracion = 0.0
        self.dist_objeto = None
        self.dist_cercano = None      # como dist_objeto, pero sin contar el suelo
        self.yema_pred = None
        self.ee_pred = None
        self.t_ultima_haptica = time.monotonic()
        self.ultimo_estado = 'Esperando posición del Phantom Omni...'
        self.mando_habilitado = False

        # ---- estado LADO REMOTO
        self.fuerza_raw = None
        self.t_fuerza = 0.0
        self.f_base = None
        self.t_f_base = 0.0
        self.historial_fuerza = deque(maxlen=30)
        self.bias = None
        self.tarar_hecho = 0
        self.f_filtrada = [0.0, 0.0, 0.0]
        self.contacto_n = 0.0
        self.contacto_bloqueado = False
        self.ctrl_fuerza = control_fuerza.ControlFuerza()
        self.fondo_agarre = None
        self.articulaciones = []
        self.dedo = None
        self.agarre = (agarre.DetectorAgarre(float(g('grip_squeeze')))
                       if bool(g('grip_detect')) else None)
        self.pinza_enviada = 0.0
        self.orden_remota = None
        self.t_orden_remota = 0.0
        self.w_enviada = [0.0, 0.0, 0.0]
        self.v_enviada = [0.0, 0.0, 0.0]
        self.pinza_remota = 0.0
        self.error_tf = ''
        self.ee_pos = None
        self.ee_quat = None
        self.t_ee = 0.0
        self.home_id_remoto = 0
        self.home_fase = 0
        self.en_home = False
        self.home_falta = None
        self.v_onda = [0.0, 0.0, 0.0]        # onda de vuelta v_s

        self.create_timer(1.0 / TASA_REMOTO, self.paso_remoto)
        self.create_timer(1.0 / TASA_TELEMETRIA, self.enviar_telemetria)
        self.create_timer(1.0 / TASA_HAPTICA, self.paso_haptico)

        self.get_logger().info(
            f'V2: retardo {self.canal_ida.retardo_ms} ms por sentido, jitter {jitter} ms, '
            f'pérdidas {perdida:.0%}. Háptica ' +
            (f'DISPONIBLE (máx {self.fmax:.2f} N)' if self.enable_haptics else 'DESACTIVADA') +
            f'. axis_map ({self.axis_origen}) = {self.axis_map}. '
            f'Objetos: {[o["nombre"] for o in self.objetos]}')

    # ------------------------------------------------------------ config
    def cargar_objetos(self, ruta):
        for r in ([ruta] if ruta else []) + [OBJETOS_JSON]:
            try:
                with open(r, encoding='utf-8') as f:
                    objs = json.load(f)
                if isinstance(objs, list) and objs:
                    return objs, f'archivo {os.path.basename(r)}'
            except (OSError, ValueError) as exc:
                print(f'AVISO: no se pudo leer {r}: {exc}')
        return [dict(o) for o in OBJETOS_DEFECTO], 'valores fijos'

    def fijar_retardo(self, ms):
        ms = int(limitar(ms, 0, RETARDO_MAX_MS))
        self.canal_ida.retardo_ms = ms
        self.canal_vuelta.retardo_ms = ms
        # Cambiar el retardo durante el movimiento: se desarma la háptica.
        self.haptica_armada = False

    @property
    def rtt(self):
        return (self.canal_ida.retardo_ms + self.canal_vuelta.retardo_ms) / 1000.0

    @property
    def v_max_efectiva(self):
        if not self.compensacion:
            return self.v_max
        return min(self.v_max, max(V_MIN_COMP, self.v_max / (1.0 + self.rtt / T0_RETARDO)))

    # ------------------------------------------------------------ callbacks
    def recibir_omni(self, msg):
        p = [self.pos_scale * msg.pose.position.x,
             self.pos_scale * msg.pose.position.y,
             self.pos_scale * msg.pose.position.z]
        if not all(math.isfinite(v) for v in p):
            return
        self.omni = transformar(p, self.axis_map)
        self.frame_omni = msg.header.frame_id
        self.t_omni = time.monotonic()
        if self.referencia is None:
            self.referencia = self.omni[:]

    def recibir_botones(self, msg):
        b = [int(x) for x in msg.buttons]
        self.deadman_omni = 0 <= self.boton_deadman < len(b) and b[self.boton_deadman] == 1
        if self.pinza_mismo_topic:
            self.flanco_pinza(b, self.botones)
        self.botones = b

    def recibir_boton_pinza(self, msg):
        b = [int(x) for x in msg.buttons]
        self.flanco_pinza(b, self.botones_pinza)
        self.botones_pinza = b

    def flanco_pinza(self, b, antes):
        """Al PULSAR el botón de la pinza, alterna abierta/cerrada."""
        def pulsado(lista, i):
            return 0 <= i < len(lista) and lista[i] == 1
        if pulsado(b, self.boton_pinza) and not pulsado(antes, self.boton_pinza):
            actual = self.objetivo_pinza if self.objetivo_pinza is not None else self.pinza
            self.objetivo_pinza = 0.0 if actual > 0.5 else 1.0

    def recibir_articulaciones(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in ARM_JOINTS):
            self.articulaciones = [pos[n] for n in ARM_JOINTS]
        if 'finger_joint' in pos:
            self.dedo = pos['finger_joint']

    def recibir_fuerza(self, msg):
        f = [msg.force.x, msg.force.y, msg.force.z]
        if not all(math.isfinite(v) for v in f) or norma(f) > NORMA_FT_ABSURDA:
            return
        self.fuerza_raw = f
        self.t_fuerza = time.monotonic()
        if self.ft_frame == self.base:
            fb = f
        else:
            try:
                t = self.tf_buffer.lookup_transform(self.base, self.ft_frame, Time())
                r = t.transform.rotation
                fb = rotar_por_cuaternion(f, (r.x, r.y, r.z, r.w))
            except Exception as exc:
                self.error_tf = f'Sin TF {self.ft_frame} -> {self.base}: {str(exc)[:60]}'
                self.f_base = None
                return
        self.error_tf = ''
        self.f_base = fb
        self.t_f_base = time.monotonic()
        self.historial_fuerza.append(fb[:])

    def buscar_tf(self, frame):
        try:
            t = self.tf_buffer.lookup_transform(self.base, frame, Time())
        except Exception:
            return None, None
        p, r = t.transform.translation, t.transform.rotation
        return [p.x, p.y, p.z], (r.x, r.y, r.z, r.w)

    # ============================================================ LADO REMOTO
    def residuo_remoto(self):
        if (self.f_base is None or self.bias is None or
                time.monotonic() - self.t_f_base > MAX_ANTIGUEDAD_FUERZA):
            return None
        return [self.f_base[i] - self.bias[i] for i in range(3)]

    def velocidad_orientacion(self, activo):
        if not activo or self.ee_quat is None or time.monotonic() - self.t_ee > 0.5:
            return [0.0, 0.0, 0.0]
        col = [rotar_por_cuaternion(e, self.ee_quat) for e in ([1, 0, 0], [0, 1, 0], [0, 0, 1])]
        des = ([1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0])
        e = [0.0, 0.0, 0.0]
        for a, b in zip(col, des):
            c = [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
            e = [e[i] + 0.5 * c[i] for i in range(3)]
        # Giro de casi 180º: el error vectorial e es ~0 aunque la pinza esté
        # al revés (el robot arranca así). Se fuerza el giro sobre el eje x
        # propio de la pinza, que lleva directamente a la orientación deseada.
        cos_t = (sum(sum(a[i] * b[i] for i in range(3)) for a, b in zip(col, des)) - 1.0) / 2.0
        if cos_t < -0.8 and norma(e) < 0.3:
            return [W_MAX_ORIENTACION * c for c in col[0]]
        w = [KP_ORIENTACION * x for x in e]
        n = norma(w)
        if n > W_MAX_ORIENTACION:
            w = [x * W_MAX_ORIENTACION / n for x in w]
        return w if n >= 0.002 else [0.0, 0.0, 0.0]

    def paso_remoto(self):
        """50 Hz. Simula el ordenador del robot: recibe órdenes con retardo,
        aplica reflejos locales (sin retardo) y publica al controlador."""
        ahora = time.monotonic()
        if self.tf_buffer is not None:
            p, q = self.buscar_tf(self.ee_frame)
            if p is not None:
                self.ee_pos, self.ee_quat, self.t_ee = p, q, ahora
        for orden in self.canal_ida.recibir(ahora):
            self.orden_remota = orden
            self.t_orden_remota = ahora
        o = self.orden_remota
        if self.camaras is not None and o is not None:
            self.camaras.configurar(o.get('camaras'))
        # Tara pedida por el operador (llega con retardo, se hace en remoto).
        if o is not None and o['tarar'] != self.tarar_hecho:
            self.tarar_hecho = o['tarar']
            if self.f_base is not None and len(self.historial_fuerza) >= 10:
                self.bias = [sum(v[i] for v in self.historial_fuerza) /
                             len(self.historial_fuerza) for i in range(3)]
                self.f_filtrada = [0.0, 0.0, 0.0]
        # Filtro de fuerza.
        res = self.residuo_remoto()
        if res is not None:
            self.f_filtrada = [ALFA_FILTRO * res[i] + (1 - ALFA_FILTRO) * self.f_filtrada[i]
                               for i in range(3)]
            self.contacto_n = norma(self.f_filtrada)
        else:
            self.f_filtrada = [0.0, 0.0, 0.0]
            self.contacto_n = 0.0

        vel = [0.0, 0.0, 0.0]
        w = [0.0, 0.0, 0.0]
        self.contacto_bloqueado = False
        fresca = o is not None and ahora - self.t_orden_remota < WATCHDOG_REMOTO
        if fresca and o['home'] and not o['deadman']:
            vel, w = self.control_home(o)
        elif fresca and o['deadman']:
            vel = list(o['v'])
            if o.get('onda'):
                vel = self.velocidad_desde_onda(o['u'], o['b'], res)
            if self.contact_block and res is not None and self.pinza_remota > 0.3:
                self.ctrl_fuerza.reiniciar()      # objeto agarrado: su peso no es contacto
            elif self.contact_block and res is not None:
                vel, self.contacto_bloqueado = self.ctrl_fuerza.aplicar(
                    vel, self.f_filtrada, time.monotonic(), self.haptic_sign)
            w = self.velocidad_orientacion(o['orientar'])
        if o is not None and fresca:
            self.pinza_remota = o['pinza']
        self.publicar_velocidad(vel, w)
        # Onda de vuelta: v_s = (b·ẋ_s − F_s)/√(2b), con F_s = −F_entorno y ẋ_s la
        # velocidad que se manda de verdad (después del reflejo de contacto).
        if o is not None and o.get('onda'):
            b = o['b']
            fe = self.f_entorno_onda(res)
            self.v_onda = [(b * vel[i] + fe[i]) / math.sqrt(2.0 * b) for i in range(3)]
        else:
            self.v_onda = [0.0, 0.0, 0.0]
        orden_pinza = self.pinza_remota
        if self.agarre is not None:
            orden_pinza = self.agarre.filtrar(orden_pinza, self.dedo, ahora)
        self.pinza_enviada = orden_pinza
        m = Float64()
        m.data = float(orden_pinza)
        self.pub_pinza.publish(m)

    def f_entorno_onda(self, res):
        """Fuerza del entorno sobre la pinza (N, base) para las ondas; 0 sin tarar."""
        if res is None or self.contacto_n <= UMBRAL_CONTACTO:
            return [0.0, 0.0, 0.0]
        return [self.haptic_sign * x for x in self.f_filtrada]

    def velocidad_desde_onda(self, u, b, res):
        """Lado remoto: ẋ_sd = (√(2b)·u_s − F_s)/b = √(2/b)·u_s + F_entorno/b."""
        fe = self.f_entorno_onda(res)
        v = [math.sqrt(2.0 / b) * u[i] + fe[i] / b for i in range(3)]
        n = norma(v)
        if n > self.v_max:          # seguridad: nunca más que v_max
            v = [x * self.v_max / n for x in v]
        return v

    def control_home(self, o):
        """Lado remoto: lleva el extremo a la posición inicial, pinza abajo."""
        if o['home_id'] != self.home_id_remoto:
            self.home_id_remoto = o['home_id']
            self.home_fase = 0
            self.en_home = False
        if self.en_home or self.ee_pos is None or time.monotonic() - self.t_ee > 0.5:
            return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        objetivo = HOME_INTERMEDIO if self.home_fase == 0 else o['home_pos']
        err = [objetivo[i] - self.ee_pos[i] for i in range(3)]
        d = norma(err)
        self.home_falta = d + (norma([o['home_pos'][i] - HOME_INTERMEDIO[i] for i in range(3)])
                               if self.home_fase == 0 else 0.0)
        vel = [KP_HOME * e for e in err]
        if norma(vel) > V_HOME:
            vel = [v * V_HOME / norma(vel) for v in vel]
        w = self.velocidad_orientacion(True)
        zz = rotar_por_cuaternion([0.0, 0.0, 1.0], self.ee_quat)[2]
        if self.home_fase == 0 and d < 0.05:
            self.home_fase = 1
        elif self.home_fase == 1 and d < 0.01 and zz < -0.995:
            self.en_home = True
            return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        return vel, w

    def publicar_velocidad(self, v, w):
        self.aviso_tope = ''
        if self.guardia and self.tf_buffer is not None and (any(v) or any(w)):
            try:
                v, w, self.aviso_tope = guardia_topes.limitar(v, w, self.articulaciones,
                                                              self.buscar_tf)
            except Exception as exc:          # noqa: BLE001  (nunca impedir la parada)
                self.aviso_tope = f'Reflejo de tope sin calcular: {str(exc)[:40]}'
        t = Twist()
        t.linear.x, t.linear.y, t.linear.z = (float(c) for c in v)
        t.angular.x, t.angular.y, t.angular.z = (float(c) for c in w)
        self.pub_vel.publish(t)
        self.v_enviada, self.w_enviada = list(v), list(w)

    def enviar_telemetria(self):
        """20 Hz. Paquete de estado remoto -> operador (por el canal de vuelta)."""
        ahora = time.monotonic()
        puntos = {}
        yemas = []
        if self.tf_buffer is not None:
            for fr in ESLABONES:
                p, _ = self.buscar_tf(fr)
                if p is not None:
                    puntos[fr] = p
            for fr in YEMAS:
                p, _ = self.buscar_tf(fr)
                if p is not None:
                    yemas.append(p)
        yema = ([sum(p[i] for p in yemas) / len(yemas) for i in range(3)]
                if yemas else None)
        ee_ok = self.ee_pos is not None and ahora - self.t_ee < 0.5
        o = self.orden_remota
        paquete = {
            't_envio': ahora,
            't_orden': o['t'] if o is not None else 0.0,
            'ee': self.ee_pos[:] if ee_ok else None,
            'quat': self.ee_quat if ee_ok else None,
            'yema': yema,
            'puntos': puntos,
            'q': list(self.articulaciones),
            'f_raw': (self.fuerza_raw[:] if self.fuerza_raw is not None and
                      ahora - self.t_fuerza < 1.0 else None),
            'f_res': self.f_filtrada[:] if self.bias is not None else None,
            'tarado': self.bias is not None,
            'contacto': self.contacto_n > UMBRAL_CONTACTO,
            'bloqueo': self.contacto_bloqueado,
            'v_real': self.v_enviada[:],
            'w_real': self.w_enviada[:],
            'pinza': self.pinza_remota,
            'error_tf': self.error_tf,
            'home_id': self.home_id_remoto,
            'en_home': self.en_home,
            'home_falta': self.home_falta,
            'onda_v': self.v_onda[:],
            'aviso_tope': self.aviso_tope,
            'sujeto': self.agarre is not None and self.agarre.sujeto,
            'objetos': (self.lector_objetos.objetos()
                        if self.lector_objetos is not None else None),
            'camaras': self.camaras.paquete() if self.camaras is not None else None,
        }
        self.canal_vuelta.enviar(paquete, ahora)

    # ============================================================ LADO OPERADOR
    def centrar(self):
        if self.omni is not None:
            self.referencia = self.omni[:]

    def iniciar_home(self):
        self.homing = True
        self.home_id += 1
        self.t_home = time.monotonic()
        self.haptica_armada = False
        self.ultimo_estado = 'Yendo a la posición inicial (botón 0/ESPACIO cancela)'

    def seguir_home(self, ahora, habilitado):
        if habilitado and not self.antes_habilitado:
            self.homing = False
            self.ultimo_estado = 'Posición inicial CANCELADA por el operador'
            return
        t = self.tele
        if t is not None and t['home_id'] == self.home_id and t['en_home']:
            self.homing = False
            self.orientar = True
            self.ultimo_estado = 'Posición inicial alcanzada. B (tara) y a teleoperar'
        elif ahora - self.t_home > TIMEOUT_HOME:
            self.homing = False
            self.ultimo_estado = 'Posición inicial NO alcanzada (tiempo agotado)'
        elif t is not None and t['home_falta'] is not None and t['home_id'] == self.home_id:
            self.ultimo_estado = f'Yendo a posición inicial: faltan {t["home_falta"]*100:.0f} cm'

    def cambiar_signo(self, eje):
        self.haptica_armada = False
        self.signos[eje] *= -1
        self.centrar()

    def tarar(self):
        if self.tele is None or self.tele['f_raw'] is None:
            self.ultimo_estado = 'No es posible tarar: no llega fuerza del robot'
            return
        self.haptica_armada = False
        self.tarar_id += 1
        self.ultimo_estado = (f'Tara enviada (llega en {self.canal_ida.retardo_ms} ms). '
                              'Pulsa H para la háptica')

    def alternar_haptica(self):
        if self.pub_haptic is None:
            self.ultimo_estado = 'Háptica bloqueada: iniciar con enable_haptics:=true'
            return
        if self.tele is None or not self.tele['tarado']:
            self.ultimo_estado = 'Primero pulsa B (sin tocar nada) y espera a que se aplique'
            return
        self.haptica_armada = not self.haptica_armada
        if not self.haptica_armada:
            self.publicar_haptica([0.0, 0.0, 0.0])
        self.ultimo_estado = 'Háptica ARMADA' if self.haptica_armada else 'Háptica APAGADA'

    def paso(self, habilitado, abrir, cerrar):
        """20 Hz. Lee el Omni, calcula la orden y la manda por el canal de ida."""
        ahora = time.monotonic()
        for paquete in self.canal_vuelta.recibir(ahora):
            self.tele = paquete
            self.t_tele = ahora
            if self.estado_ui is not None:
                self.estado_ui.recibir(paquete.get('camaras'))
            if paquete.get('objetos'):
                self.objetos = paquete['objetos']
                self.fuente_objetos = 'Gazebo (telemetria, pose en vivo)'
        reciente = self.omni is not None and ahora - self.t_omni < MAX_ANTIGUEDAD_OMNI
        if self.homing:
            self.seguir_home(ahora, habilitado)
            if self.homing:
                self.antes_habilitado = habilitado
                habilitado = False
        if habilitado and not self.antes_habilitado:
            self.centrar()
        self.antes_habilitado = habilitado
        self.habilitado = habilitado
        self.mando_habilitado = bool(habilitado and reciente)

        v = [0.0, 0.0, 0.0]
        if not reciente:
            if not self.homing:
                self.ultimo_estado = 'SIN DATOS del Phantom: orden de parada'
        elif not habilitado:
            if self.homing:
                pass
            elif self.ultimo_estado.startswith('MOVIMIENTO'):
                self.ultimo_estado = 'PARADO: mantén botón 0 / ESPACIO para mover'
        else:
            self.ultimo_estado = 'MOVIMIENTO HABILITADO'
            d = [self.omni[i] - self.referencia[i] for i in range(3)]
            for i in range(3):
                de = math.copysign(max(0.0, abs(d[i]) - self.deadzone), d[i])
                v[i] = self.gain * de * self.signos[i]
            n = norma(v)
            vmax = self.v_max_efectiva
            if n > vmax:
                v = [x * vmax / n for x in v]

        if abrir and not cerrar:
            self.objetivo_pinza = None
            self.pinza = limitar(self.pinza - PASO_PINZA, 0.0, 1.0)
        elif cerrar and not abrir:
            self.objetivo_pinza = None
            self.pinza = limitar(self.pinza + PASO_PINZA, 0.0, 1.0)
        elif self.objetivo_pinza is not None:
            dg = VELOCIDAD_PINZA / TASA_ORDEN
            self.pinza = limitar(self.objetivo_pinza, self.pinza - dg, self.pinza + dg)

        self.v_orden = v
        onda = self.modo_efectivo() == 'ONDAS'
        self.calcular_onda(v if self.mando_habilitado else [0.0] * 3, onda)
        orden = {'t': ahora, 'v': v, 'deadman': self.mando_habilitado,
                 'home': self.homing, 'home_id': self.home_id, 'home_pos': self.home,
                 'orientar': self.orientar, 'pinza': self.pinza, 'tarar': self.tarar_id,
                 'onda': onda, 'u': self.u_onda[:], 'b': self.b_onda,
                 'camaras': self.estado_ui.config() if self.estado_ui is not None else None}
        self.canal_ida.enviar(orden, ahora)
        self.historial_ordenes.append((ahora, v[:] if self.mando_habilitado else [0.0] * 3,
                                       1.0 / TASA_ORDEN))
        self.actualizar_prediccion()

    def calcular_onda(self, xm, activo):
        """Lado operador: u_m = √(b/2)·ẋ_m y F_m = b·ẋ_m − √(2b)·v_m.

        ẋ_m es la velocidad ordenada (control en velocidad) y v_m la onda que
        vuelve del robot (con retardo). Lado operador con IMPEDANCIA ADAPTADA:
        u_m no depende de v_m, así que la onda que vuelve se absorbe y no
        rebota. Con u_m = √(2b)·ẋ_m − v_m (la fórmula sin adaptar), el robot
        (que sigue la velocidad) refleja la onda entera y, como el operador
        también es una fuente de velocidad, la onda rebota sin amortiguarse:
        en pruebas_sim/prueba_v2_ondas.py salía una oscilación de periodo 2·RTT
        en el aire y fuerzas que tiraban de la mano hacia el objeto.
        Al operador se le aplica −F_m: en espacio libre es b·(ẋ_m(t−2T) − ẋ_m(t))
        (solo al acelerar o frenar) y en contacto, la fuerza del entorno
        retardada más un amortiguamiento b·ẋ_m."""
        if not activo:
            self.u_onda = [0.0, 0.0, 0.0]
            self.f_onda = [0.0, 0.0, 0.0]
            return
        b = self.b_onda
        vm = (self.tele.get('onda_v') if self.tele is not None else None) or [0.0, 0.0, 0.0]
        r = math.sqrt(2.0 * b)
        self.u_onda = [math.sqrt(b / 2.0) * xm[i] for i in range(3)]
        self.f_onda = [-(b * xm[i] - r * vm[i]) for i in range(3)]

    def actualizar_prediccion(self):
        """Display predictivo: telemetría retardada + órdenes aún no reflejadas."""
        t = self.tele
        if t is None or t['ee'] is None:
            self.ee_pred = self.yema_pred = self.dist_objeto = self.dist_cercano = None
            return
        dx = [0.0, 0.0, 0.0]
        for (ts, v, dt) in self.historial_ordenes:
            if ts > t['t_orden']:
                dx = [dx[i] + v[i] * dt for i in range(3)]
        self.ee_pred = [t['ee'][i] + dx[i] for i in range(3)]
        if t['yema'] is not None:
            self.yema_pred = [t['yema'][i] + dx[i] for i in range(3)]
        else:
            self.yema_pred = self.ee_pred[:]
        mejor = None
        for obj in self.objetos + [{'nombre': 'suelo', 'tipo': 'suelo'}]:
            if obj['tipo'] == 'suelo':
                d, nrm = self.yema_pred[2], [0.0, 0.0, 1.0]
            else:
                d, nrm = distancia_objeto(self.yema_pred, obj)
            if mejor is None or d < mejor[0]:
                mejor = (d, nrm, obj['nombre'])
        self.dist_objeto = mejor
        # Para la interfaz con cámaras: lo mismo, pero sin contar el suelo.
        # Con la interfaz de cámaras se puede elegir el objetivo con un clic.
        objetivo = self.estado_ui.objetivo if self.estado_ui is not None else None
        candidatos = [o for o in self.objetos if o['nombre'] == objetivo] or self.objetos
        self.dist_cercano = min(((*distancia_objeto(self.yema_pred, o), o['nombre'])
                                 for o in candidatos), key=lambda x: x[0], default=None)

    def modo_efectivo(self):
        modo = MODOS_HAPTICA[self.modo_haptica]
        if modo == 'AUTO':
            return 'SENSOR' if self.rtt == 0.0 else 'MODELO'
        return modo

    def paso_haptico(self):
        """50 Hz, lado operador."""
        ahora = time.monotonic()
        dt = min(0.04, max(0.001, ahora - self.t_ultima_haptica))
        self.t_ultima_haptica = ahora
        self.penetracion = 0.0
        if self.pub_haptic is None:
            return
        modo = self.modo_efectivo()
        tele_ok = self.tele is not None and ahora - self.t_tele < 0.3
        permitido = (self.haptica_armada and self.mando_habilitado and tele_ok and
                     not (modo == 'SENSOR' and self.rtt > 0.0 and not self.sensor_con_retardo))
        objetivo_base = [0.0, 0.0, 0.0]   # fuerza deseada en ejes del robot (N Omni)
        if self.pinza <= 0.3:
            self.fondo_agarre = None
        if permitido and modo == 'SENSOR' and self.tele['f_res'] is not None:
            f = self.tele['f_res']
            if self.pinza > 0.3:
                # Objeto agarrado: su peso se resta en ~T_FONDO_AGARRE s y solo se
                # reflejan los cambios (si no, desviaba el stylus; igual que v1).
                if self.fondo_agarre is None:
                    self.fondo_agarre = list(f)
                a = min(1.0, dt / T_FONDO_AGARRE)
                self.fondo_agarre = [self.fondo_agarre[i] + a * (f[i] - self.fondo_agarre[i])
                                     for i in range(3)]
                f = [f[i] - self.fondo_agarre[i] for i in range(3)]
            n = norma(f)
            if n > UMBRAL_CONTACTO:
                g = GANANCIA_HAPTICA * (n - UMBRAL_CONTACTO) / n
                objetivo_base = [self.haptic_sign * g * x for x in f]
            self.fuente_haptica = 'sensor /wrist_ft'
        elif permitido and modo == 'ONDAS':
            objetivo_base = [GANANCIA_ONDA * x for x in self.f_onda]
            self.fuente_haptica = f'variables de onda (b = {self.b_onda:.0f} N.s/m)'
        elif permitido and modo == 'MODELO' and self.dist_objeto is not None:
            d, nrm, _ = self.dist_objeto
            pen = RADIO_YEMA - d
            if pen > 0.0:
                self.penetracion = pen
                objetivo_base = [self.k_modelo * pen * x for x in nrm]
            self.fuente_haptica = 'modelo local (yema predicha)'
        # Sensación de mover el brazo (no en ONDAS, que ya lleva su b·ẋ_m):
        # amortiguamiento local opuesto a la velocidad ORDENADA (sin retardo,
        # así que es estable con cualquier retardo); mayor con la pinza cerrada.
        if permitido and modo != 'ONDAS':
            c = AMORT_LIBRE + (AMORT_CARGA if self.pinza > 0.3 else 0.0)
            objetivo_base = [objetivo_base[i] - c * self.v_orden[i] for i in range(3)]
        # Ejes robot -> ejes Omni: B^T con B = diag(signos) * axis_map.
        objetivo = [sum(self.axis_map[3*i+j] * self.signos[i] * objetivo_base[i]
                        for i in range(3)) for j in range(3)]
        mag = norma(objetivo)
        if mag > self.fmax:
            objetivo = [x * self.fmax / mag for x in objetivo]
        if not permitido:
            salida = [0.0, 0.0, 0.0]
        else:
            paso = min(2.0, max(0.6, 4.0 * self.fmax)) * dt   # ≤2 N/s: con 4 N/s el Omni saltó por velocidad (v1)
            salida = [self.fuerza_publicada[i] +
                      limitar(objetivo[i] - self.fuerza_publicada[i], -paso, paso)
                      for i in range(3)]
        self.publicar_haptica(salida)

    def publicar_haptica(self, f):
        if self.pub_haptic is None or not self.frame_omni:
            return
        m = WrenchStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frame_omni
        m.wrench.force.x, m.wrench.force.y, m.wrench.force.z = (float(c) for c in f)
        self.pub_haptic.publish(m)
        self.fuerza_publicada = list(f)

    def detener(self):
        """Parada de EMERGENCIA: canal independiente, sin retardo."""
        self.haptica_armada = False
        if self.lector_objetos is not None:
            self.lector_objetos.cerrar()
        if self.camaras is not None:
            self.camaras.cerrar()
        self.canal_ida.cola.clear()
        self.orden_remota = None
        for _ in range(5):
            try:
                self.publicar_velocidad([0.0] * 3, [0.0] * 3)
                self.publicar_haptica([0.0] * 3)
            except Exception as exc:
                print(f'AVISO: no se pudo enviar la parada: {exc}')
                return
            time.sleep(0.02)


# ---------------------------------------------------------------- interfaz
def texto(pant, fuente, msg, x, y, color=TEXTO):
    pant.blit(fuente.render(str(msg), True, color), (x, y))


def fmt3(v, d=3):
    return '  '.join(f'{c:+.{d}f}' for c in v) if v is not None else 'sin datos'


class Vista:
    """Proyección ortográfica de dos ejes del frame base en un rectángulo."""

    def __init__(self, rect, ejes, rango_h, rango_v, titulo):
        self.rect = pygame.Rect(rect)
        self.ejes = ejes
        self.rh, self.rv = rango_h, rango_v
        self.titulo = titulo
        aw = (self.rect.w - 20) / (rango_h[1] - rango_h[0])
        ah = (self.rect.h - 40) / (rango_v[1] - rango_v[0])
        self.esc = min(aw, ah)
        self.x0 = self.rect.x + 10 - rango_h[0] * self.esc
        self.y0 = self.rect.bottom - 10 + rango_v[0] * self.esc

    def px(self, p):
        h = p[self.ejes[0]]
        v = p[self.ejes[1]]
        if self.ejes == (0, 1):
            # Vista superior: X hacia arriba de la pantalla, Y hacia la izquierda
            # (como mirar el robot desde arriba con el robot detrás).
            cx = self.rect.centerx - v * self.esc
            cy = self.rect.bottom - 10 - (h - self.rh[0]) * self.esc
            return int(cx), int(cy)
        return int(self.x0 + h * self.esc), int(self.y0 - v * self.esc)

    def dibujar_fondo(self, pant, fuente):
        pygame.draw.rect(pant, PANEL, self.rect, border_radius=10)
        clip = pant.get_clip()
        pant.set_clip(self.rect)
        for k in range(-20, 21):
            c = k * 0.1
            for a, b in (((c, -5, 0), (c, 5, 0)), ((-5, c, 0), (5, c, 0))) if self.ejes == (0, 1) \
                    else (((c, 0, -5), (c, 0, 5)), ((-5, 0, c), (5, 0, c))):
                pygame.draw.line(pant, REJILLA, self.px(a), self.px(b), 1)
        pant.set_clip(clip)
        texto(pant, fuente, self.titulo, self.rect.x + 12, self.rect.y + 8, AZUL)


def dibujar_objeto(pant, vista, obj, resaltado):
    color = tuple(obj.get('color', [150, 150, 150]))
    borde = AMARILLO if resaltado else (230, 230, 230)
    c = obj['centro']
    if obj['tipo'] == 'esfera':
        r = max(2, int(obj['radio'] * vista.esc))
        pygame.draw.circle(pant, color, vista.px(c), r)
        pygame.draw.circle(pant, borde, vista.px(c), r, 2)
    else:
        # Proyección de las 8 esquinas (la caja puede estar girada) y su envolvente.
        h = [t / 2 for t in obj['tam']]
        q = obj.get('quat') or (0.0, 0.0, 0.0, 1.0)
        esquinas = []
        for sx in (-1, 1):
            for sy in (-1, 1):
                for sz in (-1, 1):
                    e = rotar_por_cuaternion([sx * h[0], sy * h[1], sz * h[2]], q)
                    esquinas.append(vista.px([c[i] + e[i] for i in range(3)]))
        poligono = envolvente(esquinas)
        if len(poligono) >= 3:
            pygame.draw.polygon(pant, color, poligono)
            pygame.draw.polygon(pant, borde, poligono, 2)


def envolvente(puntos):
    """Envolvente convexa 2D (cadena monótona)."""
    pts = sorted(set(puntos))
    if len(pts) <= 2:
        return pts

    def giro(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    inf, sup = [], []
    for p in pts:
        while len(inf) >= 2 and giro(inf[-2], inf[-1], p) <= 0:
            inf.pop()
        inf.append(p)
    for p in reversed(pts):
        while len(sup) >= 2 and giro(sup[-2], sup[-1], p) <= 0:
            sup.pop()
        sup.append(p)
    return inf[:-1] + sup[:-1]


def dibujar_vista(pant, vista, nodo, fuente):
    vista.dibujar_fondo(pant, fuente)
    clip = pant.get_clip()
    pant.set_clip(vista.rect)
    t = nodo.tele
    cercano = nodo.dist_objeto[2] if nodo.dist_objeto else None
    if vista.ejes == (0, 2):
        pygame.draw.line(pant, (120, 120, 120), vista.px((-5, 0, 0)), vista.px((5, 0, 0)), 3)
    for obj in sorted(nodo.objetos, key=lambda o: o['centro'][vista.ejes[0]]):
        dibujar_objeto(pant, vista, obj, obj['nombre'] == cercano)
    if t is not None and t['puntos']:
        pts = [vista.px(t['puntos'][f]) for f in ESLABONES if f in t['puntos']]
        if len(pts) > 1:
            pygame.draw.lines(pant, (150, 160, 175), False, pts, 7)
            for p in pts:
                pygame.draw.circle(pant, (90, 100, 115), p, 5)
    if t is not None and t['ee'] is not None:
        ee = vista.px(t['ee'])
        if t['yema'] is not None:
            pygame.draw.line(pant, AZUL, ee, vista.px(t['yema']), 4)
            pygame.draw.circle(pant, AZUL, vista.px(t['yema']), 6)
        pygame.draw.circle(pant, AZUL, ee, 5)
        if nodo.yema_pred is not None and nodo.rtt > 0.0:
            pygame.draw.circle(pant, AMARILLO, vista.px(nodo.yema_pred), 9, 2)
            if t['yema'] is not None:
                pygame.draw.line(pant, AMARILLO, vista.px(t['yema']), vista.px(nodo.yema_pred), 1)
        if t['f_res'] is not None and t['contacto'] and t['yema'] is not None:
            f = t['f_res']
            n = norma(f)
            largo = min(70.0, max(18.0, 0.8 * n)) / max(n, 1e-6) / vista.esc
            punta = [t['yema'][i] + f[i] * largo for i in range(3)]
            pygame.draw.line(pant, ROJO, vista.px(t['yema']), vista.px(punta), 4)
        # Línea vertical hasta el objeto/suelo de debajo (vista lateral).
        if vista.ejes == (0, 2) and nodo.yema_pred is not None and nodo.dist_objeto:
            y = nodo.yema_pred
            pygame.draw.line(pant, (110, 120, 135), vista.px(y), vista.px((y[0], y[1], 0.0)), 1)
    pant.set_clip(clip)


def dibujar(pant, nodo, fuentes, vistas):
    titulo, normal, peq = fuentes
    pant.fill(FONDO)
    ahora = time.monotonic()
    t = nodo.tele
    texto(pant, titulo, 'KINOVA GEN3 | TELEOPERACION PHANTOM OMNI  (v2: retardo + opcion 2)', 20, 12, AZUL)
    texto(pant, peq, 'Boton0/ESPACIO mover | Boton1 o F/G pinza | I pos. inicial | O orientar | R centrar | '
          'B tarar | H haptica | M modo', 20, 46, SUAVE)
    texto(pant, peq, '+/- retardo (por sentido) | 1/2/3 invertir eje | ESC parada de emergencia y salir',
          20, 66, SUAVE)

    # Estado y retardo
    pygame.draw.rect(pant, PANEL, (14, 92, 560, 128), border_radius=10)
    col = VERDE if nodo.mando_habilitado else ROJO
    texto(pant, normal, nodo.ultimo_estado[:52], 26, 100, col)
    rtt_ms = nodo.rtt * 1000
    texto(pant, peq, f'Retardo ida {nodo.canal_ida.retardo_ms} ms | vuelta '
          f'{nodo.canal_vuelta.retardo_ms} ms | RTT {rtt_ms:.0f} ms | jitter '
          f'{nodo.canal_ida.jitter_ms:.0f} ms | perdidas {nodo.canal_ida.perdida:.0%}',
          26, 132, AMARILLO if rtt_ms > 0 else SUAVE)
    edad = (ahora - t['t_envio']) * 1000 if t is not None else None
    texto(pant, peq, f'Edad de la telemetria: {edad:.0f} ms' if edad is not None
          else 'Sin telemetria del robot', 26, 152, SUAVE if t is not None else ROJO)
    texto(pant, peq, f'Compensacion: v_max {nodo.v_max:.2f}->{nodo.v_max_efectiva:.3f} m/s | '
          f'prediccion {"ON" if rtt_ms > 0 else "-"} | reflejo remoto '
          f'{"ON" if nodo.contact_block else "OFF"}', 26, 172, SUAVE)
    texto(pant, peq, f'Orientar pinza abajo (O): {"ON" if nodo.orientar else "OFF"}',
          26, 192, VERDE if nodo.orientar else SUAVE)

    # Tabla por ejes
    pygame.draw.rect(pant, PANEL, (14, 228, 560, 170), border_radius=10)
    texto(pant, normal, 'EJE   orden v     yema (retardada)   yema predicha', 26, 236, AZUL)
    ee = t['yema'] if t is not None else None
    for i, letra in enumerate('XYZ'):
        y = 268 + 30 * i
        texto(pant, normal, letra, 30, y)
        texto(pant, normal, f'{nodo.v_orden[i]:+.3f}', 80, y)
        texto(pant, normal, f'{ee[i]:+.3f} m' if ee else 'sin TF', 205, y, TEXTO if ee else ROJO)
        yp = nodo.yema_pred
        texto(pant, normal, f'{yp[i]:+.3f} m' if yp else '-', 400, y, AMARILLO)
        texto(pant, peq, f'signo {nodo.signos[i]:+d}', 505, y + 3, SUAVE)
    if nodo.dist_objeto:
        d, _, nombre = nodo.dist_objeto
        color = ROJO if d < 0.01 else (AMARILLO if d < 0.05 else VERDE)
        texto(pant, normal, f'Yema -> {nombre}: {d*100:+.1f} cm', 26, 362, color)

    # Sensores
    pygame.draw.rect(pant, PANEL, (14, 406, 560, 168), border_radius=10)
    texto(pant, normal, 'ROBOT REMOTO (telemetria)', 26, 414, AZUL)
    q = t['q'] if t is not None and t['q'] else None
    texto(pant, peq, 'q (rad): ' + (' '.join(f'{v:+.2f}' for v in q) if q else 'sin datos'), 26, 444)
    texto(pant, peq, f'F muneca {nodo.ft_frame} (N): {fmt3(t["f_raw"] if t else None, 1)}', 26, 466)
    fr = t['f_res'] if t is not None else None
    texto(pant, peq, f'F entorno {nodo.base} (N): ' + (fmt3(fr, 1) if fr is not None else
          'pulsa B para tarar'), 26, 488, ROJO if t and t['contacto'] else TEXTO)
    if t is not None and t['bloqueo']:
        texto(pant, peq, 'CONTACTO: avance bloqueado en el robot (reflejo local)', 26, 510, ROJO)
    elif t is not None and t.get('aviso_tope'):
        texto(pant, peq, t['aviso_tope'][:62], 26, 510, AMARILLO)
    texto(pant, peq, (f'Pinza: orden {nodo.pinza:.2f} | aplicada {t["pinza"]:.2f}' +
                      (' | SUJETO' if t.get('sujeto') else '')) if t
          else f'Pinza: orden {nodo.pinza:.2f}', 26, 532, VERDE if t and t.get('sujeto') else TEXTO)
    texto(pant, peq, f'w orientacion: {norma(t["w_real"]):.2f} rad/s' if t else '', 330, 532, SUAVE)

    # Háptica
    pygame.draw.rect(pant, PANEL, (14, 582, 560, 110), border_radius=10)
    if nodo.pub_haptic is None:
        estado = 'BLOQUEADA (iniciar con -p enable_haptics:=true)'
    elif t is None or not t['tarado']:
        estado = 'SIN TARAR (B sin contacto)'
    else:
        estado = 'ARMADA' if nodo.haptica_armada else 'DESACTIVADA (H)'
    texto(pant, normal, f'HAPTICA: {estado}', 26, 590, VERDE if nodo.haptica_armada else SUAVE)
    modo = MODOS_HAPTICA[nodo.modo_haptica]
    texto(pant, peq, f'Modo (M): {modo} -> {nodo.modo_efectivo()} | fuente: {nodo.fuente_haptica}',
          26, 622)
    texto(pant, peq, f'Fuerza al Omni: {norma(nodo.fuerza_publicada):.3f} N (max {nodo.fmax:.2f}) | '
          f'penetracion modelo: {nodo.penetracion*1000:.1f} mm', 26, 644)
    if nodo.modo_efectivo() == 'ONDAS':
        texto(pant, peq, f'Ondas: u {fmt3(nodo.u_onda, 2)} | F reflejada {norma(nodo.f_onda):.1f} N',
              26, 666, SUAVE)
    if nodo.modo_efectivo() == 'SENSOR' and nodo.rtt > 0:
        texto(pant, peq, 'Modo SENSOR con retardo: bloqueado (inestable). Usa AUTO/MODELO.',
              26, 666, ROJO)

    # Avisos
    err = (t['error_tf'] if t is not None else '') or nodo.error_tf
    if err:
        texto(pant, peq, err[:80], 20, 700, ROJO)
    if t is not None and t['contacto'] and nodo.dist_objeto and nodo.dist_objeto[0] > 0.03:
        texto(pant, peq, 'Contacto medido lejos de objetos del modelo: objeto no modelado?',
              20, 720, AMARILLO)
    texto(pant, peq, f'Objetos: {len(nodo.objetos)} | fuente: {nodo.fuente_objetos}', 20, 736,
          VERDE if nodo.fuente_objetos.startswith('Gazebo') else AMARILLO)
    texto(pant, peq, 'Vistas: azul = robot (retardado) | amarillo = yema predicha', 20, 756, SUAVE)
    texto(pant, peq, 'rojo = fuerza del entorno | borde amarillo = objeto mas cercano', 20, 776, SUAVE)

    for v in vistas:
        dibujar_vista(pant, v, nodo, normal)
    pygame.display.flip()


def ejecutar():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = TeleopP4V2()
    pygame.init()
    pant = pygame.display.set_mode((1280, 800))
    pygame.display.set_caption('Práctica 4 v2 - Teleoperación Kinova con Phantom Omni')
    fuentes = (pygame.font.SysFont('dejavusans', 20, bold=True),
               pygame.font.SysFont('dejavusans', 17),
               pygame.font.SysFont('dejavusans', 14))
    ui = nodo.estado_ui
    vistas = [Vista((585, 92, 680, 340), (0, 1), (-0.25, 0.95), (-0.6, 0.6),
                    'VISTA SUPERIOR (X arriba, Y a la izquierda)'),
              Vista((585, 440, 680, 352), (0, 2), (-0.35, 1.0), (-0.02, 0.95),
                    'VISTA LATERAL (X derecha, Z arriba)')]
    reloj = pygame.time.Clock()
    siguiente = time.monotonic()
    activo = True
    try:
        while activo and rclpy.ok():
            for _ in range(15):
                rclpy.spin_once(nodo, timeout_sec=0.0)
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT:
                    activo = False
                elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1 and ui is not None:
                    ui.clic(ev.pos)
                elif ev.type == pygame.KEYDOWN and ev.key == pygame.K_TAB and ui is not None:
                    ui.siguiente_camara()
                elif ev.type == pygame.KEYDOWN:
                    k = ev.key
                    if k == pygame.K_ESCAPE:
                        activo = False
                    elif k == pygame.K_r:
                        nodo.centrar()
                    elif k == pygame.K_b:
                        nodo.tarar()
                    elif k == pygame.K_h:
                        nodo.alternar_haptica()
                    elif k == pygame.K_m:
                        nodo.modo_haptica = (nodo.modo_haptica + 1) % len(MODOS_HAPTICA)
                        nodo.haptica_armada = False
                        nodo.u_onda = [0.0, 0.0, 0.0]
                        nodo.f_onda = [0.0, 0.0, 0.0]
                        nodo.ultimo_estado = (f'Modo háptico {MODOS_HAPTICA[nodo.modo_haptica]} '
                                              '(háptica desarmada, pulsa H)')
                    elif k == pygame.K_i:
                        nodo.iniciar_home()
                    elif k == pygame.K_o:
                        nodo.orientar = not nodo.orientar
                    elif k in (pygame.K_1, pygame.K_2, pygame.K_3):
                        nodo.cambiar_signo({pygame.K_1: 0, pygame.K_2: 1, pygame.K_3: 2}[k])
                    elif k in (pygame.K_EQUALS, pygame.K_PLUS, pygame.K_KP_PLUS):
                        nodo.fijar_retardo(nodo.canal_ida.retardo_ms + RETARDO_PASO_MS)
                    elif k in (pygame.K_MINUS, pygame.K_KP_MINUS):
                        nodo.fijar_retardo(nodo.canal_ida.retardo_ms - RETARDO_PASO_MS)
            teclas = pygame.key.get_pressed()
            foco = pygame.key.get_focused()
            mover = activo and ((foco and bool(teclas[pygame.K_SPACE])) or nodo.deadman_omni)
            abrir = activo and foco and bool(teclas[pygame.K_f])
            cerrar = activo and foco and bool(teclas[pygame.K_g])
            ahora = time.monotonic()
            if ahora >= siguiente:
                nodo.paso(mover, abrir, cerrar)
                siguiente = ahora + 1.0 / TASA_ORDEN
            if ui is not None:
                interfaz_camaras.dibujar(pant, nodo, fuentes, ui)
                activo = activo and not ui.salir        # botón «Parar y salir»
            else:
                dibujar(pant, nodo, fuentes, vistas)
            reloj.tick(60)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.detener()
        pygame.quit()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    ejecutar()

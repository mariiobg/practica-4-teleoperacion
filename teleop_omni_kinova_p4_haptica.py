#!/usr/bin/env python3
"""Práctica 4 (ROS 2 Jazzy): Phantom Omni -> Kinova Gen3 en Gazebo.

Adaptado a los topics y tipos REALES del paquete gen3_ft_sim:
    /tool_twist_vel : geometry_msgs/msg/Twist. OJO: gen3_cartesian_controller
                      calcula el Jacobiano en base_link, así que la velocidad
                      lineal se interpreta en el frame BASE (no en el de la pinza).
    /gripper_cmd    : std_msgs/msg/Float64 (0 abierta, 1 cerrada)
    /wrist_ft       : geometry_msgs/msg/Wrench (SIN cabecera). El sensor está en
                      joint_7 con <frame>child</frame>, es decir bracelet_link,
                      y measure_direction child_to_parent: tras tarar, el residuo
                      es la fuerza que el entorno ejerce sobre la pinza.

Controles:
    Mantener ESPACIO o botón 0 del stylus : habilitar movimiento y háptica
    Botón 1 del stylus : alternar pinza abierta/cerrada
    B                : calibrar fuerza cero (sin tocar objetos)
    H                : activar/desactivar háptica (si enable_haptics:=true)
    R                : fijar posición actual del Omni como referencia
    J/L, Y/K, U/M    : ajustar offset visual X, Y, Z
    P                : guardar axis_map y offset en JSON compartido
    F / G            : abrir / cerrar pinza (mantener pulsado)
    1 / 2 / 3        : invertir sentido de X / Y / Z del comando, respectivamente
    + / -            : aumentar / disminuir retardo de simulación
    ESC              : detener movimiento y salir

Se utiliza la misma matriz y offset de gravity_well_reubicable3.py. La matriz
corrige la dirección del desplazamiento. El offset es SOLO visual y se cancela
al calcular el desplazamiento respecto de la referencia. NOTA: los Twist del
Kinova son en el marco TOOL, diferente del marco visual del Phantom; las teclas
1/2/3 permiten corregir signos, pero si existe una ROTACIÓN entre marcos hace
falta una transformación adicional usando TF o calibración.

Seguridad: Kinova únicamente SIMULADO, Phantom Omni REAL.
La salida física solo se crea si enable_haptics:=true. Además se requiere
calibración B sin contacto y activación manual H, mientras ESPACIO esté pulsado.
El frame de /wrist_ft se lleva al frame de herramienta usando TF (si existe).
Cuando el frame de fuerza no puede transformarse, NO se generan fuerzas.
"""

import math
import time
import json
import os
from pathlib import Path
from collections import deque

import pygame
import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Wrench, WrenchStamped
from visualization_msgs.msg import Marker
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions
try:
    from tf2_ros import Buffer, TransformListener
except ImportError:  # No interrumpe la teleoperación básica.
    Buffer = TransformListener = None
from sensor_msgs.msg import JointState, Joy
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
try:
    import guardia_topes
except ImportError:  # sin numpy o sin el módulo: sin reflejo de tope
    guardia_topes = None
import agarre
import control_fuerza
from std_msgs.msg import Float64


# Misma matriz axis_map del gravity_well_reubicable3.py:
#     X_viz=-X_omni; Y_viz=Z_omni; Z_viz=Y_omni
# La matriz y el offset se pueden recuperar del JSON guardado con 'g'
# en el pozo de gravedad. El offset afecta SOLO a la representación;
# para mover el Kinova se usan diferencias entre posiciones, así que
# el offset no debe sumarse a la velocidad.
AXIS_MAP_DEFECTO = [-1.0, 0.0, 0.0,
                     0.0, 0.0, 1.0,
                     0.0, 1.0, 0.0]
OFFSET_DEFECTO = [0.0, 0.0, 0.0]
CONFIG_COMPARTIDA = '/alumno/gravity_well_config.json'
PASO_OFFSET = 0.005  # m por tecla


def transformar(p, matriz):
    return [sum(matriz[3 * i + j] * p[j] for j in range(3)) for i in range(3)]


def es_matriz_ortogonal(m):
    if not isinstance(m, list) or len(m) != 9 or not all(
            isinstance(v, (int, float)) and math.isfinite(v) for v in m):
        return False
    filas = [m[0:3], m[3:6], m[6:9]]
    for i in range(3):
        for j in range(3):
            producto = sum(filas[i][k] * filas[j][k] for k in range(3))
            if abs(producto - (1.0 if i == j else 0.0)) > 1e-3:
                return False
    return True


def leer_configuracion():
    """Lee el mismo JSON del pozo; prioriza el montaje persistente /alumno."""
    for ruta in (os.environ.get('OMNI_GRAVITY_CONFIG'), CONFIG_COMPARTIDA,
                 os.path.expanduser('~/gravity_well_config.json')):
        if not ruta or not os.path.isfile(ruta):
            continue
        try:
            with open(ruta, 'r', encoding='utf-8') as f:
                datos = json.load(f)
            if not isinstance(datos, dict):
                continue
            matriz = datos.get('axis_map', AXIS_MAP_DEFECTO)
            offset = datos.get('marker_offset', OFFSET_DEFECTO)
            if not es_matriz_ortogonal(matriz):
                raise ValueError('axis_map no es una matriz ortogonal 3x3')
            if (not isinstance(offset, list) or len(offset) != 3 or
                    not all(isinstance(x, (int, float)) and math.isfinite(x)
                            for x in offset)):
                raise ValueError('marker_offset debe tener 3 números finitos')
            return ([float(v) for v in matriz], [float(v) for v in offset], ruta)
        except (OSError, ValueError, TypeError) as exc:
            print(f'AVISO: configuración {ruta} no válida: {exc}')
    return (AXIS_MAP_DEFECTO[:], OFFSET_DEFECTO[:], 'predeterminada (offset = 0)')


TASA = 20                       # Hz (igual que el script del profesor)
# Valores por defecto (parámetros gain, deadzone, v_max). Los de omni_teleop.py
# que funcionaron con el Omni real eran gain 2.0 y v_max 0.1.
GANANCIA = 2.0                # m/s por m de desplazamiento respecto a referencia
ZONA_MUERTA = 0.005           # m
VELOCIDAD_MAX = 0.10          # m/s; el tope absoluto es 0.2 (script del profe)
VELOCIDAD_TOPE = 0.2
FUERZA_CONTACTO_OBJ = 5.0     # N; por encima, la pinza cede
K_ADMITANCIA = 0.0006         # (m/s)/N de exceso
V_RETIRADA_MAX = 0.02         # m/s
# Posición inicial (recomendación del profesor): pinza HACIA ABAJO encima de
# la zona de los objetos. Se llega pasando por un punto intermedio para salir
# de la singularidad del brazo vertical.
HOME_INTERMEDIO = [0.40, 0.0, 0.70]
HOME_DEFECTO = [0.45, 0.0, 0.45]
KP_HOME = 1.0                 # (m/s)/m
V_HOME = 0.08                 # m/s
TIMEOUT_HOME = 120.0          # s
KP_ORIENTACION = 1.0          # rad/s por rad de error
W_MAX_ORIENTACION = 0.4       # rad/s (tope del controlador 0.8)
VELOCIDAD_PINZA = 1.0         # recorrido completo por segundo (botón del Omni)
ARM_JOINTS = [f'joint_{i}' for i in range(1, 8)]
MAX_ANTIGUEDAD_OMNI = 0.30    # s; parada si se pierden los datos
PASO_PINZA = 0.025            # por ciclo, ~2 s entre abierto/cerrado
RETARDO_PASO_MS = 50
RETARDO_MAX_MS = 1000

# Parámetros hápticos CONSERVADORES. No incrementar sin supervisión.
TASA_HAPTICA = 50.0            # Hz; se procesa desde el bucle de Pygame (60 Hz)
FMAX_HAPTICA = 0.15            # N por defecto (parámetro haptic_max_force)
FMAX_HAPTICA_TOPE = 1.0        # N; tope absoluto aunque se pida más
NORMA_FT_ABSURDA = 5000.0      # N; solo se descartan lecturas sin sentido
GANANCIA_HAPTICA = 0.05        # N Omni / N de contacto (antes 0.015: con el control de fuerza no se notaba)
UMBRAL_CONTACTO = 1.5         # N respecto a la lectura de referencia
MAX_ANTIGUEDAD_FUERZA = 0.25  # s; al perder lectura se envía fuerza cero
ALFA_FILTRO = 0.25            # suavizado de medida
AMORT_LIBRE = 1.5             # N/(m/s): fuerza al mover el brazo en vacío (0.1 m/s -> 0.15 N)
AMORT_CARGA = 3.0             # N/(m/s) extra con la pinza cerrada (0.1 m/s -> 0.45 N en total)
T_FONDO_AGARRE = 1.0          # s: con objeto agarrado, se resta su peso en ~1 s
RAMPA_HAPTICA = 2.0           # N/s, límite de variación de la orden (0.6 no se notaba; 4.0 disparó el límite de velocidad del Omni)

FONDO = (18, 24, 34)
PANEL = (32, 43, 59)
TEXTO = (232, 238, 247)
SUAVE = (160, 179, 201)
AZUL = (112, 177, 246)
VERDE = (114, 224, 164)
ROJO = (248, 120, 120)
AMARILLO = (245, 205, 95)


def norma(v):
    return math.sqrt(sum(x*x for x in v))


def rotar_por_cuaternion(v, q):
    """Rotar un vector usando quaternion (x,y,z,w), de manera robusta."""
    qn = math.sqrt(sum(float(c)*float(c) for c in q))
    if qn < 1e-9 or not math.isfinite(qn):
        raise ValueError('Quaternion TF inválido')
    x,y,z,w = (float(t)/qn for t in q)
    # Matriz de rotación quaternion -> marco destino.
    return [
        (1-2*(y*y+z*z))*v[0] + 2*(x*y-z*w)*v[1] + 2*(x*z+y*w)*v[2],
        2*(x*y+z*w)*v[0] + (1-2*(x*x+z*z))*v[1] + 2*(y*z-x*w)*v[2],
        2*(x*z-y*w)*v[0] + 2*(y*z+x*w)*v[1] + (1-2*(x*x+y*y))*v[2],
    ]


def limitar(x, minimo, maximo):
    return max(minimo, min(maximo, x))


def poner_texto(pantalla, fuente, mensaje, x, y, color=TEXTO):
    imagen = fuente.render(str(mensaje), True, color)
    pantalla.blit(imagen, (x, y))


class TeleopOmniKinova(Node):
    def __init__(self):
        super().__init__('teleop_omni_kinova_p4')

        # Tipos y topics tomados del script ORIGINAL del profesor.
        self.pub_vel = self.create_publisher(Twist, '/tool_twist_vel', 10)
        self.pub_pinza = self.create_publisher(Float64, '/gripper_cmd', 10)

        self.declare_parameter('omni_pose_topic', '/arm/measured_cp')
        self.declare_parameter('omni_force_topic', '/arm/servo_cf')
        self.declare_parameter('ft_topic', '/wrist_ft')
        # /wrist_ft no tiene header: el frame se conoce por el launch (joint_7 child).
        self.declare_parameter('ft_frame', 'bracelet_link')
        self.declare_parameter('ee_frame', 'end_effector_link')
        # Botones del stylus (sensor_msgs/Joy), como en omni_teleop.py:
        # botón 0 = hombre muerto (igual que ESPACIO), botón 1 = alternar pinza.
        self.declare_parameter('omni_buttons_topic', '/arm/front')
        self.declare_parameter('deadman_button', 0)
        # El driver sensable_phantom publica CADA botón en su topic, con un solo
        # elemento: delantero en /arm/front y trasero en /arm/back (comprobado
        # con el Omni real el 2026-12-03). Si gripper_buttons_topic es igual a
        # omni_buttons_topic, se leen los dos índices del mismo mensaje.
        self.declare_parameter('joint_limit_guard', True)   # reflejo de tope (guardia_topes.py)
        self.declare_parameter('grip_detect', True)         # agarre con detección (agarre.py)
        self.declare_parameter('grip_squeeze', agarre.APRIETE)
        self.declare_parameter('gripper_buttons_topic', '/arm/back')
        self.declare_parameter('gripper_button', 0)
        # 0.001 si /arm/measured_cp viniera en milímetros.
        self.declare_parameter('pos_scale', 1.0)
        self.declare_parameter('gain', GANANCIA)
        self.declare_parameter('deadzone', ZONA_MUERTA)
        self.declare_parameter('v_max', VELOCIDAD_MAX)
        self.pos_scale = float(self.get_parameter('pos_scale').value)
        self.gain = float(self.get_parameter('gain').value)
        self.deadzone = max(0.0, float(self.get_parameter('deadzone').value))
        self.v_max = limitar(float(self.get_parameter('v_max').value), 0.0, VELOCIDAD_TOPE)
        self.boton_deadman = int(self.get_parameter('deadman_button').value)
        self.boton_pinza = int(self.get_parameter('gripper_button').value)
        self.botones = []
        self.deadman_omni = False
        self.objetivo_pinza = None
        self.ft_frame = str(self.get_parameter('ft_frame').value).strip().lstrip('/')
        self.ee_frame = str(self.get_parameter('ee_frame').value).strip().lstrip('/')
        qos_omni = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub_omni = self.create_subscription(
            PoseStamped, str(self.get_parameter('omni_pose_topic').value),
            self.recibir_omni, qos_omni)
        self.sub_botones = self.create_subscription(
            Joy, str(self.get_parameter('omni_buttons_topic').value),
            self.recibir_botones, 10)
        self.topic_pinza = str(self.get_parameter('gripper_buttons_topic').value)
        self.pinza_mismo_topic = (not self.topic_pinza or self.topic_pinza ==
                                  str(self.get_parameter('omni_buttons_topic').value))
        self.botones_pinza = []
        if not self.pinza_mismo_topic:
            self.create_subscription(Joy, self.topic_pinza, self.recibir_boton_pinza, 10)
        self.sub_fuerza = self.create_subscription(
            Wrench, str(self.get_parameter('ft_topic').value),
            self.recibir_fuerza, qos_omni)
        self.sub_articulaciones = self.create_subscription(
            JointState, '/joint_states', self.recibir_articulaciones, qos_omni)

        # Protección: el publicador al hardware NO existe salvo habilitación
        # explícita en la línea de comandos.
        self.declare_parameter('enable_haptics', False)
        # Frame en el que gen3_cartesian_controller interpreta /tool_twist_vel.
        self.declare_parameter('control_frame', 'base_link')
        self.declare_parameter('haptic_sign', 1.0)  # Cambiar solo después de calibrar
        self.declare_parameter('haptic_max_force', FMAX_HAPTICA)
        # Bloquea la componente de velocidad que empuja contra un contacto.
        self.declare_parameter('contact_block', True)
        self.declare_parameter('delay_ms', 0)        # retardo inicial de las órdenes (+/- lo cambia)
        self.declare_parameter('home_on_start', True)
        self.declare_parameter('home_position', HOME_DEFECTO)
        self.enable_haptics = bool(self.get_parameter('enable_haptics').value)
        self.tool_frame = str(self.get_parameter('control_frame').value)
        self.guardia = bool(self.get_parameter('joint_limit_guard').value) and guardia_topes is not None
        self.aviso_tope = ''
        self.fmax_haptica = limitar(float(self.get_parameter('haptic_max_force').value),
                                    0.0, FMAX_HAPTICA_TOPE)
        self.contact_block = bool(self.get_parameter('contact_block').value)
        self.haptic_sign = float(self.get_parameter('haptic_sign').value)
        if self.haptic_sign not in (-1.0, 1.0):
            raise ValueError('haptic_sign tiene que ser +1 o -1')
        self.pub_haptic = (self.create_publisher(
                               WrenchStamped,
                               str(self.get_parameter('omni_force_topic').value), 10)
                           if self.enable_haptics else None)
        self.tf_buffer = Buffer() if Buffer is not None else None
        self.tf_listener = (TransformListener(self.tf_buffer, self, spin_thread=False)
                            if self.tf_buffer is not None else None)
        self.haptica_armada = False
        self.fuerza_tool = None
        self.frame_fuerza = ''
        self.error_tf = ''
        self.t_fuerza_tool = 0.0
        self.historial_fuerza = deque(maxlen=30)
        self.bias_fuerza = None
        self.fuerza_filtrada = [0.0, 0.0, 0.0]
        self.fuerza_publicada = [0.0, 0.0, 0.0]
        self.t_ultima_orden = time.monotonic()
        self.contacto_n = 0.0
        self.mando_habilitado = False
        self.ee_pos = None             # posición del extremo en control_frame
        self.ee_quat = None
        # O: orientar la pinza hacia abajo (el robot arranca apuntando arriba
        # y la teleoperación solo traslada, así que sin esto no se puede
        # tocar un objeto con los dedos).
        self.orientar = False
        self.w_enviada = [0.0, 0.0, 0.0]
        self.home = [float(v) for v in self.get_parameter('home_position').value]
        self.homing = bool(self.get_parameter('home_on_start').value)
        self.home_fase = 0
        self.t_home = time.monotonic()
        self.t_ee = 0.0
        self.contacto_bloqueado = False
        self.ctrl_fuerza = control_fuerza.ControlFuerza()
        self.fondo_agarre = None
        self.create_timer(1.0 / TASA_HAPTICA, self.paso_haptico)
        self.create_timer(0.05, self.actualizar_extremo)

        self.axis_map, self.marker_offset, self.config_origen = leer_configuracion()
        # Los ajustes se guardan en la carpeta compartida, no en el Docker --rm.
        self.config_destino = os.environ.get('OMNI_GRAVITY_CONFIG') or CONFIG_COMPARTIDA
        self.frame_omni = None
        qos_marker = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_marker = self.create_publisher(Marker, '/teleop/omni_marker', qos_marker)
        self.create_timer(0.1, self.publicar_marker)

        self.omni = None
        self.omni_sin_transformar = None
        self.t_omni = 0.0
        self.referencia = None
        self.signos = [1, 1, 1]
        self.antes_habilitado = False
        self.velocidad_enviada = [0.0, 0.0, 0.0]
        self.pinza = 0.0
        self.fuerza_muneca = None
        self.t_fuerza = 0.0
        self.articulaciones = []
        self.dedo = None                   # finger_joint (rad)
        self.agarre = (agarre.DetectorAgarre(float(self.get_parameter('grip_squeeze').value))
                       if bool(self.get_parameter('grip_detect').value) else None)
        self.pinza_enviada = 0.0
        self.retardo_ms = int(max(0, min(RETARDO_MAX_MS, int(self.get_parameter('delay_ms').value))))
        self.cola = deque(maxlen=60)
        self.ultimo_estado = 'Esperando posición del Phantom Omni...'
        self.habilitado = False

        self.get_logger().info(
            f'Control: /tool_twist_vel (Twist, frame {self.tool_frame}) y '
            '/gripper_cmd (Float64), a 20 Hz. '
            'Mantén ESPACIO para mover. Haptica ' +
            (f'DISPONIBLE (max {self.fmax_haptica:.2f} N): B calibrar, H activar'
             if self.enable_haptics
             else 'DESACTIVADA (sin publicador físico).'))
        self.get_logger().info(
            f'Transformación/offset cargados de: {self.config_origen}. '
            f'axis_map={self.axis_map}; offset={self.marker_offset} m.')

    def recibir_omni(self, msg):
        p = [self.pos_scale * msg.pose.position.x,
             self.pos_scale * msg.pose.position.y,
             self.pos_scale * msg.pose.position.z]
        if not all(math.isfinite(v) for v in p):
            return
        self.omni_sin_transformar = p
        self.frame_omni = msg.header.frame_id
        self.omni = self.posicion_visual(p)
        self.t_omni = time.monotonic()
        if self.referencia is None:
            self.referencia = self.omni[:]

    def posicion_visual(self, p):
        v = transformar(p, self.axis_map)
        return [v[i] + self.marker_offset[i] for i in range(3)]

    def cambiar_offset(self, eje, sentido):
        self.marker_offset[eje] = round(
            self.marker_offset[eje] + sentido * PASO_OFFSET, 6)
        if self.omni_sin_transformar is not None:
            self.omni = self.posicion_visual(self.omni_sin_transformar)
        # Evita velocidades súbitas al modificar el desplazamiento visual.
        self.centrar()
        self.ultimo_estado = f'Offset visual: {self.marker_offset} m (P para guardar)'

    def guardar_configuracion(self):
        # Conservar 'center' y cualquier otro dato que hubiera guardado el pozo.
        datos = {}
        destino = self.config_destino
        if os.path.isfile(destino):
            try:
                with open(destino, 'r', encoding='utf-8') as f:
                    anterior = json.load(f)
                if isinstance(anterior, dict):
                    datos = anterior
            except (OSError, ValueError):
                pass
        datos['axis_map'] = list(self.axis_map)
        datos['marker_offset'] = list(self.marker_offset)
        try:
            Path(destino).parent.mkdir(parents=True, exist_ok=True)
            temporal = destino + '.tmp'
            with open(temporal, 'w', encoding='utf-8') as f:
                json.dump(datos, f, indent=2)
            os.replace(temporal, destino)
        except OSError as exc:
            self.ultimo_estado = f'No se pudo guardar offset: {exc}'
            return
        self.config_origen = destino
        self.ultimo_estado = 'Offset guardado en ' + destino
        self.get_logger().info(self.ultimo_estado)

    def publicar_marker(self):
        # Este marcador sigue la misma convención de dibujo del pozo anterior.
        # NO representa por sí mismo la posición del efector Kinova en Gazebo.
        if self.omni is None or not self.frame_omni:
            return
        m = Marker()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frame_omni
        m.ns = 'teleop_omni_visual'
        m.id = 0
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = self.omni
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.015
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.8, 1.0, 1.0
        self.pub_marker.publish(m)

    def recibir_fuerza(self, msg):
        # La fuerza del sensor puede expresarse en un frame distinto al de la
        # velocidad cartesiana. No asumir que 'wrist' equivale a 'tool'.
        # Las fuerzas grandes NO se descartan (empujar un objeto estático con
        # control de velocidad genera cientos de N); la salida ya se satura.
        f = msg.force
        valores = [f.x, f.y, f.z]
        if not all(math.isfinite(v) for v in valores) or norma(valores) > NORMA_FT_ABSURDA:
            return
        self.fuerza_muneca = valores
        self.t_fuerza = time.monotonic()
        self.frame_fuerza = self.ft_frame
        if self.frame_fuerza == self.tool_frame:
            f_tool = valores
        else:
            if self.tf_buffer is None:
                self.error_tf = 'No se dispone de tf2_ros'
                self.fuerza_tool = None
                return
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.tool_frame, self.frame_fuerza, Time())
                r = transform.transform.rotation
                f_tool = rotar_por_cuaternion(valores, (r.x, r.y, r.z, r.w))
            except Exception as exc:
                self.error_tf = (f'Sin TF {self.frame_fuerza} -> {self.tool_frame}: '
                                 f'{str(exc)[:85]}')
                self.fuerza_tool = None
                return
        self.error_tf = ''
        self.fuerza_tool = f_tool
        self.t_fuerza_tool = time.monotonic()
        self.historial_fuerza.append(f_tool[:])

    def actualizar_extremo(self):
        """Posición del extremo del Kinova (feedback de posición remota)."""
        if self.tf_buffer is None:
            return
        try:
            t = self.tf_buffer.lookup_transform(self.tool_frame, self.ee_frame, Time())
        except Exception:
            return
        p = t.transform.translation
        self.ee_pos = [p.x, p.y, p.z]
        r = t.transform.rotation
        self.ee_quat = (r.x, r.y, r.z, r.w)
        self.t_ee = time.monotonic()

    def residuo_fuerza(self):
        """Fuerza del entorno sobre la pinza en control_frame (None si no hay)."""
        if (self.fuerza_tool is None or self.bias_fuerza is None or
                time.monotonic() - self.t_fuerza_tool > MAX_ANTIGUEDAD_FUERZA):
            return None
        return [self.fuerza_tool[i] - self.bias_fuerza[i] for i in range(3)]

    def calibrar_cero_haptico(self):
        """B: tarar la muñeca con la herramienta quieta y sin tocar objetos."""
        if (self.fuerza_tool is None or
                time.monotonic() - self.t_fuerza_tool > MAX_ANTIGUEDAD_FUERZA or
                len(self.historial_fuerza) < 10):
            self.ultimo_estado = 'No es posible tarar: falta fuerza reciente en frame tool'
            return
        self.haptica_armada = False
        self.bias_fuerza = [sum(v[i] for v in self.historial_fuerza) /
                            len(self.historial_fuerza) for i in range(3)]
        self.fuerza_filtrada = [0.0, 0.0, 0.0]
        self.contacto_n = 0.0
        self.publicar_haptica([0.0, 0.0, 0.0])
        self.ultimo_estado = 'Cero de fuerza guardado. Pulsa H para habilitar'

    def alternar_haptica(self):
        if not self.enable_haptics:
            self.ultimo_estado = 'Haptica bloqueada: iniciar con enable_haptics:=true'
            return
        if self.bias_fuerza is None:
            self.ultimo_estado = 'Primero pulsa B sin tocar objetos para tarar'
            return
        if (self.fuerza_tool is None or
                time.monotonic() - self.t_fuerza_tool > MAX_ANTIGUEDAD_FUERZA):
            self.ultimo_estado = 'Haptica bloqueada: falta fuerza en frame tool'
            return
        self.haptica_armada = not self.haptica_armada
        if not self.haptica_armada:
            self.publicar_haptica([0.0, 0.0, 0.0])
        self.ultimo_estado = ('Haptica ARMADA (solo con ESPACIO)'
                              if self.haptica_armada else 'Haptica APAGADA')

    def publicar_haptica(self, force):
        if self.pub_haptic is None or not self.frame_omni:
            return
        msg = WrenchStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_omni
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = force
        self.pub_haptic.publish(msg)
        self.fuerza_publicada = list(force)

    def paso_haptico(self):
        """50 Hz: reflejar contacto de Gazebo, con deadman, filtro y watchdog."""
        ahora = time.monotonic()
        dt = min(0.04, max(0.001, ahora - self.t_ultima_orden))
        self.t_ultima_orden = ahora
        fuerza_ok = (self.fuerza_tool is not None and self.bias_fuerza is not None
                     and ahora - self.t_fuerza_tool < MAX_ANTIGUEDAD_FUERZA)
        # El filtro se actualiza SIEMPRE (lo usa también el bloqueo por
        # contacto), aunque la háptica física no esté habilitada.
        if fuerza_ok:
            residual = [self.fuerza_tool[i] - self.bias_fuerza[i] for i in range(3)]
            self.fuerza_filtrada = [
                ALFA_FILTRO * residual[i] + (1-ALFA_FILTRO) * self.fuerza_filtrada[i]
                for i in range(3)]
            self.contacto_n = norma(self.fuerza_filtrada)
        else:
            self.contacto_n = 0.0
            self.fuerza_filtrada = [0.0, 0.0, 0.0]
        if self.pub_haptic is None:
            return
        datos_ok = (fuerza_ok and self.omni is not None
                    and ahora - self.t_omni < MAX_ANTIGUEDAD_OMNI)
        # Desactivar la fuerza al perder el foco, ESPACIO, posiciones o sensor.
        # No reflejar mientras se simula retardo de red: evita una respuesta
        # retardada potencialmente inestable hasta realizar una validación.
        permitido = (datos_ok and self.haptica_armada and
                     self.mando_habilitado and self.retardo_ms == 0)
        objetivo = [0.0, 0.0, 0.0]
        if datos_ok:
            # Intensidad: la mayor entre la fuerza medida (sobre el umbral) y la
            # fuerza deseada del control de fuerza (lo que empuja el operador).
            # La medida es a golpes (contacto rígido); la deseada es continua
            # mientras el control de fuerza está en contacto: así se nota una
            # pared en vez de pulsos sueltos.
            cf = self.ctrl_fuerza
            f_med = self.fuerza_filtrada
            if self.pinza_enviada > 0.3:
                # Objeto agarrado: su peso es un fondo que se resta poco a poco
                # (constante T_FONDO_AGARRE); solo se reflejan los cambios (golpes
                # del objeto contra algo, tirón al levantar). Con el peso entero
                # el stylus se desviaba y, al mandar velocidad, el robot también.
                if self.fondo_agarre is None:
                    self.fondo_agarre = list(f_med)
                a = min(1.0, dt / T_FONDO_AGARRE)
                self.fondo_agarre = [self.fondo_agarre[i] + a * (f_med[i] - self.fondo_agarre[i])
                                     for i in range(3)]
                f_med = [f_med[i] - self.fondo_agarre[i] for i in range(3)]
                deseada = 0.0
            else:
                self.fondo_agarre = None
                deseada = cf.f_deseada if (cf.activo and cf.u is not None) else 0.0
            n_med = norma(f_med)
            medida = max(0.0, n_med - UMBRAL_CONTACTO)
            intensidad = max(medida, deseada)
            if n_med > UMBRAL_CONTACTO:
                direccion = [self.haptic_sign * x / n_med for x in f_med]
            elif deseada > 0.0:
                direccion = list(cf.u)          # ya lleva el signo
            else:
                direccion = None
            if permitido and intensidad > 0.0 and direccion is not None:
                f_tool = [GANANCIA_HAPTICA * intensidad * x for x in direccion]
                # La orden de movimiento TOOL utiliza B = diag(signos)*axis_map.
                # Una fuerza (vector dual) se devuelve con B^T. El offset de
                # RViz NO aparece en esta expresión.
                for j in range(3):
                    objetivo[j] = sum(self.axis_map[3*i+j] *
                                      self.signos[i] * f_tool[i]
                                      for i in range(3))
            # Sensación de mover el brazo, siempre (en todas las direcciones):
            # amortiguamiento opuesto a la velocidad mandada al robot, mayor con
            # un objeto agarrado. Es local (no pasa por el robot): con control en
            # velocidad equivale a un muelle blando que centra el stylus.
            if permitido:
                c = AMORT_LIBRE + (AMORT_CARGA if self.pinza_enviada > 0.3 else 0.0)
                f_amort = [-c * v for v in self.velocidad_enviada]
                for j in range(3):
                    objetivo[j] += sum(self.axis_map[3*i+j] * self.signos[i] * f_amort[i]
                                       for i in range(3))
            mag = norma(objetivo)
            if mag > self.fmax_haptica:
                objetivo = [x*self.fmax_haptica/mag for x in objetivo]

        # Limitación de la pendiente para evitar golpes bruscos. Al perder la
        # autorización se envía CERO directamente por seguridad.
        if not permitido:
            salida = [0.0, 0.0, 0.0]
        else:
            paso_max = RAMPA_HAPTICA * dt
            salida = [self.fuerza_publicada[i] +
                      limitar(objetivo[i] - self.fuerza_publicada[i],
                              -paso_max, paso_max)
                      for i in range(3)]
        self.publicar_haptica(salida)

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
        # El nodo del Omni también puede publicar en /joint_states: solo se
        # aceptan los mensajes que traen las 7 articulaciones del Kinova.
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in ARM_JOINTS):
            self.articulaciones = [(n, pos[n]) for n in ARM_JOINTS]
        if 'finger_joint' in pos:
            self.dedo = pos['finger_joint']

    def centrar(self):
        if self.omni is not None:
            self.referencia = self.omni[:]
        self.cola.clear()
        self.enviar_velocidad([0.0, 0.0, 0.0])

    def cambiar_signo(self, eje):
        # El signo invierte también la transformación de realimentación.
        # Desarmar la háptica para evitar invertir la fuerza durante contacto.
        self.haptica_armada = False
        self.publicar_haptica([0.0, 0.0, 0.0])
        self.signos[eje] *= -1
        self.centrar()

    def velocidad_orientacion(self):
        """Velocidad angular (base_link) para llevar la pinza hacia abajo.

        Objetivo R_d = diag(1,-1,-1): eje z de end_effector_link = -Z base.
        Error de orientación e = 1/2 sum(r_i x r_di), w = KP*e saturada.
        """
        if ((not self.orientar and not self.homing) or self.ee_quat is None or
                time.monotonic() - self.t_ee > 0.5):
            return [0.0, 0.0, 0.0]
        col = [rotar_por_cuaternion(e, self.ee_quat)
               for e in ([1, 0, 0], [0, 1, 0], [0, 0, 1])]
        des = ([1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0])
        e = [0.0, 0.0, 0.0]
        for a, b in zip(col, des):
            c = [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
            e = [e[i] + 0.5*c[i] for i in range(3)]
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
        if n < 0.002:
            w = [0.0, 0.0, 0.0]
        return w

    def buscar_tf(self, frame):
        try:
            t = self.tf_buffer.lookup_transform(self.tool_frame, frame, Time())
        except Exception:
            return None, None
        p, r = t.transform.translation, t.transform.rotation
        return [p.x, p.y, p.z], (r.x, r.y, r.z, r.w)

    def enviar_velocidad(self, xyz, w=(0.0, 0.0, 0.0)):
        self.aviso_tope = ''
        if self.guardia and self.tf_buffer is not None and (any(xyz) or any(w)):
            q = [v for _, v in self.articulaciones] if self.articulaciones else None
            try:
                xyz, w, self.aviso_tope = guardia_topes.limitar(xyz, w, q, self.buscar_tf)
            except Exception as exc:          # noqa: BLE001  (nunca impedir la parada)
                self.aviso_tope = f'Reflejo de tope sin calcular: {str(exc)[:40]}'
        twist = Twist()
        twist.linear.x = float(xyz[0])
        twist.linear.y = float(xyz[1])
        twist.linear.z = float(xyz[2])
        twist.angular.x = float(w[0])
        twist.angular.y = float(w[1])
        twist.angular.z = float(w[2])
        self.pub_vel.publish(twist)
        self.velocidad_enviada = list(xyz)
        self.w_enviada = list(w)

    def enviar_pinza(self):
        orden = self.pinza
        if self.agarre is not None:
            orden = self.agarre.filtrar(orden, self.dedo, time.monotonic())
        self.pinza_enviada = orden
        msg = Float64()
        msg.data = float(orden)
        self.pub_pinza.publish(msg)

    def iniciar_home(self):
        self.homing = True
        self.home_fase = 0
        self.t_home = time.monotonic()
        self.haptica_armada = False
        self.publicar_haptica([0.0, 0.0, 0.0])
        self.ultimo_estado = 'Yendo a la posición inicial (botón 0/ESPACIO cancela)'

    def paso_home(self, ahora):
        """Movimiento automático a la posición inicial con la pinza abajo."""
        if ahora - self.t_home > TIMEOUT_HOME:
            self.homing = False
            self.ultimo_estado = 'Posición inicial NO alcanzada (tiempo agotado)'
            self.enviar_velocidad([0.0, 0.0, 0.0])
            return
        if self.ee_pos is None or self.ee_quat is None or ahora - self.t_ee > 0.5:
            self.ultimo_estado = 'Esperando TF del robot para ir a la posición inicial'
            self.enviar_velocidad([0.0, 0.0, 0.0])
            return
        objetivo = HOME_INTERMEDIO if self.home_fase == 0 else self.home
        err = [objetivo[i] - self.ee_pos[i] for i in range(3)]
        d = norma(err)
        vel = [KP_HOME * e for e in err]
        if norma(vel) > V_HOME:
            vel = [v * V_HOME / norma(vel) for v in vel]
        w = self.velocidad_orientacion()
        zz = rotar_por_cuaternion([0.0, 0.0, 1.0], self.ee_quat)[2]
        if self.home_fase == 0 and d < 0.05:
            self.home_fase = 1
        elif self.home_fase == 1 and d < 0.01 and zz < -0.995:
            self.homing = False
            self.orientar = True        # mantener la pinza hacia abajo
            self.enviar_velocidad([0.0, 0.0, 0.0])
            self.centrar()
            self.ultimo_estado = 'Posición inicial alcanzada. Pulsa B (tara) y teleopera'
            return
        self.ultimo_estado = (f'Yendo a posición inicial ({"1/2" if self.home_fase == 0 else "2/2"}):'
                              f' faltan {d*100:.0f} cm (botón 0 cancela)')
        self.enviar_velocidad(vel, w)

    def actualizar_pinza(self, abrir, cerrar):
        if abrir and not cerrar:
            self.objetivo_pinza = None
            self.pinza = limitar(self.pinza - PASO_PINZA, 0.0, 1.0)
        elif cerrar and not abrir:
            self.objetivo_pinza = None
            self.pinza = limitar(self.pinza + PASO_PINZA, 0.0, 1.0)
        elif self.objetivo_pinza is not None:
            dg = VELOCIDAD_PINZA / TASA
            self.pinza = limitar(self.objetivo_pinza, self.pinza - dg, self.pinza + dg)
        self.enviar_pinza()

    def paso(self, habilitado, abrir, cerrar):
        ahora = time.monotonic()
        reciente = self.omni is not None and ahora - self.t_omni < MAX_ANTIGUEDAD_OMNI

        if self.homing:
            if habilitado and not self.antes_habilitado:
                self.homing = False
                self.ultimo_estado = 'Posición inicial CANCELADA por el operador'
            else:
                self.antes_habilitado = habilitado
                self.mando_habilitado = False
                self.paso_home(ahora)
                self.actualizar_pinza(abrir, cerrar)
                return

        # Al pulsar ESPACIO por primera vez, la referencia se fija en la
        # posición actual del lápiz; así se evitan saltos de velocidad.
        if habilitado and not self.antes_habilitado:
            self.centrar()
        if not habilitado and self.antes_habilitado:
            self.cola.clear()
        self.antes_habilitado = habilitado
        self.habilitado = habilitado
        self.mando_habilitado = bool(habilitado and reciente)

        vel = [0.0, 0.0, 0.0]
        if not reciente:
            self.cola.clear()
            self.ultimo_estado = 'SIN DATOS del Phantom: movimiento detenido'
        elif not habilitado:
            self.cola.clear()
            self.ultimo_estado = 'PARADO: mantén ESPACIO para mover'
        else:
            self.ultimo_estado = 'MOVIMIENTO HABILITADO'
            desplazamiento = [self.omni[i] - self.referencia[i] for i in range(3)]
            for i in range(3):
                d = desplazamiento[i]
                d_efectivo = math.copysign(max(0.0, abs(d) - self.deadzone), d)
                vel[i] = self.gain * d_efectivo * self.signos[i]
            # Saturación del módulo conservando la dirección.
            n = norma(vel)
            if n > self.v_max:
                vel = [v * self.v_max / n for v in vel]

            # Bloqueo por contacto: si la pinza toca algo, se elimina la
            # componente de la velocidad que empuja CONTRA el objeto (la que se
            # opone a la fuerza del entorno). Se puede deslizar o retirarse.
            self.contacto_bloqueado = False
            residuo = self.residuo_fuerza()
            if self.contact_block and residuo is not None:
                # Control híbrido fuerza/velocidad (control_fuerza.py):
                # tangencial en velocidad, normal en fuerza.
                # Con la pinza cerrada (objeto agarrado), el peso del objeto no es
                # un contacto: sin esto, al levantar se limitaba la subida a 4 mm/s.
                if self.pinza_enviada > 0.3:
                    self.ctrl_fuerza.reiniciar()
                else:
                    vel, self.contacto_bloqueado = self.ctrl_fuerza.aplicar(
                        vel, self.fuerza_filtrada, ahora, self.haptic_sign)

            # Compensación muy sencilla: reducir la velocidad cuando hay retardo.
            factor = max(0.35, 1.0 - self.retardo_ms / 500.0)
            vel = [v * factor for v in vel]

        if reciente and habilitado and self.retardo_ms > 0:
            self.cola.append((ahora + self.retardo_ms / 1000.0, vel))
            vel_con_retardo = [0.0, 0.0, 0.0]
            while self.cola and self.cola[0][0] <= ahora:
                _, vel_con_retardo = self.cola.popleft()
            vel = vel_con_retardo

        # La parada de emergencia y la pérdida de datos NUNCA se retrasan.
        w = [0.0, 0.0, 0.0]
        if not habilitado or not reciente:
            vel = [0.0, 0.0, 0.0]
            self.contacto_bloqueado = False
        else:
            w = self.velocidad_orientacion()

        self.enviar_velocidad(vel, w)
        self.actualizar_pinza(abrir, cerrar)

    def detener(self):
        self.cola.clear()
        self.habilitado = False
        self.antes_habilitado = False
        self.mando_habilitado = False
        self.haptica_armada = False
        for _ in range(5):
            try:
                self.enviar_velocidad([0.0, 0.0, 0.0])
                self.enviar_pinza()
                self.publicar_haptica([0.0, 0.0, 0.0])
            except Exception as exc:  # contexto ya cerrado
                print(f'AVISO: no se pudo enviar la parada: {exc}')
                return
            time.sleep(0.02)


def dibujar(pantalla, nodo, fuentes):
    titulo, normal, pequeno = fuentes
    pantalla.fill(FONDO)
    poner_texto(pantalla, titulo, 'KINOVA GEN3 | TELEOPERACION PHANTOM OMNI', 30, 22, AZUL)
    poner_texto(pantalla, pequeno,
                'ESPACIO/boton0 mover | boton1 pinza | I pos. inicial | O orientar | R | F/G | B | H | ESC',
                30, 68, SUAVE)

    pygame.draw.rect(pantalla, PANEL, (28, 108, 970, 135), border_radius=12)
    estado_color = VERDE if nodo.habilitado and nodo.omni is not None else ROJO
    poner_texto(pantalla, normal, 'ESTADO DEL CONTROL', 46, 121, AZUL)
    poner_texto(pantalla, normal, nodo.ultimo_estado, 46, 154, estado_color)
    poner_texto(pantalla, pequeno, 'Publicando: /tool_twist_vel (Twist) | /gripper_cmd (Float64) | 20 Hz',
                46, 198, SUAVE)
    poner_texto(pantalla, normal, f'Retardo: {nodo.retardo_ms} ms', 750, 152)

    pygame.draw.rect(pantalla, PANEL, (28, 255, 970, 222), border_radius=12)
    poner_texto(pantalla, normal,
                f'OMNI (VISUAL) -> COMANDO KINOVA ({nodo.tool_frame}) | EXTREMO KINOVA',
                46, 269, AZUL)
    pos = nodo.omni if nodo.omni is not None else [0.0] * 3
    ref = nodo.referencia if nodo.referencia is not None else [0.0] * 3
    ee_ok = nodo.ee_pos is not None and time.monotonic() - nodo.t_ee < 1.0
    for i, letra in enumerate(('X', 'Y', 'Z')):
        y = 313 + 46 * i
        poner_texto(pantalla, normal, f'{letra} omni: {pos[i]:+0.3f}', 46, y)
        poner_texto(pantalla, pequeno, f'ref {ref[i]:+0.3f}', 245, y + 2, SUAVE)
        poner_texto(pantalla, normal, f'v{letra.lower()}: {nodo.velocidad_enviada[i]:+0.3f}', 370, y)
        poner_texto(pantalla, pequeno, f'signo {nodo.signos[i]:+d}', 530, y + 2, SUAVE)
        ee_txt = f'{nodo.ee_pos[i]:+0.3f} m' if ee_ok else 'sin TF'
        poner_texto(pantalla, normal, f'{letra} extremo: {ee_txt}', 690, y,
                    VERDE if ee_ok else ROJO)
    poner_texto(pantalla, pequeno,
                f'O orientar abajo: {"ON" if nodo.orientar else "OFF"} | '
                f'w: {norma(nodo.w_enviada):.2f} rad/s', 600, 450,
                VERDE if nodo.orientar else SUAVE)
    if nodo.contacto_bloqueado:
        poner_texto(pantalla, pequeno,
                    'CONTACTO: bloqueado el avance contra el objeto', 46, 450, ROJO)
    if nodo.aviso_tope:
        poner_texto(pantalla, pequeno, nodo.aviso_tope[:90], 46, 470, AMARILLO)

    pygame.draw.rect(pantalla, PANEL, (28, 490, 970, 172), border_radius=12)
    poner_texto(pantalla, normal, 'KINOVA SIMULADO | SENSORES', 46, 503, AZUL)
    articul = ', '.join(f'{valor:+.2f}' for _, valor in nodo.articulaciones[:7]) or 'Sin datos'
    fuerza = ('  '.join(f'{f:+.2f}' for f in nodo.fuerza_muneca)
              if nodo.fuerza_muneca and time.monotonic() - nodo.t_fuerza < 1 else 'Sin datos')
    poner_texto(pantalla, pequeno, f'Articulaciones (rad): {articul}', 48, 539)
    residuo = nodo.residuo_fuerza()
    res_txt = ('  '.join(f'{f:+.1f}' for f in residuo) if residuo is not None
               else 'pulsa B para tarar')
    poner_texto(pantalla, pequeno,
                f'Fuerza muneca {nodo.ft_frame} (N): {fuerza} | Entorno en '
                f'{nodo.tool_frame} (N): {res_txt}', 48, 573)
    poner_texto(pantalla, pequeno, (f'Pinza: {nodo.pinza:.2f} (0 abierta, 1 cerrada)' +
                (f' | OBJETO SUJETO (dedo {nodo.dedo:.2f} rad)'
                 if nodo.agarre is not None and nodo.agarre.sujeto else '') +
                ' | F abrir | G cerrar'),
                48, 606)
    if nodo.pub_haptic is None:
        estado_h = 'BLOQUEADA (iniciar con -p enable_haptics:=true)'
    elif nodo.bias_fuerza is None:
        estado_h = 'SIN TARAR (pulsa B sin contacto)'
    elif nodo.haptica_armada:
        estado_h = 'ARMADA: feedback solo mientras mantienes ESPACIO, sin retardo'
    else:
        estado_h = 'DESACTIVADA (pulsa H para activar)'
    poner_texto(pantalla, pequeno,
                f'HAPTICA: {estado_h} | Residuo: {nodo.contacto_n:.1f} N | Omni: {norma(nodo.fuerza_publicada):.3f} N',
                48, 640, VERDE if nodo.haptica_armada else SUAVE)
    pygame.draw.rect(pantalla, PANEL, (28, 677, 970, 113), border_radius=12)
    poner_texto(pantalla, normal, 'TRANSFORMACION VISUAL DEL POZO DE GRAVEDAD', 46, 690, AZUL)
    poner_texto(pantalla, pequeno,
                'Mapeo: X visual = -X Omni; Y visual = Z Omni; Z visual = Y Omni', 46, 720)
    poner_texto(pantalla, pequeno,
                f'Offset visual (m): {nodo.marker_offset} | J/L X, Y/K Y, U/M Z | P guardar',
                46, 749, SUAVE)
    if nodo.error_tf:
        # Aviso de transformaciones; si no hay TF no se genera fuerza háptica.
        poner_texto(pantalla, pequeno, nodo.error_tf[:100], 46, 774, ROJO)
    pygame.display.flip()


def ejecutar():
    # Sin el manejador de señales de rclpy: Ctrl+C lanza KeyboardInterrupt y el
    # contexto sigue válido para enviar velocidad y fuerza cero al salir.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = TeleopOmniKinova()
    pygame.init()
    pantalla = pygame.display.set_mode((1024, 810))
    pygame.display.set_caption('Práctica 4 - Teleoperación Kinova con Phantom Omni')
    fuentes = (
        pygame.font.SysFont('dejavusans', 25, bold=True),
        pygame.font.SysFont('dejavusans', 19),
        pygame.font.SysFont('dejavusans', 16),
    )
    reloj = pygame.time.Clock()
    intervalo = 1.0 / TASA
    siguiente_publicacion = time.monotonic()
    activo = True
    try:
        while activo and rclpy.ok():
            # Varias callbacks por ciclo: Omni, fuerza, joint_states, TF y
            # temporizador háptico pueden actualizarse simultáneamente.
            for _ in range(12):
                rclpy.spin_once(nodo, timeout_sec=0.0)
            for evento in pygame.event.get():
                if evento.type == pygame.QUIT:
                    activo = False
                elif evento.type == pygame.KEYDOWN:
                    if evento.key == pygame.K_ESCAPE:
                        activo = False
                    elif evento.key == pygame.K_r:
                        nodo.centrar()
                    elif evento.key == pygame.K_b:
                        nodo.calibrar_cero_haptico()
                    elif evento.key == pygame.K_h:
                        nodo.alternar_haptica()
                    elif evento.key == pygame.K_i:
                        nodo.iniciar_home()
                    elif evento.key == pygame.K_o:
                        nodo.orientar = not nodo.orientar
                        nodo.ultimo_estado = ('Orientar pinza hacia ABAJO: ON (se aplica con '
                                              'boton0/ESPACIO)' if nodo.orientar
                                              else 'Orientar pinza: OFF')
                    elif evento.key == pygame.K_p:
                        nodo.guardar_configuracion()
                    elif evento.key in (pygame.K_j, pygame.K_l, pygame.K_y,
                                        pygame.K_k, pygame.K_u, pygame.K_m):
                        ajustes = {
                            pygame.K_j: (0, -1), pygame.K_l: (0, 1),
                            pygame.K_y: (1, 1), pygame.K_k: (1, -1),
                            pygame.K_u: (2, 1), pygame.K_m: (2, -1),
                        }
                        nodo.cambiar_offset(*ajustes[evento.key])
                    elif evento.key in (pygame.K_1, pygame.K_2, pygame.K_3):
                        eje = {pygame.K_1: 0, pygame.K_2: 1, pygame.K_3: 2}[evento.key]
                        nodo.cambiar_signo(eje)
                    elif evento.key in (pygame.K_EQUALS, pygame.K_PLUS, pygame.K_KP_PLUS):
                        nodo.retardo_ms = min(RETARDO_MAX_MS, nodo.retardo_ms + RETARDO_PASO_MS)
                        nodo.cola.clear()
                    elif evento.key in (pygame.K_MINUS, pygame.K_KP_MINUS):
                        nodo.retardo_ms = max(0, nodo.retardo_ms - RETARDO_PASO_MS)
                        nodo.cola.clear()

            teclas = pygame.key.get_pressed()
            foco = pygame.key.get_focused()
            # Hombre muerto: ESPACIO (con foco) o botón 0 del stylus.
            mover = activo and ((foco and bool(teclas[pygame.K_SPACE])) or
                                nodo.deadman_omni)
            abrir = activo and foco and bool(teclas[pygame.K_f])
            cerrar = activo and foco and bool(teclas[pygame.K_g])
            ahora = time.monotonic()
            if ahora >= siguiente_publicacion:
                nodo.paso(mover, abrir, cerrar)
                siguiente_publicacion = ahora + intervalo
            dibujar(pantalla, nodo, fuentes)
            reloj.tick(60)  # Procesa también el temporizador háptico de 50 Hz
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

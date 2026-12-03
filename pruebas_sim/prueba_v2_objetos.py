"""T8: los objetos de la v2 se leen de Gazebo (geometría + pose en vivo).

Comprueba: 1) que llegan los 4 objetos de objetos.json desde Gazebo; 2) que al
mover y girar el cubo móvil en Gazebo (set_pose) el operador lo ve en su nuevo
sitio; 3) que con retardo lo ve tarde (llega por el canal de vuelta); 4) que la
distancia a una caja girada es correcta. Guarda una captura.
"""
import importlib.util, math, os, subprocess, sys, time
import pygame, rclpy
from geometry_msgs.msg import PoseStamped

spec = importlib.util.spec_from_file_location('t', sys.argv[1]); t = importlib.util.module_from_spec(spec); spec.loader.exec_module(t)
rclpy.init(args=['--ros-args', '-p', 'home_on_start:=false'])
n = t.TeleopP4V2()
pygame.init(); pant = pygame.display.set_mode((1280, 800))
fu = (pygame.font.SysFont('dejavusans', 20, bold=True), pygame.font.SysFont('dejavusans', 17), pygame.font.SysFont('dejavusans', 14))
vistas = [t.Vista((585, 92, 680, 340), (0, 1), (-0.25, 0.95), (-0.6, 0.6), 'VISTA SUPERIOR (X arriba, Y a la izquierda)'),
          t.Vista((585, 440, 680, 352), (0, 2), (-0.35, 1.0), (-0.02, 0.95), 'VISTA LATERAL (X derecha, Z arriba)')]
CAPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'capturas')
fallos = []


def comprobar(cond, msg):
    print(('OK   ' if cond else 'FALLO ') + msg)
    if not cond:
        fallos.append(msg)


def run(sec):
    end = time.time() + sec; nxt = 0
    while time.time() < end:
        m = PoseStamped(); m.header.frame_id = 'omni'; n.recibir_omni(m)
        rclpy.spin_once(n, timeout_sec=0.005)
        if time.time() >= nxt:
            nxt = time.time() + 0.05; n.paso(False, False, False)


def obj(nombre):
    return next((o for o in n.objetos if o['nombre'] == nombre), None)


def set_pose(x, y, z, yaw):
    req = (f'name: "cubo_movil_teleop", position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{z: {math.sin(yaw/2)}, w: {math.cos(yaw/2)}}}')
    subprocess.run(['gz', 'service', '-s', '/world/default/set_pose', '--reqtype', 'gz.msgs.Pose',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req],
                   check=True, stdout=subprocess.DEVNULL)


run(4)
print('fuente:', n.fuente_objetos)
for o in n.objetos:
    print('  ', o['nombre'], o['tipo'], [round(c, 3) for c in o['centro']], o.get('tam') or o.get('radio'))
comprobar(n.fuente_objetos.startswith('Gazebo'), 'los objetos llegan de Gazebo por la telemetría')
comprobar({'cubo', 'esfera', 'cubo_movil', 'esfera_pequena'} <= {o['nombre'] for o in n.objetos},
          'están los 4 objetos de objetos.json')
c = obj('cubo')
comprobar(c and abs(c['tam'][0] - 0.12) < 1e-6 and abs(c['centro'][0] - 0.52) < 1e-3,
          'geometría y posición del cubo correctas')

# Mover y girar 45º el cubo móvil (sin retardo)
set_pose(0.30, -0.35, 0.025, math.pi / 4)
run(1.5)
cm = obj('cubo_movil')
print('cubo_movil tras set_pose:', [round(v, 3) for v in cm['centro']], 'quat', [round(v, 3) for v in cm['quat']])
comprobar(abs(cm['centro'][0] - 0.30) < 0.01 and abs(cm['centro'][1] + 0.35) < 0.01,
          'el operador ve el cubo móvil en su nueva posición')
yaw = 2 * math.atan2(cm['quat'][2], cm['quat'][3])
comprobar(abs(yaw - math.pi / 4) < 0.05, f'y con su giro (yaw {math.degrees(yaw):.1f}º)')
# Distancia a la caja girada: un punto a 3 cm de la cara en la diagonal +x local
d_lado = 0.025 + 0.03
p = [0.30 + d_lado * math.cos(math.pi / 4), -0.35 + d_lado * math.sin(math.pi / 4), 0.025]
d, nrm = t.distancia_objeto(p, cm)
comprobar(abs(d - 0.03) < 0.003 and abs(nrm[0] - nrm[1]) < 0.02, f'distancia a la caja girada {d*100:.1f} cm (3.0), normal {[round(v,2) for v in nrm]}')
t.dibujar(pant, n, fu, vistas); pygame.image.save(pant, os.path.join(CAPT, 'v2_objetos_gazebo.png'))

# Con retardo: el cambio se ve tarde
n.fijar_retardo(300); run(1.0)
set_pose(0.40, 0.35, 0.025, 0.0)
t0 = time.time(); visto = None
while time.time() - t0 < 3:
    run(0.02)
    cm = obj('cubo_movil')
    if visto is None and abs(cm['centro'][1] - 0.35) < 0.01:
        visto = time.time() - t0
print(f'con 300 ms: el operador ve el cambio a los {visto if visto is None else round(visto, 2)} s')
comprobar(visto is not None and 0.25 <= visto <= 0.9, 'con retardo, el cambio llega tarde (≥ 300 ms)')
set_pose(0.45, 0.0, 0.025, 0.0)     # dejarlo en su sitio
n.detener()
print('RESULTADO:', 'TODO OK' if not fallos else f'{len(fallos)} FALLOS')

"""Pinza: qué hace finger_joint al cerrar sobre un objeto (orden vs real).

Lleva la pinza sobre el cubo móvil (0.45, 0, 0.025), baja hasta rodearlo,
cierra con la rampa de la v1 y registra la orden y la posición real del dedo,
y la altura del cubo al subir (¿lo levanta?). Sirve para ver si al tocar el
objeto el dedo se queda atrás respecto a la orden (se puede detectar el
contacto) o lo atraviesa sin frenarse.
"""
import importlib.util, math, sys, time
import rclpy
from sensor_msgs.msg import JointState

spec = importlib.util.spec_from_file_location('t', sys.argv[1]); t = importlib.util.module_from_spec(spec); spec.loader.exec_module(t)
sys.path.insert(0, '/alumno/practica4-teleoperacion')
import objetos_gazebo
import os
rclpy.init(args=['--ros-args', '-p', 'grip_squeeze:=' + os.environ.get('APRIETE', '0.03'),
                 '-p', 'grip_detect:=' + os.environ.get('DETECTAR', 'true')])
n = t.TeleopOmniKinova()
dedo = {'q': None}
n.create_subscription(JointState, '/joint_states',
                      lambda m: dedo.update(q=dict(zip(m.name, m.position)).get('finger_joint', dedo['q'])), 10)
lector = objetos_gazebo.LectorObjetosGazebo()
reg = []


def cubo():
    for o in lector.objetos() or []:
        if o['nombre'] == 'cubo_movil':
            return o['centro']
    return None


def spin(sec, v=None, log=False):
    end = time.time() + sec; nxt = 0
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.005)
        if time.time() >= nxt:
            nxt = time.time() + 0.05
            n.actualizar_extremo()
            if v is None:
                n.paso(False, False, False)
            else:
                n.enviar_velocidad(v, n.velocidad_orientacion())
                n.actualizar_pinza(False, False)
            if log:
                reg.append((round(time.time() - t0, 2), round(n.pinza_enviada, 3), dedo['q'], cubo(),
                            n.agarre is not None and n.agarre.sujeto))


def yema():
    ps = [n.buscar_tf(f)[0] for f in ('left_inner_finger_pad', 'right_inner_finger_pad')]
    return [sum(p[i] for p in ps) / 2 for i in range(3)]


spin(2)
while n.homing:
    spin(1)
print('posición inicial; yema', [round(c, 3) for c in yema()], 'cubo', cubo())
objetivo = [0.45, 0.0, 0.03]
for _ in range(80):
    e = [objetivo[i] - yema()[i] for i in range(3)]
    if t.norma(e) < 0.006:
        break
    spin(0.2, v=[0.06 * c / max(t.norma(e), 0.06) for c in e])
spin(1.0, v=[0.0, 0.0, 0.0])
print('yema bajada a', [round(c, 3) for c in yema()], 'cubo', [round(c, 3) for c in cubo()])
t0 = time.time()
n.objetivo_pinza = 1.0
spin(3.0, v=[0.0, 0.0, 0.0], log=True)
spin(3.0, v=[0.0, 0.0, 0.04], log=True)       # subir 12 cm
spin(1.0, v=[0.0, 0.0, 0.0], log=True)
print('t     enviada  dedo   cubo_z  sujeto')
for r in reg[::3]:
    print(f'{r[0]:5.2f}  {r[1]:.3f}  {r[2]:.3f}  {r[3][2] if r[3] else float("nan"):.3f}  {r[4]}')
cf = cubo()
print('cubo final', [round(c, 3) for c in cf], '| levantado', round(cf[2] - 0.025, 3), 'm de 0.12 que sube la pinza',
      '| dedo final', round(dedo['q'], 3))
n.detener()

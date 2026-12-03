"""Botones del Omni: deadman en /arm/front[0] y pinza en /arm/back[0] (cada botón
en su topic, como publica sensable_phantom). Sin Gazebo: llama a los callbacks."""
import importlib.util, sys, rclpy
from sensor_msgs.msg import Joy
spec = importlib.util.spec_from_file_location('t', sys.argv[1]); t = importlib.util.module_from_spec(spec); spec.loader.exec_module(t)
rclpy.init(args=['--ros-args', '-p', 'home_on_start:=false'])
clase = getattr(t, 'TeleopP4V2', None) or t.TeleopOmniKinova
n = clase(); fallos = 0
def joy(*b): m = Joy(); m.buttons = list(b); return m
def ok(c, msg):
    global fallos; fallos += not c; print(('OK   ' if c else 'FALLO ') + msg)
ok(not n.pinza_mismo_topic, 'pinza en topic aparte (' + n.topic_pinza + ')')
n.recibir_botones(joy(1)); ok(n.deadman_omni, 'delantero pulsado -> hombre muerto')
n.recibir_botones(joy(0)); ok(not n.deadman_omni, 'delantero suelto -> parado')
n.recibir_boton_pinza(joy(1)); ok(n.objetivo_pinza == 1.0, 'trasero pulsado -> cerrar pinza')
n.recibir_boton_pinza(joy(1)); ok(n.objetivo_pinza == 1.0, 'mantenerlo no vuelve a alternar')
n.recibir_boton_pinza(joy(0)); n.recibir_boton_pinza(joy(1)); ok(n.objetivo_pinza == 0.0, 'segunda pulsación -> abrir')
n.recibir_boton_pinza(joy(0)); ok(not n.deadman_omni, 'la pinza no activa el hombre muerto')
print('RESULTADO:', 'TODO OK' if not fallos else f'{fallos} FALLOS')

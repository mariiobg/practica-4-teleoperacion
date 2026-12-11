"""Prueba de la interfaz con cámaras (v2, ui:=camaras), sin Omni.

Comprueba que llegan las imágenes de las 4 cámaras por la telemetría, que la
cámara de la pinza sigue al extremo y que la distancia al objeto más cercano se
calcula. Guarda capturas de la interfaz en capturas/ (sin y con retardo, con
cada cámara en grande y con una sección desplegada).

Necesita Gazebo lanzado con lanzar_sim_camaras.sh y GPU NVIDIA: usar
pruebas_sim/ejecutar_camaras.sh.
"""
import importlib.util
import os
import sys
import time

import pygame
import rclpy
from geometry_msgs.msg import PoseStamped

spec = importlib.util.spec_from_file_location('t', sys.argv[1])
t = importlib.util.module_from_spec(spec)
spec.loader.exec_module(t)
rclpy.init(args=['--ros-args', '-p', 'ui:=camaras'])
n = t.TeleopP4V2()
pygame.init()
pant = pygame.display.set_mode((1280, 800))
fu = (pygame.font.SysFont('dejavusans', 20, bold=True), pygame.font.SysFont('dejavusans', 17),
      pygame.font.SysFont('dejavusans', 14))
ui = n.estado_ui
CAPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'capturas')
fallos = []
omni = [0.0, 0.0, 0.0]
hab = False


def comprobar(cond, msg):
    print(('OK   ' if cond else 'FALLO ') + msg)
    if not cond:
        fallos.append(msg)


def run(sec):
    end = time.time() + sec
    nxt = 0
    while time.time() < end:
        n.canal_video.retardo_ms = n.canal_vuelta.retardo_ms        # como hace dibujar()
        ui.recibir_video(n.canal_video.recibir(time.monotonic()))
        m = PoseStamped()
        m.header.frame_id = 'omni'
        m.pose.position.x, m.pose.position.y, m.pose.position.z = omni
        n.recibir_omni(m)
        rclpy.spin_once(n, timeout_sec=0.005)
        if time.time() >= nxt:
            nxt = time.time() + 0.05
            n.paso(hab, False, False)


def captura(nombre):
    t.interfaz_camaras.dibujar(pant, n, fu, ui)
    pygame.image.save(pant, os.path.join(CAPT, nombre))
    print('captura', nombre)


print('Posición inicial (~25 s)...')
run(35)
print('cámaras en el robot:', ui.activas_robot, '| fotos recibidas:', sorted(ui.fotos))
comprobar(set(ui.fotos) == {'principal', 'eje_x', 'eje_y', 'pinza'}, 'llegan las 4 cámaras')
comprobar(ui.pose_pinza is not None, 'la cámara de la pinza tiene pose')
if ui.pose_pinza and n.tele['ee']:
    d = sum((ui.pose_pinza[0][i] - n.tele['ee'][i]) ** 2 for i in range(3)) ** 0.5
    comprobar(d < 0.06, f'la cámara de la pinza está en el extremo ({d * 100:.1f} cm)')
comprobar(n.dist_cercano is not None, 'distancia al objeto más cercano calculada')


def esperar_robot(activas, res, maximo=8.0):
    """Espera a que el robot confirme la configuración (llega con el retardo de ida)."""
    fin = time.time() + maximo
    while time.time() < fin and (set(ui.activas_robot) != set(activas)
                                 or n.camaras.creadas.get('principal') != res):
        run(0.2)
    run(1.0)                       # primeras imágenes con la nueva configuración


def medir(etiqueta):
    run(4.0)
    kb, crudo = ui.ancho_banda()
    print(f'ANCHO DE BANDA {etiqueta:30s} {kb:6.0f} KB/s  (sin comprimir {crudo:6.0f} KB/s)'
          f'  grande a {ui.fps_grande():4.1f} fps  robot: {ui.activas_robot}')
    return kb


bw_todas = medir('4 cámaras, media')
captura('v3_camaras_principal.png')
for nombre in ('pinza', 'eje_x', 'eje_y'):
    ui.grande = nombre
    run(1.0)
    captura(f'v3_camaras_{nombre}.png')
ui.grande = 'principal'

ui.activas = {'principal'}
esperar_robot({'principal'}, 'media')
bw_una = medir('solo la grande, media')
comprobar(ui.activas_robot == ['principal'], 'las apagadas se borran de Gazebo')
comprobar(bw_una < bw_todas, 'apagar cámaras reduce el ancho de banda')
captura('v3_camaras_apagadas.png')
ui.res = 'baja'
esperar_robot({'principal'}, 'baja')
medir('solo la grande, baja')
ui.res = 'alta'
esperar_robot({'principal'}, 'alta')
medir('solo la grande, alta')
ui.res = 'media'
ui.activas = set(t.camaras_gazebo.ORDEN)
esperar_robot(t.camaras_gazebo.ORDEN, 'media')
comprobar(set(ui.activas_robot) == set(t.camaras_gazebo.ORDEN), 'al encenderlas se vuelven a crear')

# Barra de fuerza: tarar sin contacto y bajar hasta tocar el cubo móvil (debajo).
n.tarar()
run(2.0)
comprobar(n.tele is not None and n.tele['tarado'], 'sensor tarado')
hab = True
run(0.3)
omni = [0.0, -0.04, 0.0]          # Z visual = y Omni: bajar
f_max = 0.0
fin = time.time() + 25
while time.time() < fin:
    run(0.2)
    fr = n.tele['f_res'] if n.tele else None
    f = sum(c * c for c in fr) ** 0.5 if fr is not None else 0.0
    if f > max(3.0, f_max):                 # captura en el pico de fuerza
        captura('v3_camaras_fuerza.png')
        print(f'fuerza {f:.1f} N, distancia {n.dist_cercano and round(n.dist_cercano[0], 3)} m')
    f_max = max(f_max, f)
    if f_max > 3.0 and f < 1.0:              # ya ha tocado y se ha separado
        break
comprobar(f_max > 1.5, 'la barra de fuerza recibe el contacto')
hab = False
omni = [0.0, 0.0, 0.0]
run(1.0)
omni = [0.0, 0.05, 0.0]           # subir para separarse
hab = True
run(0.3)
run(3.0)
hab = False
omni = [0.0, 0.0, 0.0]
run(1.0)

# Bajar hacia el cubo móvil con 300 ms y una sección abierta.
n.fijar_retardo(300)
ui.abierta = 2
hab = True
run(0.3)
omni = [0.0, -0.03, 0.0]          # Z visual = y Omni: bajar
run(3.0)
captura('v3_camaras_retardo300.png')
hab = False
omni = [0.0, 0.0, 0.0]
run(1.0)

n.detener()
print('RESULTADO:', 'TODO OK' if not fallos else f'FALLOS: {fallos}')

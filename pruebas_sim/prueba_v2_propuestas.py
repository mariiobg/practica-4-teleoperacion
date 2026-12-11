"""Prueba de las propuestas de la interfaz con cámaras (rama antonio/propuestas).

1) Objetivo en la imagen: anillos sobre los objetos en la cámara grande y
   elección del objetivo con un clic.
2) Cámara automática (tecla A): al acercarse al objetivo la grande pasa a la
   de la pinza y vuelve al alejarse.

Uso: bash pruebas_sim/ejecutar_camaras.sh pruebas_sim/prueba_v2_propuestas.py teleop_omni_kinova_p4_v2.py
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
        t.interfaz_camaras.dibujar(pant, n, fu, ui)       # como el bucle real (recoge vídeo)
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

# ---- 1) objetivo en la imagen
print('marcas:', [(m[0], [round(v) for v in m[1]], round(m[2])) for m in ui.marcas])
comprobar(len(ui.marcas) == len(n.objetos), f'un anillo por objeto ({len(ui.marcas)}/{len(n.objetos)})')
comprobar(n.dist_cercano is not None and n.dist_cercano[2] == 'cubo_movil',
          f'sin elegir, el objetivo es el más cercano ({n.dist_cercano and n.dist_cercano[2]})')
captura('v4_objetivo_cercano.png')
esfera = next((m for m in ui.marcas if m[0] == 'esfera'), None)
if esfera:
    ui.clic(esfera[1])
    run(1.0)
    comprobar(n.dist_cercano[2] == 'esfera', f'clic en la esfera: objetivo {n.dist_cercano[2]} '
              f'a {n.dist_cercano[0] * 100:.1f} cm')
    captura('v4_objetivo_esfera.png')
    ui.clic(esfera[1])
    run(1.0)
    comprobar(n.dist_cercano[2] == 'cubo_movil', 'otro clic: vuelve al más cercano')
else:
    comprobar(False, 'la esfera se ve en la cámara grande')

# ---- 2) cámara automática
if hasattr(ui, 'auto'):
    ui.auto = True
    n.tarar()
    run(2.0)
    hab = True
    run(0.3)
    omni = [0.0, -0.04, 0.0]          # bajar hacia el cubo móvil
    fin = time.time() + 25
    while time.time() < fin and ui.grande != 'pinza':
        run(0.2)
    comprobar(ui.grande == 'pinza', f'al acercarse pasa a la cámara de la pinza '
              f'(a {n.dist_cercano[0] * 100:.1f} cm)')
    run(1.0)
    hab = False
    omni = [0.0, 0.0, 0.0]
    run(0.5)
    captura('v4_auto_pinza.png')
    omni = [0.0, 0.05, 0.0]           # subir
    hab = True
    run(0.3)
    fin = time.time() + 15
    while time.time() < fin and ui.grande == 'pinza':
        run(0.2)
    comprobar(ui.grande == 'principal', f'al alejarse vuelve a la anterior '
              f'(a {n.dist_cercano[0] * 100:.1f} cm)')
    hab = False
    omni = [0.0, 0.0, 0.0]
    run(0.5)

n.detener()
print('RESULTADO:', 'TODO OK' if not fallos else f'FALLOS: {fallos}')

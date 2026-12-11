"""Prueba de las propuestas de la interfaz con cámaras (rama antonio/propuestas).

1) Objetivo en la imagen: anillos sobre los objetos en la cámara grande y
   elección del objetivo con un clic.
2) Botones clicables y guía de arranque.
3) Borde de la cámara grande con el color de la cercanía al objetivo.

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
run(5)
fin = time.time() + 60
while time.time() < fin and (n.homing or n.tele is None):
    run(0.5)
run(3)
print(f'posición inicial: {"hecha" if not n.homing else "SIN TERMINAR"}')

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

# ---- 2) guía de arranque y botones
comprobar(set(ui.botones) == {'tarar', 'haptica', 'salir'}, 'hay 3 botones (ninguno mueve el robot)')
pasos = t.interfaz_camaras.pasos_guia(ui, n)
comprobar(pasos[0][1] and not pasos[1][1], f'guía: posición inicial hecha, falta calibrar ({pasos})')
captura('v4_guia_calibrar.png')
ui.clic(ui.botones['tarar'].center)            # botón «Calibrar sensor» con el ratón
run(2.0)
comprobar(n.tele['tarado'], 'el botón Calibrar sensor tara')
hab = True
run(0.5)
comprobar(ui.ha_movido, 'la guía nota que ya se ha movido')
comprobar(all(h for _, h in t.interfaz_camaras.pasos_guia(ui, n)), 'guía completada (se esconde)')

# ---- 3) borde de la cámara grande según la distancia
omni = [0.0, -0.04, 0.0]          # bajar hacia el cubo móvil
fin = time.time() + 25
while time.time() < fin and not (n.dist_cercano and n.dist_cercano[0] < 0.04):
    run(0.2)
hab = False
omni = [0.0, 0.0, 0.0]
run(0.5)
d = n.dist_cercano[0]
comprobar(d < 0.05, f'cerca del objetivo ({d * 100:.1f} cm): borde ámbar')
captura('v4_cerca_borde.png')
omni = [0.0, 0.05, 0.0]
hab = True
run(0.3)
run(3.0)
hab = False
omni = [0.0, 0.0, 0.0]
run(0.5)
ui.clic(ui.botones['salir'].center)
run(0.2)
comprobar(ui.salir, 'el botón Parar y salir pide salir')

n.detener()
print('RESULTADO:', 'TODO OK' if not fallos else f'FALLOS: {fallos}')

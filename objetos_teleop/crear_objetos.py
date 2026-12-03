#!/usr/bin/env python3
"""Crea en Gazebo los objetos de objetos.json (cubos y esferas).

Es la única fuente de los objetos: la v2 lee después su geometría y su pose
directamente de Gazebo (objetos_gazebo.py), y usa este mismo JSON solo como
respaldo si no puede hablar con Gazebo.

Uso (dentro del contenedor, con Gazebo en marcha):
    python3 crear_objetos.py [objetos.json] [--mundo default] [--recrear]
--recrear borra antes los que ya existan (para volver a ponerlos en su sitio,
por ejemplo el cubo móvil después de empujarlo).
"""
import argparse
import json
import os
import subprocess
import sys

SUFIJO = '_teleop'          # los modelos se llaman <nombre>_teleop en Gazebo


def sdf_objeto(o):
    nombre = o['nombre'] + SUFIJO
    r, g, b = (c / 255.0 for c in o.get('color', [150, 150, 150]))
    if o['tipo'] == 'esfera':
        rad = float(o['radio'])
        geo = f'<sphere><radius>{rad}</radius></sphere>'
        dims = (2 * rad,) * 3
    else:
        sx, sy, sz = (float(v) for v in o['tam'])
        geo = f'<box><size>{sx} {sy} {sz}</size></box>'
        dims = (sx, sy, sz)
    estatico = bool(o.get('estatico', True))
    inercia = ''
    if not estatico:
        m = float(o.get('masa', 0.1))
        if o['tipo'] == 'esfera':
            i = 0.4 * m * rad * rad
            ixx = iyy = izz = i
        else:
            sx, sy, sz = dims
            ixx, iyy, izz = (m * (sy*sy + sz*sz) / 12, m * (sx*sx + sz*sz) / 12,
                             m * (sx*sx + sy*sy) / 12)
        inercia = (f'<inertial><mass>{m}</mass><inertia><ixx>{ixx:.6g}</ixx><iyy>{iyy:.6g}</iyy>'
                   f'<izz>{izz:.6g}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')
    # Rozamiento alto para poder agarrar/empujar el objeto móvil con la pinza.
    # Sin parámetros de contacto propios: con kp = 1e5 (contacto blando) el robot,
    # que va en control de velocidad, atravesaba los objetos (Omni real, 2026-12-03).
    friccion = '<surface><friction><ode><mu>1.5</mu><mu2>1.5</mu2></ode></friction></surface>'
    return (f'<?xml version="1.0"?><sdf version="1.6"><model name="{nombre}">'
            f'<static>{"true" if estatico else "false"}</static><link name="{o["nombre"]}">{inercia}'
            f'<collision name="collision"><geometry>{geo}</geometry>{friccion}</collision>'
            f'<visual name="visual"><geometry>{geo}</geometry><material>'
            f'<ambient>{r:.2f} {g:.2f} {b:.2f} 1</ambient><diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse>'
            f'</material></visual></link></model></sdf>')


def modelos_existentes(mundo):
    try:
        from gz.transport13 import Node
        from gz.msgs10.empty_pb2 import Empty
        from gz.msgs10.scene_pb2 import Scene
    except ImportError:
        return None
    ok, rep = Node().request(f'/world/{mundo}/scene/info', Empty(), Empty, Scene, 3000)
    return {m.name for m in rep.model} if ok else None


def borrar(mundo, nombre):
    subprocess.run(['gz', 'service', '-s', f'/world/{mundo}/remove', '--reqtype', 'gz.msgs.Entity',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
                    '--req', f'name: "{nombre}" type: MODEL'], check=False,
                   stdout=subprocess.DEVNULL)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('archivo', nargs='?',
                    default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'objetos.json'))
    ap.add_argument('--mundo', default='default')
    ap.add_argument('--recrear', action='store_true')
    a = ap.parse_args()
    with open(a.archivo, encoding='utf-8') as f:
        objetos = json.load(f)
    existentes = modelos_existentes(a.mundo) or set()
    fallos = 0
    for o in objetos:
        nombre = o['nombre'] + SUFIJO
        if nombre in existentes:
            if not a.recrear:
                print(f'{nombre}: ya existe (usa --recrear para volver a ponerlo en su sitio)')
                continue
            borrar(a.mundo, nombre)
        x, y, z = (str(v) for v in o['centro'])
        r = subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-world', a.mundo, '-name', nombre,
                            '-string', sdf_objeto(o), '-x', x, '-y', y, '-z', z],
                           capture_output=True, text=True)
        ok = r.returncode == 0 and 'successful' in (r.stdout + r.stderr)
        fallos += not ok
        print(f'{nombre}: {"creado" if ok else "ERROR"} en ({x}, {y}, {z})')
    sys.exit(1 if fallos else 0)


if __name__ == '__main__':
    main()

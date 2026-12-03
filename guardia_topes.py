"""Reflejo de tope de articulación para el Kinova Gen3 (v1 y v2).

Problema (comprobado con el Omni real el 2026-12-03): el controlador
gen3_cartesian_controller pasa la velocidad cartesiana a articular con una
pseudoinversa amortiguada SIN tener en cuenta los topes. La muñeca (joint_6,
±2.09 rad) ya está a ~0.28 rad del tope en la posición inicial; al teleoperar
llega al tope, Gazebo la para y desde ese momento la orientación pedida es
imposible: la pinza se tuerce y no se endereza hasta que el brazo cambia de
postura.

Solución: con el MISMO Jacobiano que el controlador (en end_effector_link,
ejes de base_link; aquí se calcula con la TF) se predice qdot = J⁺·[v; w]. Si
una articulación con tope está a menos de MARGEN rad y la orden la empuja
hacia él, se quita de la orden la componente que lo hace (como el reflejo de
contacto, pero en el espacio articular). La velocidad permitida hacia el tope
baja linealmente hasta 0 a MARGEN_PARADA rad del tope.
"""
import math

import numpy as np

# Topes de la URDF que se simula (robot_description): los demás son continuos.
TOPES = {'joint_2': 2.24, 'joint_4': 2.57, 'joint_6': 2.09}
ARTICULACIONES = [f'joint_{i}' for i in range(1, 8)]
# Eslabón hijo de cada articulación: su origen es el del eje y su z, el eje
# (todas las articulaciones del Gen3 giran sobre z en la URDF).
ESLABON_HIJO = ['shoulder_link', 'half_arm_1_link', 'half_arm_2_link', 'forearm_link',
                'spherical_wrist_1_link', 'spherical_wrist_2_link', 'bracelet_link']
EXTREMO = 'end_effector_link'
AMORTIGUAMIENTO = 0.04        # el mismo λ que gen3_cartesian_controller
MARGEN = 0.25                 # rad: por debajo empieza a limitar
MARGEN_PARADA = 0.05          # rad: aquí la velocidad hacia el tope ya es 0
K_TOPE = 1.5                  # (rad/s)/rad de margen sobrante


def eje_z(q):
    x, y, z, w = q
    return np.array([2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)])


def jacobiano(buscar_tf):
    """J (6x7) en end_effector_link, ejes base. buscar_tf(frame) -> (p, quat) o (None, None)."""
    p_ee, _ = buscar_tf(EXTREMO)
    if p_ee is None:
        return None
    p_ee = np.asarray(p_ee, dtype=float)
    J = np.zeros((6, 7))
    for i, fr in enumerate(ESLABON_HIJO):
        p, q = buscar_tf(fr)
        if p is None:
            return None
        z = eje_z(q)
        J[:3, i] = np.cross(z, p_ee - np.asarray(p, dtype=float))
        J[3:, i] = z
    return J


def limitar(v, w, q, buscar_tf):
    """Devuelve (v, w, aviso). q: lista de joint_1..7 (rad). aviso: '' o texto."""
    if not q or len(q) != 7:
        return v, w, ''
    cerca = {j: TOPES[j] - abs(q[ARTICULACIONES.index(j)]) for j in TOPES}
    if min(cerca.values()) >= MARGEN:
        return v, w, ''
    J = jacobiano(buscar_tf)
    if J is None:
        return v, w, ''
    Jpinv = J.T @ np.linalg.inv(J @ J.T + AMORTIGUAMIENTO ** 2 * np.eye(6))
    t = np.array(list(v) + list(w), dtype=float)
    avisos = []
    for _ in range(2):                    # dos pasadas: quitar una puede afectar a otra
        for j, margen in cerca.items():
            if margen >= MARGEN:
                continue
            k = ARTICULACIONES.index(j)
            hacia = math.copysign(1.0, q[k])          # sentido en que está el tope
            g = Jpinv[k, :]
            qd = float(g @ t) * hacia                 # >0: se acerca al tope
            permitido = max(0.0, K_TOPE * (margen - MARGEN_PARADA))
            if qd > permitido and float(g @ g) > 1e-12:
                t = t - ((qd - permitido) * hacia / float(g @ g)) * g
                if j not in [a.split()[0] for a in avisos]:
                    avisos.append(f'{j} (margen {max(0.0, margen):.2f} rad)')
    aviso = ('Cerca del tope: ' + ', '.join(avisos) + '; movimiento limitado') if avisos else ''
    return t[:3].tolist(), t[3:].tolist(), aviso

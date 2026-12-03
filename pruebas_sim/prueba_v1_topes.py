"""Reflejo de tope (guardia_topes.py) en la v1.

Reproduce lo que pasó con el Omni real (2026-12-03): desde la posición inicial,
adelante y arriba hasta (0.66, 0, 0.58) y más allá. Sin reflejo, joint_6 llega a
su tope (2.09 rad) y la pinza se tuerce; con el reflejo, no debe pasar del
margen de parada ni torcerse. También compara el qdot predicho por el
Jacobiano de guardia_topes con el medido.
Las órdenes se mandan con enviar_velocidad (como paso()), sin Omni falso, así que
no depende del axis_map.
"""
import importlib.util, math, sys, time
import numpy as np
import rclpy

spec = importlib.util.spec_from_file_location('t', sys.argv[1]); t = importlib.util.module_from_spec(spec); spec.loader.exec_module(t)
import guardia_topes as gt
rclpy.init()
n = t.TeleopOmniKinova()
fallos = []


def ok(c, msg):
    print(('OK   ' if c else 'FALLO ') + msg); fallos.append(msg) if not c else None


def q():
    return [v for _, v in n.articulaciones] if n.articulaciones else None


def incl():
    zz = t.rotar_por_cuaternion([0, 0, 1], n.ee_quat)[2]
    return math.degrees(math.acos(max(-1.0, min(1.0, -zz))))


def spin(sec, v=None, registro=None):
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
                if registro is not None:
                    registro.append((q(), incl(), list(n.ee_pos), n.aviso_tope))


spin(2)
while n.homing:
    spin(1)
print('posición inicial: ee', [round(c, 3) for c in n.ee_pos], 'incl', round(incl(), 1),
      'q6', round(q()[5], 2))

# --- Jacobiano: qdot predicho vs medido con una orden pequeña
n.guardia = False
J = gt.jacobiano(n.buscar_tf)
tw = np.array([0.03, 0.02, -0.02, 0.0, 0.0, 0.0])
pred = J.T @ np.linalg.inv(J @ J.T + 0.04 ** 2 * np.eye(6)) @ tw
q0 = np.array(q()); t0 = time.time()
spin(1.0, v=tw[:3].tolist())
med = (np.array(q()) - q0) / (time.time() - t0)
spin(0.5)
cos = float(pred @ med / (np.linalg.norm(pred) * np.linalg.norm(med)))
print('qdot predicho', np.round(pred, 3), '\nqdot medido  ', np.round(med, 3), '\ncoseno', round(cos, 3))
ok(cos > 0.95, f'el Jacobiano de guardia_topes coincide con el del controlador (coseno {cos:.3f})')


def recorrido(nombre):
    """Adelante y arriba hasta x≈0.72, z≈0.62, como en el laboratorio."""
    reg = []
    for objetivo in ([0.66, 0.02, 0.58], [0.74, 0.02, 0.62], [0.74, 0.02, 0.45]):
        for _ in range(60):
            e = [objetivo[i] - n.ee_pos[i] for i in range(3)]
            if t.norma(e) < 0.01:
                break
            vv = [0.08 * c / max(t.norma(e), 0.08) for c in e]
            spin(0.25, v=vv, registro=reg)
    spin(1.0, v=[0.0, 0.0, 0.0], registro=reg)
    m6 = min(gt.TOPES['joint_6'] - abs(r[0][5]) for r in reg)
    imax = max(r[1] for r in reg)
    print(f'{nombre}: margen mínimo joint_6 {m6:.3f} rad | inclinación máx {imax:.1f}º | '
          f'final ee {[round(c, 3) for c in reg[-1][2]]} | aviso: {reg[-1][3] or "-"}')
    return m6, imax


def volver():
    n.guardia = True
    n.iniciar_home()
    spin(2)
    while n.homing:
        spin(1)
    print('  vuelta a la posición inicial: incl', round(incl(), 1), 'q6', round(q()[5], 2))


n.guardia = False
m_sin, i_sin = recorrido('SIN reflejo')
volver()
n.guardia = True
m_con, i_con = recorrido('CON reflejo')
ok(m_sin < 0.03, 'sin reflejo se reproduce el problema (joint_6 en el tope)')
ok(m_con >= gt.MARGEN_PARADA - 0.02, f'con reflejo joint_6 no pasa del margen de parada ({m_con:.3f} rad)')
ok(i_con < 5.0, f'con reflejo la pinza no se tuerce ({i_con:.1f}º)')
n.detener()
print('RESULTADO:', 'TODO OK' if not fallos else f'{len(fallos)} FALLOS')

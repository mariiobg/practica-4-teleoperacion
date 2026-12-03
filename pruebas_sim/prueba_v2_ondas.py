"""T9: comparación de la háptica con retardo: SENSOR, MODELO y variables de ONDA.

Lazo CERRADO con un operador virtual: el stylus es una masa sujeta por la mano
(muelle + amortiguador hacia la posición que quiere el operador) y la fuerza
háptica que publica la v2 lo empuja de verdad. La «intención» es bajar el
stylus 3 cm (Omni −y = robot −Z) sobre la esfera durante 10 s.

Para cada caso guarda la serie temporal en pruebas_sim/resultados/ondas_<caso>.csv,
imprime las métricas y dibuja pruebas_sim/capturas/comparativa_ondas.png.
SENSOR con retardo solo se puede porque se activa experimental_sensor_delay.
"""
import csv, importlib.util, math, os, statistics, sys, time
import rclpy
from geometry_msgs.msg import PoseStamped

spec = importlib.util.spec_from_file_location('t', sys.argv[1]); t = importlib.util.module_from_spec(spec); spec.loader.exec_module(t)
rclpy.init(args=['--ros-args', '-p', 'enable_haptics:=true', '-p', 'haptic_max_force:=0.4',
                 '-p', 'experimental_sensor_delay:=true'])
n = t.TeleopP4V2()
AQUI = os.path.dirname(os.path.abspath(__file__))
os.makedirs(os.path.join(AQUI, 'resultados'), exist_ok=True)

# ---- operador virtual (ejes del Omni)
M_MANO, K_MANO, B_MANO = 0.08, 60.0, 1.5      # kg, N/m, N·s/m
mano = {'p': [0.0] * 3, 'v': [0.0] * 3, 'obj': [0.0] * 3, 'activa': False}
hab = False
registro = []


def yema_real():
    ps = [n.buscar_tf(f)[0] for f in t.YEMAS]
    ps = [p for p in ps if p is not None]
    return [sum(p[i] for p in ps) / len(ps) for i in range(3)] if ps else None


def run(sec, log=None):
    end = time.time() + sec; nxt = 0; tp = time.time()
    while time.time() < end:
        ahora = time.time(); dt = min(0.02, ahora - tp); tp = ahora
        if mano['activa']:
            f = n.fuerza_publicada
            for i in range(3):
                a = (K_MANO * (mano['obj'][i] - mano['p'][i]) - B_MANO * mano['v'][i] + f[i]) / M_MANO
                mano['v'][i] += a * dt
                mano['p'][i] += mano['v'][i] * dt
        m = PoseStamped(); m.header.frame_id = 'omni'
        m.pose.position.x, m.pose.position.y, m.pose.position.z = mano['p']
        n.recibir_omni(m)
        rclpy.spin_once(n, timeout_sec=0.003)
        if time.time() >= nxt:
            nxt = time.time() + 0.05
            n.paso(hab, False, False)
            if log is not None:
                y = yema_real()
                log.append({'t': round(time.time() - log_t0[0], 3), 'yema_z': y[2] if y else float('nan'),
                            'fe_z': n.f_filtrada[2], 'fe_n': n.contacto_n,
                            'fomni_y': n.fuerza_publicada[1], 'stylus_y': mano['p'][1],
                            'v_cmd_z': n.v_orden[2], 'v_real_z': n.v_enviada[2]})


log_t0 = [0.0]


def mover(d, sec):
    """Mueve sin mano virtual: stylus fijo en d durante sec (como las otras pruebas)."""
    global hab
    mano['activa'] = False; mano['p'] = [0.0] * 3; hab = True; run(0.2)
    mano['p'] = list(d); run(sec)


def soltar(sec=0.8):
    global hab
    hab = False; mano['activa'] = False; mano['p'] = [0.0] * 3; mano['v'] = [0.0] * 3; run(sec)


def ir_a(objetivo):
    for _ in range(25):
        y = yema_real(); err = [objetivo[i] - y[i] for i in range(3)]
        if t.norma(err) < 0.015:
            break
        s = [max(-0.05, min(0.05, e / 2.0 + math.copysign(0.005, e))) for e in err]
        mover([-s[0], s[2], s[1]], 0.8); soltar(0.3)


run(2)
while n.homing:
    run(1)
n.orientar = True
print('posición inicial alcanzada; yema', [round(c, 3) for c in yema_real()])

CASOS = [('SENSOR', 0), ('SENSOR', 300), ('MODELO', 300), ('ONDAS', 300), ('ONDAS', 0)]
resultados = {}
for modo, ret in CASOS:
    nombre = f'{modo.lower()}_{ret}ms'
    n.fijar_retardo(0); soltar(1.0)
    ir_a([0.54, -0.16, 0.25]); soltar(1.0)
    n.tarar(); run(1.0)
    n.modo_haptica = t.MODOS_HAPTICA.index(modo)
    n.fijar_retardo(ret); soltar(1.5 + 2 * ret / 1000)
    n.alternar_haptica()
    if not n.haptica_armada:
        print(nombre, 'NO se pudo armar la háptica:', n.ultimo_estado); continue
    # empuje con la mano virtual
    log = []; log_t0[0] = time.time()
    mano['p'] = [0.0] * 3; mano['v'] = [0.0] * 3; mano['activa'] = True; hab = True
    run(0.2, log)
    mano['obj'] = [0.0, -0.03, 0.0]
    run(10.0, log)
    mano['obj'] = [0.0] * 3
    soltar(1.0)
    n.haptica_armada = False
    with open(os.path.join(AQUI, 'resultados', f'ondas_{nombre}.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(log[0])); w.writeheader(); w.writerows(log)
    fin = [r for r in log if r['t'] > 5.0]
    contacto = [r for r in log if r['fe_n'] > t.UMBRAL_CONTACTO]
    met = {
        'contacto_s': contacto[0]['t'] if contacto else None,
        'fe_max_N': max(r['fe_n'] for r in log),
        'fe_media_N': statistics.mean(r['fe_n'] for r in fin),
        'fe_desv_N': statistics.pstdev(r['fe_n'] for r in fin),
        'fomni_max_N': max(abs(r['fomni_y']) for r in log),
        'fomni_media_N': statistics.mean(r['fomni_y'] for r in fin),
        'stylus_desv_mm': 1000 * statistics.pstdev(r['stylus_y'] for r in fin),
        'yema_min_z': min(r['yema_z'] for r in log),
    }
    resultados[nombre] = (met, log)
    print(nombre, ' '.join(f'{k}={v:.3f}' if isinstance(v, float) else f'{k}={v}' for k, v in met.items()))
    ir_a([0.54, -0.16, 0.25])
n.detener()

# ---- gráfica
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
for nombre, (met, log) in resultados.items():
    ts = [r['t'] for r in log]
    ax[0].plot(ts, [r['fe_n'] for r in log], label=nombre)
    ax[1].plot(ts, [r['fomni_y'] for r in log], label=nombre)
    ax[2].plot(ts, [1000 * r['stylus_y'] for r in log], label=nombre)
ax[0].set_ylabel('|F entorno| (N)'); ax[1].set_ylabel('F al Omni, eje y (N)'); ax[2].set_ylabel('stylus y (mm)')
ax[2].set_xlabel('t (s)'); ax[0].legend(ncol=3, fontsize=8)
ax[0].set_title('Contacto con la esfera desde arriba: operador virtual empujando 3 cm')
for a in ax:
    a.grid(alpha=0.3)
fig.tight_layout(); fig.savefig(os.path.join(AQUI, 'capturas', 'comparativa_ondas.png'), dpi=110)
print('gráfica guardada en pruebas_sim/capturas/comparativa_ondas.png')

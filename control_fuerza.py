"""Control híbrido fuerza/velocidad del contacto (v1 y v2). Lado del robot.

Sustituye al reflejo por umbral (bloquear + ceder por encima de 5 N), que
conmutaba y dejaba una fuerza oscilando entre 2 y 40 N (prueba_v2_ondas).

En contacto (fuerza del entorno F_e filtrada por encima de UMBRAL), con u la
normal saliente del objeto (u = signo·F_e/|F_e|):

  - Tangencial (a lo largo de la superficie): control en velocidad, igual que
    sin contacto; el operador desliza libremente.
  - Normal: CONTROL DE FUERZA. La fuerza deseada la fija el operador con cuánto
    empuja el stylus hacia el objeto: F_d = C_EMPUJE · (−v_n), con v_n la
    componente normal de la velocidad ordenada (negativa = hacia el objeto),
    saturada a F_MAX. La velocidad normal que se manda es
            v_n,out = K_F · (|F_e| − F_d)        (>0 = alejarse del objeto)
    saturada a ±V_NORMAL_MAX. Si |F_e| < F_d el robot sigue avanzando (más
    despacio cuanto más cerca de F_d); si |F_e| > F_d retrocede. Con F_d = 0
    (el operador no empuja o se aleja) el robot se despega solo.
  - Al perder el contacto se mantiene el modo T_MANTENER s con la última normal,
    para acercarse despacio (v ≤ K_F·F_d) y no volver a golpear a toda velocidad.

Estabilidad: el lazo (robot → fuerza → robot) tiene ganancia K_F·k_entorno·T con
T = 1/50 s; K_F tiene que ser lo bastante pequeña (ver pruebas_sim/prueba_v2_fuerza.py).
"""
import math

UMBRAL = 1.0            # N: por encima, hay contacto
K_F = 0.002             # (m/s)/N
C_EMPUJE = 100.0        # N por (m/s) de velocidad empujando: 0.05 m/s -> 5 N
F_MAX = 15.0            # N: fuerza deseada máxima
V_NORMAL_MAX = 0.03     # m/s: saturación de la velocidad normal
V_APROX_MAX = 0.004     # m/s: máx. velocidad de acercamiento con contacto (el suelo/objeto es muy rígido)
T_MANTENER = 2.0        # s: sin contacto, se acerca a K_F·F_d (lento) hasta que caduca


def norma(v):
    return math.sqrt(sum(x * x for x in v))


class ControlFuerza:
    def __init__(self, k_f=K_F, c_empuje=C_EMPUJE, f_max=F_MAX, v_normal_max=V_NORMAL_MAX):
        self.k_f, self.c_empuje = k_f, c_empuje
        self.f_max, self.v_normal_max = f_max, v_normal_max
        self.t_contacto = -1e9
        self.u = None
        self.activo = False
        self.f_deseada = 0.0

    def reiniciar(self):
        self.u = None
        self.activo = False
        self.f_deseada = 0.0
        self.t_contacto = -1e9

    def aplicar(self, vel, f_entorno, ahora, signo=1.0):
        """vel: velocidad ordenada (base_link, m/s); f_entorno: fuerza filtrada (N)
        del entorno sobre la pinza. Devuelve (vel_salida, activo)."""
        n = norma(f_entorno)
        if not math.isfinite(n):
            return [0.0, 0.0, 0.0], False
        if n > UMBRAL:
            self.t_contacto = ahora
            self.u = [signo * x / n for x in f_entorno]
        elif self.u is None or ahora - self.t_contacto > T_MANTENER:
            self.activo = False
            self.f_deseada = 0.0
            return list(vel), False
        u = self.u
        vn = sum(vel[i] * u[i] for i in range(3))
        vt = [vel[i] - vn * u[i] for i in range(3)]
        fd = min(self.f_max, self.c_empuje * max(0.0, -vn))
        vn_out = max(-self.v_normal_max, min(self.v_normal_max, self.k_f * (n - fd)))
        vn_out = max(vn_out, -V_APROX_MAX)
        if vn > 0.0:                      # el operador se aleja: nunca más lento que él
            vn_out = max(vn_out, vn)
        self.activo = True
        self.f_deseada = fd
        return [vt[i] + vn_out * u[i] for i in range(3)], True

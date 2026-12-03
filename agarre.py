"""Agarre con detección de contacto para la Robotiq 2F-140 simulada (v1 y v2).

Problema (Omni real y pruebas_sim/prueba_pinza.py, 2026-12-03): /gripper_cmd
lleva la pinza en POSICIÓN hacia «cerrada del todo» (finger_joint 0.7). Al
tocar el objeto, el dedo frena de ~0.27 rad/s a ~0.01 rad/s, pero el
controlador sigue empujando y el dedo se va hundiendo en el objeto (de 0.45
a 0.51 rad en 5 s); el objeto resbala y se cae.

Solución: si el dedo se frena (< V_CONTACTO) mientras la orden pide seguir
cerrando, es que ha tocado el objeto. A partir de ahí la orden se congela en
la posición del dedo + APRIETE, así el controlador hace una fuerza moderada
y constante y no lo atraviesa. Al abrir (la orden baja de la posición
sujeta) se suelta.
"""
from collections import deque

ESCALA = 0.7          # /gripper_cmd 1.0 = finger_joint 0.7 rad (gen3_cartesian_controller)
APRIETE = 0.03        # rad de más sobre la posición de contacto
V_CONTACTO = 0.04     # rad/s: por debajo, el dedo está frenado por el objeto
VENTANA = 0.2         # s para estimar la velocidad del dedo
HUECO_ORDEN = 0.08    # rad: la orden tiene que ir por delante del dedo
DEDO_MIN = 0.03       # rad: el dedo ya se ha movido (no es el arranque)
V_MOVIENDO = 0.10     # rad/s: el dedo venía cerrando de verdad...
T_MOVIENDO = 0.6      # s: ...hace menos de esto (si no, es un arranque desde parado)


class DetectorAgarre:
    def __init__(self, apriete=APRIETE):
        self.apriete = apriete
        self.hist = deque()
        self.sujeto = False
        self.q_sujeto = None
        self.t_rapido = -1e9

    def velocidad(self):
        if len(self.hist) < 2 or self.hist[-1][0] - self.hist[0][0] < 0.7 * VENTANA:
            return None
        (t0, q0), (t1, q1) = self.hist[0], self.hist[-1]
        return (q1 - q0) / max(1e-3, t1 - t0)

    def filtrar(self, orden, q, ahora):
        """orden: 0..1 que pide el operador; q: finger_joint (rad) o None. Devuelve la orden a mandar."""
        if q is None:
            return orden
        self.hist.append((ahora, q))
        while len(self.hist) > 2 and ahora - self.hist[1][0] >= VENTANA:
            self.hist.popleft()
        if self.sujeto:
            if orden * ESCALA < self.q_sujeto - 0.02:        # el operador abre: soltar
                self.sujeto = False
                return orden
            return min(orden, (self.q_sujeto + self.apriete) / ESCALA)
        v = self.velocidad()
        if v is not None and v > V_MOVIENDO:
            self.t_rapido = ahora
        if (v is not None and orden * ESCALA - q > HUECO_ORDEN and q > DEDO_MIN
                and v < V_CONTACTO and ahora - self.t_rapido < T_MOVIENDO):
            self.sujeto = True
            self.q_sujeto = q
            return min(orden, (q + self.apriete) / ESCALA)
        return orden

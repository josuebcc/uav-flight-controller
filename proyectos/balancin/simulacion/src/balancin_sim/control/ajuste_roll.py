"""Ganancias de roll a partir de las caídas libres y la pesada estática."""

import numpy as np

from balancin_sim.dynamics import Balancin

B_SOBRE_I = 0.27          # s⁻¹
MGD_SOBRE_I = 7.9         # s⁻²
PAR_SECO_SOBRE_I = 0.09   # rad/s²


def calcular_ganancias(inercia, tau_m):
    """Asigna polos con el motor y compensa el polo α·ωn en la referencia."""
    omega_n = 3.0
    zeta = 1.0
    alfa = 1.0
    polo_referencia = alfa * omega_n
    amortiguacion = 2 * zeta * omega_n
    # El PID no cambia el coeficiente de s³ del polinomio normalizado.
    polo_rapido = 1 / tau_m + B_SOBRE_I - amortiguacion - polo_referencia
    if polo_rapido < 4 * omega_n:
        raise ValueError("El cuarto polo debe quedar al menos a 4·ωn")
    _, _, s2, s1, s0 = tau_m * np.polymul(
        [1, amortiguacion, omega_n**2], np.polymul([1, polo_referencia], [1, polo_rapido]),
    )
    kd = inercia * (s2 - B_SOBRE_I - tau_m * MGD_SOBRE_I)
    kp = inercia * (s1 - MGD_SOBRE_I)
    ki = inercia * s0
    beta = ki / (polo_referencia * kp)
    if not 0 < beta <= 1:
        raise ValueError("Escoge polos que den un peso de referencia entre 0 y 1")
    return tuple(round(float(ganancia), 5) for ganancia in (kp, ki, kd, beta))


_nominal = Balancin()
# Arandela de 6 g sobre el eje del motor, con un desplazamiento de 11°.
# Se aproxima el brazo horizontal por r·cos(11°).
MGD_ENSAYO = 0.006 * 9.80665 * _nominal.r / np.tan(np.deg2rad(11))
INERCIA_ENSAYO = MGD_ENSAYO / MGD_SOBRE_I
KP, KI, KD, BETA = calcular_ganancias(INERCIA_ENSAYO, _nominal.tau_m)

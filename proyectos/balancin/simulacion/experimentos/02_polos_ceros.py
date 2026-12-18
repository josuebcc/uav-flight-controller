"""Experimento 02: polos y ceros, Bode y Nyquist del balancín para unas ganancias dadas.

Planta con motor:   G(s) = 1 / ((τ_m·s + 1)(I·s² + b·s + mgd))
PID (dos caminos):  T_ref = F(s)·Θ_ref − C(s)·Θ
    F(s) = β·Kp + Ki/s                         (referencia, fuera del lazo)
    C(s) = Kp + Ki/s + Kd·s·H_f(s)             (medida, dentro del lazo)
Filtro de θ̇:        H_f(s) = 1 / (T_f²·s² + √2·T_f·s + 1)  (orden 2; orden 1: 1 / (T_f·s + 1))
Lazo abierto:       L(s) = C(s)·G(s)
Lazo cerrado:       Θ/Θ_ref = F·G / (1 + C·G)
"""

import control as ct
import matplotlib.pyplot as plt
import numpy as np

from balancin_sim.control.ajuste_roll import (
    B_SOBRE_I,
    BETA,
    INERCIA_ENSAYO,
    KD,
    KI,
    KP,
    MGD_ENSAYO,
)
from balancin_sim.dynamics import Balancin

# ---------------------------------------------------------------- Ganancias del PID (entrada)
F_C = 25.0         # frecuencia de corte del filtro de θ̇ [Hz]
ORDEN_FILTRO = 2   # orden del filtro paso bajo de θ̇ (1 o 2: Butterworth)

# ---------------------------------------------------------------- Planta
planta = Balancin(inercia=INERCIA_ENSAYO, b=B_SOBRE_I * INERCIA_ENSAYO, mgd=MGD_ENSAYO)
Inercia, b_roz_eje, mgd, tau_m = planta.inercia, planta.b, planta.mgd, planta.tau_m
T_f = 1 / (2 * np.pi * F_C)  # constante de tiempo del filtro [s]

# ---------------------------------------------------------------- Funciones de transferencia
s = ct.tf("s")  # variable de Laplace

G = 1 / ((tau_m * s + 1) * (Inercia * s**2 + b_roz_eje * s + mgd))
H_f = (
    1 / (T_f**2 * s**2 + np.sqrt(2) * T_f * s + 1)
    if ORDEN_FILTRO == 2
    else 1 / (T_f * s + 1)
)
C = KP + KI / s + KD * s * H_f             # PID, camino de la medida (dentro del lazo)
F = BETA * KP + KI / s                     # PID, camino de la referencia
L = C * G                                 # lazo abierto
L.update_names(name="Lazo abierto")
T = ct.minreal(F * ct.feedback(G, C), verbose=False)  # Θ/Θ_ref

# ---------------------------------------------------------------- Polos y ceros del lazo cerrado
mapa = ct.pole_zero_map(T)
polos = ct.poles(ct.feedback(L, 1))  # raíces de 1 + C·G = 0

print("Polos de la planta:", np.round(np.sort_complex(ct.poles(G)), 2))
print("Polos del lazo cerrado:", np.round(np.sort_complex(polos), 2))
print("Ceros de Θ/Θ_ref:", np.round(np.sort_complex(mapa.zeros), 2))
print("Lazo cerrado", "ESTABLE" if np.all(polos.real < 0) else "INESTABLE")

# ---------------------------------------------------------------- Márgenes y Nyquist
(
    margen_gan,
    margen_fase,
    _,
    cruces_fase,  # frecuencias donde la fase de L es −180° (módulo 360°)
    cruces_gan,   # frecuencias donde la magnitud de L es 1 (0 dB)
    _,
) = ct.stability_margins(L, returnall=True)

for frecuencia, margen in zip(cruces_gan, margen_fase, strict=True):
    print(f"Margen de fase de {margen:.1f}° a {frecuencia:.2f} rad/s (cruce de 0 dB)")
for frecuencia, factor in zip(cruces_fase, margen_gan, strict=True):
    margen_db = 20 * np.log10(factor)
    print(
        f"Margen de ganancia de {margen_db:+.1f} dB (×{factor:.2f}) "
        f"a {frecuencia:.2f} rad/s (cruce de −180°)"
    )


# polos y ceros
ct.pole_zero_plot(mapa, grid=False, title="Polos y ceros de Θ/Θ_ref")
#  Bode de L con márgenes
ct.bode_plot(L, omega_limits=(1e-2, 1e3), display_margins=True, dB=True)
# Nyquist de L
ct.nyquist_plot(L)

plt.show()

"""Experimento 02: polos y ceros, Bode y Nyquist del balancín para unas ganancias dadas.

Planta con motor:   G(s) = 1 / ((τ_m·s + 1)(I·s² + b·s − mgd))
PID (dos caminos):  T_ref = F(s)·Θ_ref − C(s)·Θ
    F(s) = β·Kp + Ki/s                         (referencia, fuera del lazo)
    C(s) = Kp + Ki/s + Kd·s / (T_f·s + 1)      (medida, dentro del lazo)
Lazo abierto:       L(s) = C(s)·G(s)
Lazo cerrado:       Θ/Θ_ref = F·G / (1 + C·G)
"""

import control as ct
import matplotlib.pyplot as plt
import numpy as np

from balancin_sim.dynamics import Balancin

# ---------------------------------------------------------------- Ganancias del PID (entrada)
KP = 0.8397        # [N·m/rad]
KI = 0.184        # [N·m/(rad·s)]
KD = 0.0890        # [N·m·s/rad]
BETA = 0.464       # setpoint weighting de la P, entre 0 y 1
F_C = 15.0         # frecuencia de corte del filtro de θ̇ [Hz]

# ---------------------------------------------------------------- Planta
planta = Balancin()
Inercia, b_roz_eje, mgd, tau_m = planta.inercia, planta.b, planta.mgd, planta.tau_m
T_f = 1 / (2 * np.pi * F_C)  # constante de tiempo del filtro [s]

# ---------------------------------------------------------------- Funciones de transferencia
s = ct.tf("s")  # variable de Laplace

G = 1 / ((tau_m * s + 1) * (Inercia * s**2 + b_roz_eje * s - mgd))  # planta: motor y barra
C = KP + KI / s + KD * s / (T_f * s + 1)  # PID, camino de la medida (dentro del lazo)
F = BETA * KP + KI / s                     # PID, camino de la referencia
L = C * G                                 # lazo abierto
L.update_names(name="Lazo abierto")
T = ct.minreal(F * ct.feedback(G, C), verbose=False)  # Θ/Θ_ref

# ---------------------------------------------------------------- Polos y ceros del lazo cerrado
mapa = ct.pole_zero_map(T)
polos = ct.poles(ct.feedback(L, 1))  # raíces de 1 + C·G = 0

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

print(
    f"Margen de fase de {margen_fase[0]:.1f}° "
    f"a {cruces_gan[0]:.2f} rad/s (cruce de 0 dB)"
)
for frecuencia, factor in zip(cruces_fase, margen_gan, strict=True):
    margen_db = 20 * np.log10(factor)
    print(
        f"Margen de ganancia de {margen_db:+.1f} dB (×{factor:.2f}) "f"a {frecuencia:.2f} rad/s (cruce de −180°)"
    )


titulo = f"Kp = {KP}, Ki = {KI}, Kd = {KD}, β = {BETA}, f_c = {F_C} Hz"

# polos y ceros
ct.pole_zero_plot(mapa, grid=False, title="Polos y ceros de Θ/Θ_ref")
#  Bode de L con márgenes
ct.bode_plot(L, omega_limits=(1e-2, 1e3), display_margins=True, dB=True)
# Nyquist de L
ct.nyquist_plot(L)

plt.show()

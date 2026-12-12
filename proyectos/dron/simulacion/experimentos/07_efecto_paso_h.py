"""Experimento 07: efecto del periodo de control h (ZOH) en los PD de altura y actitud.

La física va siempre a 0,5 ms; solo cambia cada cuánto calcula u el controlador.
"""

import matplotlib.pyplot as plt
import numpy as np

from uav_sim.control.pd_altura_actitud_2d import control_pd_altura_actitud
from uav_sim.dynamics.drone_2d import Drone2D
from uav_sim.integrators.one_step import rk4_step
from uav_sim.simulacion import simular_lazo_cerrado

dron = Drone2D(m=1.0, J=0.01, r=0.1)
duracion = 4.0  # [s]
T_max = 2 * dron.m * dron.g
periodos_control = [0.0025, 0.005, 0.01, 0.02, 0.05, 0.1]  # h_control a probar [s]
h_fisica = 0.0005  # paso de la física, fijo [s]

# Ganancias (las mismas que en el 06)
zeta_z, w_z = 0.69, 2.9
zeta_th, w_th = 0.7, 20.0
kp_z = dron.m * w_z**2
kd_z = 2 * zeta_z * w_z * dron.m
kp_th = dron.J * w_th**2
kd_th = 2 * zeta_th * w_th * dron.J

theta_ref = np.radians(10)
mp_z, mp_th = [], []  # overshoot medido para cada h

plt.figure(figsize=(18, 5))

for h_control in periodos_control:
    numero_pasos = round(duracion / h_control)
    reposo = np.array([0.0, 5.0, 0.0, 0.0, 0.0, 0.0])

    # A · escalón de altura 5 → 6 m
    tiempos, estados, _ = simular_lazo_cerrado(
        rk4_step,
        dron.f,
        control_pd_altura_actitud,
        reposo,
        numero_pasos,
        h_control,
        h_fisica=h_fisica,
        z_ref=6.0,
        theta_ref=0.0,
        kp_z=kp_z,
        kd_z=kd_z,
        kp_th=kp_th,
        kd_th=kd_th,
        m=dron.m,
        g=dron.g,
        T_max=T_max,
    )
    plt.subplot(1, 3, 1)
    plt.plot(tiempos, estados[:, 1], label=f"h = {h_control} s")
    mp_z.append(100 * (np.max(estados[:, 1]) - 6.0) / 1.0)

    # B · escalón de actitud 0 → 10°
    tiempos, estados, _ = simular_lazo_cerrado(
        rk4_step,
        dron.f,
        control_pd_altura_actitud,
        reposo,
        numero_pasos,
        h_control,
        h_fisica=h_fisica,
        z_ref=5.0,
        theta_ref=theta_ref,
        kp_z=kp_z,
        kd_z=kd_z,
        kp_th=kp_th,
        kd_th=kd_th,
        m=dron.m,
        g=dron.g,
        T_max=T_max,
    )
    plt.subplot(1, 3, 2)
    plt.plot(tiempos, np.degrees(estados[:, 2]), label=f"h = {h_control} s")
    mp_th.append(100 * (np.max(estados[:, 2]) - theta_ref) / theta_ref)

# Gráfico 1: altura
plt.subplot(1, 3, 1)
plt.axhline(6.0, color="gray", linestyle=":")
plt.title("A · Escalón de altura según h")
plt.xlabel("Tiempo [s]")
plt.ylabel("z [m]")
plt.legend()
plt.grid(True)

# Gráfico 2: actitud
plt.subplot(1, 3, 2)
plt.axhline(10, color="gray", linestyle=":")
plt.title("B · Escalón de actitud según h")
plt.xlabel("Tiempo [s]")
plt.ylabel("θ [°]")
plt.xlim(0, 1)
plt.ylim(0, 20)  # si un lazo se vuelve inestable, que no aplaste las demás curvas
plt.legend()
plt.grid(True)

# Gráfico 3: overshoot frente a h
# La física va siempre a 0,5 ms: lo que cambia con h es solo el muestreo (ZOH).
plt.subplot(1, 3, 3)
plt.semilogx(periodos_control, mp_z, "o-", label="Altura")
plt.semilogx(periodos_control, mp_th, "s-", label="Actitud")
plt.axhline(5.0, color="gray", linestyle=":", label="Predicho (≈ 5 %)")
plt.title("Overshoot frente al periodo de control h")
plt.xlabel("Periodo de control h [s]")
plt.ylabel("Mp [%]")
plt.ylim(0, 30)  # un punto que se salga por arriba indica que ese lazo se ha vuelto inestable
plt.legend()
plt.grid(True, which="both")

# Overshoot de cada h por consola (también los que se salgan del gráfico)
print("   h [s]   Mp altura [%]   Mp actitud [%]")
for i, h_control in enumerate(periodos_control):
    print(f"  {h_control:6.4f}   {mp_z[i]:12.2f}   {mp_th[i]:14.2f}")

plt.tight_layout()
plt.show()

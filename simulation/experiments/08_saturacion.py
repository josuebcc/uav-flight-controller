"""Experimento 08: saturación del empuje en escalones de altura grandes."""

import matplotlib.pyplot as plt
import numpy as np

from uav_sim.control.pd_altura_actitud_2d import control_pd_altura_actitud
from uav_sim.dynamics.drone_2d import Drone2D
from uav_sim.integrators.one_step import rk4_step
from uav_sim.simulacion import simular_lazo_cerrado

dron = Drone2D(m=1.0, J=0.01, r=0.1)
h_control = 0.01  # periodo del controlador [s]
h_fisica = 0.001  # paso de la física [s]
duracion = 5.0  # [s]
numero_pasos = round(duracion / h_control)
T_max = 2 * dron.m * dron.g  # [N]

# Ganancias (las mismas que en el 06)
kp_z, kd_z = 8.41, 4.0
kp_th, kd_th = 4.0, 0.28

escalones = [1.0, 2.0, 4.0]  # tamaño del escalón de altura [m]
estadoreposo = np.array([0.0, 5.0, 0.0, 0.0, 0.0, 0.0])

plt.figure(figsize=(16, 5))

for dz in escalones:
    z_ref = 5.0 + dz
    tiempos, estados, entradas = simular_lazo_cerrado(
        rk4_step,
        dron.f,
        control_pd_altura_actitud,
        estadoreposo,
        numero_pasos,
        h_control,
        h_fisica=h_fisica,
        z_ref=z_ref,
        theta_ref=0.0,
        kp_z=kp_z,
        kd_z=kd_z,
        kp_th=kp_th,
        kd_th=kd_th,
        m=dron.m,
        g=dron.g,
        T_max=T_max,
    )

    normalizada = (estados[:, 1] - 5.0) / dz  # 0 al principio, 1 en la referencia

    # Gráfico 1: altura real
    plt.subplot(1, 3, 1)
    plt.plot(tiempos, estados[:, 1], label=f"Δz = {dz:.0f} m")

    # Gráfico 2: altura normalizada (si fuera lineal, las curvas coincidirían)
    plt.subplot(1, 3, 2)
    plt.plot(tiempos, normalizada, label=f"Δz = {dz:.0f} m")

    # Gráfico 3: empuje pedido (ya recortado por el controlador)
    plt.subplot(1, 3, 3)
    plt.plot(tiempos[:-1], entradas[:, 0], label=f"Δz = {dz:.0f} m")


plt.subplot(1, 3, 1)
plt.title("Altura según el tamaño del escalón")
plt.xlabel("Tiempo [s]")
plt.ylabel("z [m]")
plt.legend()
plt.grid(True)

plt.subplot(1, 3, 2)
plt.axhline(1.0, color="gray", linestyle=":")
plt.title("Altura normalizada (z − 5)/Δz")
plt.xlabel("Tiempo [s]")
plt.ylabel("Fracción del escalón")
plt.legend()
plt.grid(True)

plt.subplot(1, 3, 3)
plt.axhline(T_max, color="red", linestyle=":", label="T_max")
plt.axhline(dron.m * dron.g, color="gray", linestyle=":", label="m·g")
plt.title("Empuje T")
plt.xlabel("Tiempo [s]")
plt.ylabel("T [N]")
plt.legend()
plt.grid(True)

plt.tight_layout()
plt.show()

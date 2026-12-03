"""Experimento 06: PD de altura y de actitud del dron plano (predicho frente a medido)."""

import matplotlib.pyplot as plt
import numpy as np

from uav_sim.control.pd_altura_actitud_2d import control_pd_altura_actitud
from uav_sim.dynamics.drone_2d import Drone2D
from uav_sim.integrators.one_step import rk4_step
from uav_sim.simulacion import simular_lazo_cerrado

# m: masa [kg], J: momento de inercia [kg·m²], r: distancia a cada hélice [m].
dron = Drone2D(m=1.0, J=0.01, r=0.1)
h_control = 0.01  # periodo del controlador [s]
h_fisica = 0.001  # paso de la física [s]
duracion = 4.0  # simular 4 segundos
numero_pasos = round(duracion / h_control)
T_max = 2 * dron.m * dron.g  # empuje máximo de los motores [N]

# GANANCIAS POR ASIGNACIÓN DE POLOS (cuaderno, sección 15)

# Altura: 5 % de overshoot y 2 s de settling time (ejercicio de la T7).
zeta_z = 0.69
w_z = 2.9  # [rad/s]
kp_z = dron.m * w_z**2  # ≈ 8,4
kd_z = 2 * zeta_z * w_z * dron.m  # ≈ 4,0

# Actitud: mucho más rápida que la altura.
zeta_th = 0.7
w_th = 20.0  # [rad/s]
kp_th = dron.J * w_th**2  # = 4,0
kd_th = 2 * zeta_th * w_th * dron.J  # = 0,28


# ============================================================
# FIGURA 1 · EXPERIMENTO A: ESCALÓN DE ALTURA 5 → 6 m (θ_ref = 0)
# ============================================================

estado_inicial = np.array([0.0, 5.0, 0.0, 0.0, 0.0, 0.0])  # quieto a 5 m
z_ref = 6.0
theta_ref = 0.0

tiempos, estados, entradas = simular_lazo_cerrado(
    rk4_step,
    dron.f,
    control_pd_altura_actitud,
    estado_inicial,
    numero_pasos,
    h_control,
    h_fisica=h_fisica,
    z_ref=z_ref,
    theta_ref=theta_ref,
    kp_z=kp_z,
    kd_z=kd_z,
    kp_th=kp_th,
    kd_th=kd_th,
    m=dron.m,
    g=dron.g,
    T_max=T_max,
)
tiempos_u = tiempos[:-1]  # N órdenes para N+1 instantes: la orden k actúa entre t_k y t_k+1
u1, u2 = dron.mixer(entradas[:, 0], entradas[:, 1])  # empuje de cada motor

plt.figure("A · Escalón de altura", figsize=(20, 7))
plt.suptitle("A · Escalón de altura 5 → 6 m (θ_ref = 0)")

# Fila 1: posiciones, empuje total y motor 1
plt.subplot(2, 5, 1)  # 2 filas, 5 columnas, gráfico 1
plt.plot(tiempos, estados[:, 0])
plt.ylabel("x [m]")
plt.grid(True)

plt.subplot(2, 5, 2)  # gráfico 2
plt.plot(tiempos, estados[:, 1])
plt.axhline(z_ref, color="gray", linestyle=":")  # referencia
plt.ylabel("z [m]")
plt.grid(True)

plt.subplot(2, 5, 3)  # gráfico 3
plt.plot(tiempos, np.degrees(estados[:, 2]))
plt.ylabel("θ [°]")
plt.grid(True)

plt.subplot(2, 5, 4)  # gráfico 4: variable de control
plt.plot(tiempos_u, entradas[:, 0])
plt.axhline(dron.m * dron.g, color="gray", linestyle=":")  # empuje de hover
plt.axhline(T_max, color="red", linestyle=":")  # saturación
plt.ylabel("T [N]")
plt.grid(True)

plt.subplot(2, 5, 5)  # gráfico 5: motor 1
plt.plot(tiempos_u, u1)
plt.axhline(dron.m * dron.g / 2, color="gray", linestyle=":")  # hover: m·g/2 en cada motor
plt.ylabel("u₁ [N] (hélice +x)")
plt.grid(True)

# Fila 2: velocidades, par y motor 2
plt.subplot(2, 5, 6)  # gráfico 6
plt.plot(tiempos, estados[:, 3])
plt.xlabel("Tiempo [s]")
plt.ylabel("ẋ [m/s]")
plt.grid(True)

plt.subplot(2, 5, 7)  # gráfico 7
plt.plot(tiempos, estados[:, 4])
plt.xlabel("Tiempo [s]")
plt.ylabel("ż [m/s]")
plt.grid(True)

plt.subplot(2, 5, 8)  # gráfico 8
plt.plot(tiempos, np.degrees(estados[:, 5]))
plt.xlabel("Tiempo [s]")
plt.ylabel("θ̇ [°/s]")
plt.grid(True)

plt.subplot(2, 5, 9)  # gráfico 9: variable de control
plt.plot(tiempos_u, entradas[:, 1])
plt.xlabel("Tiempo [s]")
plt.ylabel("τ [N·m]")
plt.grid(True)

plt.subplot(2, 5, 10)  # gráfico 10: motor 2
plt.plot(tiempos_u, u2)
plt.axhline(dron.m * dron.g / 2, color="gray", linestyle=":")
plt.xlabel("Tiempo [s]")
plt.ylabel("u₂ [N] (hélice −x)")
plt.grid(True)

plt.tight_layout()

# Predicho frente a medido (altura)
alturas = estados[:, 1]
mp_predicho = 100 * np.exp(-np.pi * zeta_z / np.sqrt(1 - zeta_z**2))  # [%]
ts_predicho = 4 / (zeta_z * w_z)  # [s]
mp_medido = 100 * (np.max(alturas) - z_ref) / (z_ref - 5.0)  # cuánto se pasa, en % del salto
fuera = np.abs(alturas - z_ref) > 0.02 * (z_ref - 5.0)  # True donde está fuera de la banda del 2 %
ts_medido = tiempos[np.nonzero(fuera)[0][-1] + 1]  # instante justo después de la última salida

print("A · Altura      Mp [%]   Ts [s]")
print(f"  Predicho      {mp_predicho:6.2f}   {ts_predicho:5.2f}")
print(f"  Medido        {mp_medido:6.2f}   {ts_medido:5.2f}")


# ============================================================
# FIGURA 2 · EXPERIMENTO B: ESCALÓN DE ACTITUD θ_ref = 10° (z_ref = 5 m)
# ============================================================

estado_inicial = np.array([0.0, 5.0, 0.0, 0.0, 0.0, 0.0])
z_ref = 5.0
theta_ref = np.radians(10)

tiempos, estados, entradas = simular_lazo_cerrado(
    rk4_step,
    dron.f,
    control_pd_altura_actitud,
    estado_inicial,
    numero_pasos,
    h_control,
    h_fisica=h_fisica,
    z_ref=z_ref,
    theta_ref=theta_ref,
    kp_z=kp_z,
    kd_z=kd_z,
    kp_th=kp_th,
    kd_th=kd_th,
    m=dron.m,
    g=dron.g,
    T_max=T_max,
)
tiempos_u = tiempos[:-1]
u1, u2 = dron.mixer(entradas[:, 0], entradas[:, 1])

bajada_predicha = dron.m * dron.g * (1 / np.cos(theta_ref) - 1) / kp_z  # e = m·g·(1/cos θ − 1)/Kp

plt.figure("B · Escalón de actitud", figsize=(20, 7))
plt.suptitle("B · Escalón de actitud θ_ref = 10° (z_ref = 5 m, sin lazo lateral)")

# Fila 1: posiciones, empuje total y motor 1
plt.subplot(2, 5, 1)
plt.plot(tiempos, estados[:, 0])
plt.ylabel("x [m]")
plt.grid(True)

plt.subplot(2, 5, 2)
plt.plot(tiempos, estados[:, 1])
plt.axhline(z_ref, color="gray", linestyle=":")  # referencia
plt.axhline(z_ref - bajada_predicha, color="red", linestyle=":")  # dónde predecimos que se queda
plt.ylabel("z [m]")
plt.grid(True)

plt.subplot(2, 5, 3)
plt.plot(tiempos, np.degrees(estados[:, 2]))
plt.axhline(10, color="gray", linestyle=":")  # referencia
plt.ylabel("θ [°]")
plt.grid(True)

plt.subplot(2, 5, 4)
plt.plot(tiempos_u, entradas[:, 0])
plt.axhline(dron.m * dron.g, color="gray", linestyle=":")  # empuje de hover
plt.axhline(dron.m * dron.g / np.cos(theta_ref), color="red", linestyle=":")  # m·g/cos θ
plt.ylabel("T [N]")
plt.grid(True)

plt.subplot(2, 5, 5)
plt.plot(tiempos_u, u1)
plt.axhline(dron.m * dron.g / 2, color="gray", linestyle=":")  # hover
plt.axhline(dron.m * dron.g / (2 * np.cos(theta_ref)), color="red", linestyle=":")  # inclinado
plt.ylabel("u₁ [N] (hélice +x)")
plt.grid(True)

# Fila 2: velocidades, par y motor 2
plt.subplot(2, 5, 6)
plt.plot(tiempos, estados[:, 3])
plt.xlabel("Tiempo [s]")
plt.ylabel("ẋ [m/s]")
plt.grid(True)

plt.subplot(2, 5, 7)
plt.plot(tiempos, estados[:, 4])
plt.xlabel("Tiempo [s]")
plt.ylabel("ż [m/s]")
plt.grid(True)

plt.subplot(2, 5, 8)
plt.plot(tiempos, np.degrees(estados[:, 5]))
plt.xlabel("Tiempo [s]")
plt.ylabel("θ̇ [°/s]")
plt.grid(True)

plt.subplot(2, 5, 9)
plt.plot(tiempos_u, entradas[:, 1])
plt.xlabel("Tiempo [s]")
plt.ylabel("τ [N·m]")
plt.grid(True)

plt.subplot(2, 5, 10)
plt.plot(tiempos_u, u2)
plt.axhline(dron.m * dron.g / 2, color="gray", linestyle=":")
plt.axhline(dron.m * dron.g / (2 * np.cos(theta_ref)), color="red", linestyle=":")
plt.xlabel("Tiempo [s]")
plt.ylabel("u₂ [N] (hélice −x)")
plt.grid(True)

plt.tight_layout()

# Predicho frente a medido (actitud y bajada de altura)
theta = estados[:, 2]
alturas = estados[:, 1]
mp_predicho = 100 * np.exp(-np.pi * zeta_th / np.sqrt(1 - zeta_th**2))
ts_predicho = 4 / (zeta_th * w_th)
mp_medido = 100 * (np.max(theta) - theta_ref) / theta_ref
fuera = np.abs(theta - theta_ref) > 0.02 * theta_ref
ts_medido = tiempos[np.nonzero(fuera)[0][-1] + 1]

print("\nB · Actitud     Mp [%]   Ts [s]")
print(f"  Predicho      {mp_predicho:6.2f}   {ts_predicho:5.2f}")
print(f"  Medido        {mp_medido:6.2f}   {ts_medido:5.2f}")
print(
    f"\nB · Bajada de altura: predicha {100 * bajada_predicha:.2f} cm, "
    f"medida {100 * (z_ref - alturas[-1]):.2f} cm"
)

# Mostrar las dos figuras (cada una en su ventana).
plt.show()

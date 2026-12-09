"""Dron 2D: modelo lineal frente a no lineal (escenarios A–D) y error frente a θ₀ (E)."""

import matplotlib.pyplot as plt
import numpy as np

from uav_sim.dynamics.drone_2d import Drone2D, Drone2DLinealizado
from uav_sim.integrators.one_step import rk4_step
from uav_sim.simulacion import simular

# m: masa [kg], J: momento de inercia [kg·m²], r: distancia a cada hélice [m].
dron = Drone2D(m=1.0, J=0.01, r=0.1)
dron_lin = Drone2DLinealizado(dron)
paso = 0.01  # calcular el estado cada 0,01 segundos
duracion = 3.0  # simular 3 segundos
numero_pasos = round(duracion / paso)

# Figura 1: trayectoria x-z y posiciones (x, z, θ) × 4 experimentos.
fig1 = plt.figure("Posiciones y trayectoria", figsize=(16, 10))
# Figura 2: velocidades (ẋ, ż, θ̇) × 4 experimentos.
fig2 = plt.figure("Velocidades", figsize=(16, 8))


# EXPERIMENTO A: EMPUJE CONSTANTE / HOVER

estado_inicial = np.array([0.0, 5.0, 0.0, 0.0, 0.0, 0.0])
empuje = dron.m * dron.g
par = 0.0
entradas = np.tile([empuje, par], (numero_pasos, 1))

tiempos, estados = simular(rk4_step, dron.f, estado_inicial, entradas, paso)
tiempos_lin, estados_lin = simular(rk4_step, dron_lin.f, estado_inicial, entradas, paso)

plt.figure(fig1.number)
plt.subplot(4, 4, 1)
plt.plot(estados[:, 0], estados[:, 1], "o-", label="No lineal")
plt.plot(estados_lin[:, 0], estados_lin[:, 1], "x--", label="Linealizado")
plt.xlabel("Posición x [m]")
plt.ylabel("Altura z [m]")
plt.title("A · Hover (5 m)")
plt.axis("equal")
plt.legend()
plt.grid(True)

plt.subplot(4, 4, 5)
plt.plot(tiempos, estados[:, 0], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 0], "--", label="Linealizado")
plt.ylabel("x [m]")
plt.legend()
plt.grid(True)

plt.subplot(4, 4, 9)
plt.plot(tiempos, estados[:, 1], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 1], "--", label="Linealizado")
plt.ylabel("z [m]")
plt.legend()
plt.grid(True)

plt.subplot(4, 4, 13)
plt.plot(tiempos, np.degrees(estados[:, 2]), label="No lineal")
plt.plot(tiempos_lin, np.degrees(estados_lin[:, 2]), "--", label="Linealizado")
plt.xlabel("Tiempo [s]")
plt.ylabel("θ [°]")
plt.legend()
plt.grid(True)

plt.figure(fig2.number)
plt.subplot(3, 4, 1)
plt.plot(tiempos, estados[:, 3], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 3], "--", label="Linealizado")
plt.title("A · Hover (5 m)")
plt.ylabel("ẋ [m/s]")
plt.legend()
plt.grid(True)

plt.subplot(3, 4, 5)
plt.plot(tiempos, estados[:, 4], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 4], "--", label="Linealizado")
plt.ylabel("ż [m/s]")
plt.legend()
plt.grid(True)

plt.subplot(3, 4, 9)
plt.plot(tiempos, np.degrees(estados[:, 5]), label="No lineal")
plt.plot(tiempos_lin, np.degrees(estados_lin[:, 5]), "--", label="Linealizado")
plt.xlabel("Tiempo [s]")
plt.ylabel("θ̇ [°/s]")
plt.legend()
plt.grid(True)


# EXPERIMENTO B: INCLINACIÓN INICIAL DE 5 GRADOS

estado_inicial = np.array([0.0, 5.0, np.radians(5), 0.0, 0.0, 0.0])
empuje = dron.m * dron.g
par = 0.0
entradas = np.tile([empuje, par], (numero_pasos, 1))

tiempos, estados = simular(rk4_step, dron.f, estado_inicial, entradas, paso)
tiempos_lin, estados_lin = simular(rk4_step, dron_lin.f, estado_inicial, entradas, paso)

plt.figure(fig1.number)
plt.subplot(4, 4, 2)
plt.plot(estados[:, 0], estados[:, 1], label="No lineal")
plt.plot(estados_lin[:, 0], estados_lin[:, 1], "--", label="Linealizado")
plt.xlabel("Posición x [m]")
plt.ylabel("Altura z [m]")
plt.title("B · Inclinación inicial 5°")
plt.axis("equal")
plt.legend()
plt.grid(True)

plt.subplot(4, 4, 6)
plt.plot(tiempos, estados[:, 0], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 0], "--", label="Linealizado")
plt.ylabel("x [m]")
plt.legend()
plt.grid(True)

plt.subplot(4, 4, 10)
plt.plot(tiempos, estados[:, 1], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 1], "--", label="Linealizado")
plt.ylabel("z [m]")
plt.legend()
plt.grid(True)

plt.subplot(4, 4, 14)
plt.plot(tiempos, np.degrees(estados[:, 2]), label="No lineal")
plt.plot(tiempos_lin, np.degrees(estados_lin[:, 2]), "--", label="Linealizado")
plt.xlabel("Tiempo [s]")
plt.ylabel("θ [°]")
plt.legend()
plt.grid(True)

plt.figure(fig2.number)
plt.subplot(3, 4, 2)
plt.plot(tiempos, estados[:, 3], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 3], "--", label="Linealizado")
plt.title("B · Inclinación inicial 5°")
plt.ylabel("ẋ [m/s]")
plt.legend()
plt.grid(True)

plt.subplot(3, 4, 6)
plt.plot(tiempos, estados[:, 4], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 4], "--", label="Linealizado")
plt.ylabel("ż [m/s]")
plt.legend()
plt.grid(True)

plt.subplot(3, 4, 10)
plt.plot(tiempos, np.degrees(estados[:, 5]), label="No lineal")
plt.plot(tiempos_lin, np.degrees(estados_lin[:, 5]), "--", label="Linealizado")
plt.xlabel("Tiempo [s]")
plt.ylabel("θ̇ [°/s]")
plt.legend()
plt.grid(True)


# EXPERIMENTO C: PULSO DE PAR DE 0,1 N·m DURANTE 0,1 SEGUNDOS

estado_inicial = np.array([0.0, 5.0, 0.0, 0.0, 0.0, 0.0])
empuje = dron.m * dron.g
par = 0.0
entradas = np.tile([empuje, par], (numero_pasos, 1))
entradas[: round(0.1 / paso), 1] = 0.1

tiempos, estados = simular(rk4_step, dron.f, estado_inicial, entradas, paso)
tiempos_lin, estados_lin = simular(rk4_step, dron_lin.f, estado_inicial, entradas, paso)

plt.figure(fig1.number)
plt.subplot(4, 4, 3)
plt.plot(estados[:, 0], estados[:, 1], label="No lineal")
plt.plot(estados_lin[:, 0], estados_lin[:, 1], "--", label="Linealizado")
plt.xlabel("Posición x [m]")
plt.ylabel("Altura z [m]")
plt.title("C · Pulso de par 0,1 N·m (0,1 s)")
plt.axis("equal")
plt.legend()
plt.grid(True)

plt.subplot(4, 4, 7)
plt.plot(tiempos, estados[:, 0], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 0], "--", label="Linealizado")
plt.ylabel("x [m]")
plt.legend()
plt.grid(True)

plt.subplot(4, 4, 11)
plt.plot(tiempos, estados[:, 1], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 1], "--", label="Linealizado")
plt.ylabel("z [m]")
plt.legend()
plt.grid(True)

plt.subplot(4, 4, 15)
plt.plot(tiempos, np.degrees(estados[:, 2]), label="No lineal")
plt.plot(tiempos_lin, np.degrees(estados_lin[:, 2]), "--", label="Linealizado")
plt.xlabel("Tiempo [s]")
plt.ylabel("θ [°]")
plt.legend()
plt.grid(True)

plt.figure(fig2.number)
plt.subplot(3, 4, 3)
plt.plot(tiempos, estados[:, 3], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 3], "--", label="Linealizado")
plt.title("C · Pulso de par 0,1 N·m (0,1 s)")
plt.ylabel("ẋ [m/s]")
plt.legend()
plt.grid(True)

plt.subplot(3, 4, 7)
plt.plot(tiempos, estados[:, 4], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 4], "--", label="Linealizado")
plt.ylabel("ż [m/s]")
plt.legend()
plt.grid(True)

plt.subplot(3, 4, 11)
plt.plot(tiempos, np.degrees(estados[:, 5]), label="No lineal")
plt.plot(tiempos_lin, np.degrees(estados_lin[:, 5]), "--", label="Linealizado")
plt.xlabel("Tiempo [s]")
plt.ylabel("θ̇ [°/s]")
plt.legend()
plt.grid(True)


# EXPERIMENTO D: MOTORES DESEQUILIBRADOS ALREDEDOR DEL HOVER (u1 > u2)

estado_inicial = np.array([0.0, 5.0, 0.0, 0.0, 0.0, 0.0])
delta = 0.01  # desequilibrio de empuje entre hélices [N]
u1 = dron.m * dron.g / 2 + delta
u2 = dron.m * dron.g / 2 - delta
empuje, par = dron.mixer_inverso(u1, u2)
entradas = np.tile([empuje, par], (numero_pasos, 1))

tiempos, estados = simular(rk4_step, dron.f, estado_inicial, entradas, paso)
tiempos_lin, estados_lin = simular(rk4_step, dron_lin.f, estado_inicial, entradas, paso)

plt.figure(fig1.number)
plt.subplot(4, 4, 4)
plt.plot(estados[:, 0], estados[:, 1], label="No lineal")
plt.plot(estados_lin[:, 0], estados_lin[:, 1], "--", label="Linealizado")
plt.xlabel("Posición x [m]")
plt.ylabel("Altura z [m]")
plt.title(f"D · Motores desequilibrados (δ = {delta} N)")
plt.axis("equal")
plt.legend()
plt.grid(True)

plt.subplot(4, 4, 8)
plt.plot(tiempos, estados[:, 0], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 0], "--", label="Linealizado")
plt.ylabel("x [m]")
plt.legend()
plt.grid(True)

plt.subplot(4, 4, 12)
plt.plot(tiempos, estados[:, 1], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 1], "--", label="Linealizado")
plt.ylabel("z [m]")
plt.legend()
plt.grid(True)

plt.subplot(4, 4, 16)
plt.plot(tiempos, np.degrees(estados[:, 2]), label="No lineal")
plt.plot(tiempos_lin, np.degrees(estados_lin[:, 2]), "--", label="Linealizado")
plt.xlabel("Tiempo [s]")
plt.ylabel("θ [°]")
plt.legend()
plt.grid(True)

plt.figure(fig2.number)
plt.subplot(3, 4, 4)
plt.plot(tiempos, estados[:, 3], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 3], "--", label="Linealizado")
plt.title(f"D · Motores desequilibrados (δ = {delta} N)")
plt.ylabel("ẋ [m/s]")
plt.legend()
plt.grid(True)

plt.subplot(3, 4, 8)
plt.plot(tiempos, estados[:, 4], label="No lineal")
plt.plot(tiempos_lin, estados_lin[:, 4], "--", label="Linealizado")
plt.ylabel("ż [m/s]")
plt.legend()
plt.grid(True)

plt.subplot(3, 4, 12)
plt.plot(tiempos, np.degrees(estados[:, 5]), label="No lineal")
plt.plot(tiempos_lin, np.degrees(estados_lin[:, 5]), "--", label="Linealizado")
plt.xlabel("Tiempo [s]")
plt.ylabel("θ̇ [°/s]")
plt.legend()
plt.grid(True)


# EXPERIMENTO E: ERROR DEL MODELO LINEAL VS ÁNGULO θ

fig3 = plt.figure("Error vs θ", figsize=(12, 8))
angulos_deg = np.arange(0, 52, 2)  # inclinación inicial de 0° a 50°, de 2° en 2°
duracion_err = 3.0
pasos_err = round(duracion_err / paso)

# Guardamos toda la trayectoria de errores: forma (n_angulos, pasos_err + 1, 6).
lista_err_1 = []
lista_err_2 = []

entradas_hover = np.tile([1.0 * dron.m * dron.g, 0.0], (pasos_err, 1))
entradas_exceso = np.tile([1.2 * dron.m * dron.g, 0.0], (pasos_err, 1))

for angulo in angulos_deg:
    x0 = np.array([0.0, 5.0, np.radians(angulo), 0.0, 0.0, 0.0])

    _, estados_nl_hover = simular(rk4_step, dron.f, x0, entradas_hover, paso)
    _, estados_lin_hover = simular(rk4_step, dron_lin.f, x0, entradas_hover, paso)
    lista_err_1.append(np.abs(estados_nl_hover - estados_lin_hover))

    _, estados_nl_exceso = simular(rk4_step, dron.f, x0, entradas_exceso, paso)
    _, estados_lin_exceso = simular(rk4_step, dron_lin.f, x0, entradas_exceso, paso)
    lista_err_2.append(np.abs(estados_nl_exceso - estados_lin_exceso))

errores_1 = np.array(lista_err_1)
errores_2 = np.array(lista_err_2)

t_inicial = 1.0
k_inicial = round(t_inicial / paso)
fig3.suptitle(f"Error del modelo lineal frente a θ₀ (t = {t_inicial:.2f} s)")

# Subgráfico 1: error en posición horizontal x.
ax_e1 = plt.subplot(2, 2, 1)
ax_e1.plot(angulos_deg, errores_1[:, k_inicial, 0], "o-", markersize=3, label="T = 1,0·m·g")
ax_e1.plot(angulos_deg, errores_2[:, k_inicial, 0], "o-", markersize=3, label="T = 1,2·m·g")
ax_e1.set_title("Error en x")
ax_e1.set_xlabel("θ₀ [°]")
ax_e1.set_ylabel("|x − x_lin| [m]")
ax_e1.legend()
ax_e1.grid(True)

# Subgráfico 2: error en altura z.
ax_e2 = plt.subplot(2, 2, 2)
ax_e2.plot(angulos_deg, errores_1[:, k_inicial, 1], "o-", markersize=3, label="T = 1,0·m·g")
ax_e2.plot(angulos_deg, errores_2[:, k_inicial, 1], "o-", markersize=3, label="T = 1,2·m·g")
ax_e2.set_title("Error en z")
ax_e2.set_xlabel("θ₀ [°]")
ax_e2.set_ylabel("|z − z_lin| [m]")
ax_e2.legend()
ax_e2.grid(True)

# Subgráfico 3: error en velocidad horizontal ẋ.
ax_e3 = plt.subplot(2, 2, 3)
ax_e3.plot(angulos_deg, errores_1[:, k_inicial, 3], "o-", markersize=3, label="T = 1,0·m·g")
ax_e3.plot(angulos_deg, errores_2[:, k_inicial, 3], "o-", markersize=3, label="T = 1,2·m·g")
ax_e3.set_title("Error en ẋ")
ax_e3.set_xlabel("θ₀ [°]")
ax_e3.set_ylabel("|ẋ − ẋ_lin| [m/s]")
ax_e3.legend()
ax_e3.grid(True)

# Subgráfico 4: error en velocidad vertical ż.
ax_e4 = plt.subplot(2, 2, 4)
ax_e4.plot(angulos_deg, errores_1[:, k_inicial, 4], "o-", markersize=3, label="T = 1,0·m·g")
ax_e4.plot(angulos_deg, errores_2[:, k_inicial, 4], "o-", markersize=3, label="T = 1,2·m·g")
ax_e4.set_title("Error en ż")
ax_e4.set_xlabel("θ₀ [°]")
ax_e4.set_ylabel("|ż − ż_lin| [m/s]")
ax_e4.legend()
ax_e4.grid(True)

# Ajustar los espacios de las figuras.
fig1.tight_layout()
fig2.tight_layout()
fig3.tight_layout(rect=(0.0, 0.0, 1.0, 0.95))
plt.show()

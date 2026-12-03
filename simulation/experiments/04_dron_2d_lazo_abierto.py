"""Dron 2D en lazo abierto: hover, inclinación inicial, pulso de par y motores desequilibrados."""

import matplotlib.pyplot as plt
import numpy as np

from uav_sim.dynamics.drone_2d import Drone2D
from uav_sim.integrators.one_step import rk4_step
from uav_sim.simulacion import simular

# m: masa [kg], J: momento de inercia [kg·m²], r: distancia a cada hélice [m].
dron = Drone2D(m=1.0, J=0.01, r=0.1)
paso = 0.01  # calcular el estado cada 0,01 segundos
duracion = 3.0  # simular 3 segundos
numero_pasos = round(duracion / paso)

# Crear una sola figura para los cuatro experimentos: 3 filas (altura, trayectoria, θ) × 4 columnas.
plt.figure(figsize=(16, 9))

# EXPERIMENTO A: EMPUJE CONSTANTE / HOVER

estado_inicial = np.array([0.0, 5.0, 0.0, 0.0, 0.0, 0.0])

empuje = dron.m * dron.g
par = 0.0

# Repetir la fila [empuje, par] una vez por cada paso.
entradas = np.tile([empuje, par], (numero_pasos, 1))

tiempos, estados = simular(rk4_step, dron.f, estado_inicial, entradas, paso)

# Plotear la altura vs tiempo
alturas = estados[:, 1]
plt.subplot(3, 4, 1)  # 3 filas, 4 columnas, gráfico 1
plt.plot(tiempos, alturas)
plt.title("A · Hover: altura constante en 5 m")
plt.xlabel("Tiempo [s]")
plt.ylabel("Altura [m]")
plt.grid(True)

# Trayectoria del centro del dron en el plano x-z.
posx = estados[:, 0]
plt.subplot(3, 4, 5)  # 3 filas, 4 columnas, gráfico 5
plt.plot(posx, alturas, "o-")  # el marcador permite ver el punto fijo del hover
plt.xlabel("Posición x [m]")
plt.ylabel("Altura [m]")
plt.grid(True)

# Inclinación vs tiempo, en grados.
theta = estados[:, 2]
plt.subplot(3, 4, 9)  # 3 filas, 4 columnas, gráfico 9
plt.plot(tiempos, np.degrees(theta))
plt.xlabel("Tiempo [s]")
plt.ylabel("θ [°]")
plt.grid(True)

# EXPERIMENTO B: INCLINACIÓN INICIAL DE 5 GRADOS

estado_inicial = np.array([0.0, 5.0, np.radians(5), 0.0, 0.0, 0.0])

empuje = dron.m * dron.g
par = 0.0

# Repetir la fila [empuje, par] una vez por cada paso.
entradas = np.tile([empuje, par], (numero_pasos, 1))

tiempos, estados = simular(rk4_step, dron.f, estado_inicial, entradas, paso)

# Plotear la altura vs tiempo
alturas = estados[:, 1]
plt.subplot(3, 4, 2)  # 3 filas, 4 columnas, gráfico 2
plt.plot(tiempos, alturas)
plt.title("B · Inclinación inicial de 5°")
plt.xlabel("Tiempo [s]")
plt.ylabel("Altura [m]")
plt.grid(True)

# Trayectoria del centro del dron en el plano x-z.
posx = estados[:, 0]
plt.subplot(3, 4, 6)  # 3 filas, 4 columnas, gráfico 6
plt.plot(posx, alturas)
plt.xlabel("Posición x [m]")
plt.ylabel("Altura [m]")
plt.grid(True)

# Inclinación vs tiempo, en grados.
theta = estados[:, 2]
plt.subplot(3, 4, 10)  # 3 filas, 4 columnas, gráfico 10
plt.plot(tiempos, np.degrees(theta))
plt.xlabel("Tiempo [s]")
plt.ylabel("θ [°]")
plt.grid(True)

# EXPERIMENTO C: PULSO DE PAR DE 0,1 N·m DURANTE 0,1 SEGUNDOS

estado_inicial = np.array([0.0, 5.0, 0.0, 0.0, 0.0, 0.0])

empuje = dron.m * dron.g
par = 0.0
entradas = np.tile([empuje, par], (numero_pasos, 1))

entradas[: round(0.1 / paso), 1] = 0.1  # columna 1: par [N·m]; el resto queda a cero

tiempos, estados = simular(rk4_step, dron.f, estado_inicial, entradas, paso)

# Plotear la altura vs tiempo
alturas = estados[:, 1]
plt.subplot(3, 4, 3)  # 3 filas, 4 columnas, gráfico 3
plt.plot(tiempos, alturas)
plt.title("C · Pulso de par: 0,1 N·m durante 0,1 s")
plt.xlabel("Tiempo [s]")
plt.ylabel("Altura [m]")
plt.grid(True)

# Trayectoria del centro del dron en el plano x-z.
posx = estados[:, 0]
plt.subplot(3, 4, 7)  # 3 filas, 4 columnas, gráfico 7
plt.plot(posx, alturas)
plt.xlabel("Posición x [m]")
plt.ylabel("Altura [m]")
plt.grid(True)

# Inclinación vs tiempo, en grados.
theta = estados[:, 2]
plt.subplot(3, 4, 11)  # 3 filas, 4 columnas, gráfico 11
plt.plot(tiempos, np.degrees(theta))
plt.xlabel("Tiempo [s]")
plt.ylabel("θ [°]")
plt.grid(True)

# EXPERIMENTO D: MOTORES DESEQUILIBRADOS ALREDEDOR DEL HOVER (u1 > u2)

estado_inicial = np.array([0.0, 5.0, 0.0, 0.0, 0.0, 0.0])

delta = 0.01  # desequilibrio de empuje entre hélices [N]
u1 = dron.m * dron.g / 2 + delta  # hélice del lado +x, empuja un poco más [N]
u2 = dron.m * dron.g / 2 - delta  # hélice del lado −x, empuja un poco menos [N]
empuje, par = dron.mixer_inverso(u1, u2)  # T = u1 + u2 = m·g, τ = r·(u1 − u2)

entradas = np.tile([empuje, par], (numero_pasos, 1))

tiempos, estados = simular(rk4_step, dron.f, estado_inicial, entradas, paso)

# Plotear la altura vs tiempo
alturas = estados[:, 1]
plt.subplot(3, 4, 4)  # 3 filas, 4 columnas, gráfico 4
plt.plot(tiempos, alturas)
plt.title(f"D · Motores desequilibrados: u1 > u2 (δ = {delta} N)")
plt.xlabel("Tiempo [s]")
plt.ylabel("Altura [m]")
plt.grid(True)

# Trayectoria del centro del dron en el plano x-z.
posx = estados[:, 0]
plt.subplot(3, 4, 8)  # 3 filas, 4 columnas, gráfico 8
plt.plot(posx, alturas)
plt.xlabel("Posición x [m]")
plt.ylabel("Altura [m]")
plt.grid(True)

# Inclinación vs tiempo, en grados.
theta = estados[:, 2]
plt.subplot(3, 4, 12)  # 3 filas, 4 columnas, gráfico 12
plt.plot(tiempos, np.degrees(theta))
plt.xlabel("Tiempo [s]")
plt.ylabel("θ [°]")
plt.grid(True)

# Ajustar los espacios y mostrar la figura con los cuatro experimentos.
plt.tight_layout()
plt.show()

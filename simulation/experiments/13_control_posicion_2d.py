"""Experimento 13: control de posición en cascada (P posición → PI velocidad → PID actitud).

Un controlador por eje:
    Eje z (altura)   : PID de altura del 09 (feedforward m·g/cos θ) → T.
    Eje x (lateral)  : P de posición → v_ref → PI de velocidad → θ_ref → PID de actitud → τ.
Separación de escalas: posición ≈ 1 rad/s, velocidad ≈ 4 rad/s, actitud ≈ 20 rad/s.
Las consignas x_ref y z_ref se aplican desde el primer periodo de control.
Otros escenarios: cambia las variables de ESCENARIO y vuelve a ejecutar.
"""

import matplotlib.pyplot as plt
import numpy as np

from uav_sim.control.pid import Pid, PidAntiwindup
from uav_sim.dynamics.drone_2d import Drone2D
from uav_sim.integrators.one_step import rk4_step
from uav_sim.simulacion import simular_lazo_cerrado

# ESCENARIO (valor actual · prueba también)
x_objetivo = 10.0  # posición horizontal objetivo [m] · 5: tramo a v_max y luego frenada
z_objetivo = 7.0  # altura deseada [m]
x0 = np.array([0.0, 1.0, 0.0, 0.0, 0.0, 0.0])  # [x, z, θ, ẋ, ż, θ̇] · ẋ = −1: frenar
d_viento = 0.0  # aceleración del viento en x [m/s²] · 0: sin viento (θ = 0 en régimen)
m_real = 1  # masa del dron real [kg] (el controlador cree 1,0) · 1.0
J_real = 0.01  # inercia del dron real [kg·m²] (el controlador cree 0,01)
v_max = 4.0  # velocidad horizontal máxima [m/s]
theta_max = np.radians(20)  # límite de inclinación [rad] · 10°: acelera más despacio
h_control = 0.01  # periodo del controlador [s]
h_fisica = 0.001  # paso de la física [s]
duracion = 10.0  # [s]

dron = Drone2D(m=1.0, J=0.01, r=0.1)  # el que cree el controlador
dron_real = Drone2D(m=m_real, J=J_real, r=0.1)
numero_pasos = round(duracion / h_control)
T_max = 2 * dron.m * dron.g  # [N]
tau_max = dron.r * T_max / 2  # [N·m] un motor a tope y el otro apagado


def f_real(x, u):
    """Dinámica del dron real más el viento (una aceleración constante en x)."""
    return dron_real.f(x, u) + np.array([0.0, 0.0, 0.0, d_viento, 0.0, 0.0])


def control_altura(x, z_ref, pid_z, m, g):
    """Eje z: PID de altura con feedforward m·g/cos θ. Devuelve T."""
    _, z, theta, _, z_dot, _ = x
    u_ff = m * g / np.cos(theta)  # empuje que sostiene el peso inclinado
    return pid_z.actualizar(z_ref, z, z_dot, u_ff=u_ff)  # saturado a [0, T_max]


def control_lateral(x, x_ref, pid_x, pid_v, pid_th):
    """Eje x: cascada P de posición → PI de velocidad → PID de actitud. Devuelve τ."""
    x_pos, _, theta, x_dot, _, theta_dot = x
    v_ref = pid_x.actualizar(x_ref, x_pos, 0.0)  # lazo de posición, saturado a ±v_max
    theta_ref = -pid_v.actualizar(v_ref, x_dot, 0.0)  # lazo de velocidad (signo − por el −g)
    return pid_th.actualizar(theta_ref, theta, theta_dot)  # lazo de actitud, sigue a θ_ref


def control(x, z_ref, x_ref, pid_z, pid_x, pid_v, pid_th, m, g):
    """Junta los dos ejes en u = [T, τ] para el simulador."""
    T = control_altura(x, z_ref, pid_z, m, g)
    tau = control_lateral(x, x_ref, pid_x, pid_v, pid_th)
    return np.array([T, tau])


# Controladores
pid_z = PidAntiwindup(kp=20.0, ki=24.4, kd=6.9, h=h_control, u_min=0.0, u_max=T_max, tt=0.53)
pid_th = PidAntiwindup(
    kp=9.6, ki=80.0, kd=0.48, h=h_control, u_min=-tau_max, u_max=tau_max, tt=0.077
)
pid_v = PidAntiwindup(
    kp=0.57, ki=1.63, kd=0.0, h=h_control, u_min=-theta_max, u_max=theta_max, tt=0.57 / 1.63
)  # PI: Tt = Ti = Kp/Ki (√(Kd/Ki) daría 0)
pid_x = Pid(kp=1.0, ki=0.0, kd=0.0, h=h_control, u_min=-v_max, u_max=v_max)  # solo P

t, x, u = simular_lazo_cerrado(
    rk4_step,
    f_real,
    control,
    x0,
    numero_pasos,
    h_control,
    h_fisica=h_fisica,
    z_ref=z_objetivo,
    x_ref=x_objetivo,
    pid_z=pid_z,
    pid_x=pid_x,
    pid_v=pid_v,
    pid_th=pid_th,
    m=dron.m,
    g=dron.g,
)

plt.figure("Cascada de posición", figsize=(16, 10))

# Columna 1: eje x (posición, velocidad e inclinación que la produce)
plt.subplot(3, 3, 1)
plt.plot(t, x[:, 0], label="x")
plt.axhline(x_objetivo, color="gray", linestyle=":", label="x_ref")
plt.title("Posición horizontal")
plt.ylabel("x [m]")
plt.legend()
plt.grid(True)

plt.subplot(3, 3, 4)
plt.plot(t, x[:, 3], label="ẋ")
plt.axhline(v_max, color="red", linestyle=":", label="±v_max")
plt.axhline(-v_max, color="red", linestyle=":")
plt.title("Velocidad horizontal")
plt.ylabel("ẋ [m/s]")
plt.legend()
plt.grid(True)

plt.subplot(3, 3, 7)
plt.plot(t, np.degrees(x[:, 2]), label="θ")
plt.axhline(np.degrees(theta_max), color="red", linestyle=":", label="±θ_max")
plt.axhline(-np.degrees(theta_max), color="red", linestyle=":")
plt.title("Inclinación")
plt.xlabel("Tiempo [s]")
plt.ylabel("θ [°]")
plt.legend()
plt.grid(True)

# Columna 2: eje z (altura y empuje) y par de actitud
plt.subplot(3, 3, 2)
plt.plot(t, x[:, 1], label="z")
plt.axhline(z_objetivo, color="gray", linestyle=":", label="z_ref")
plt.title("Altura")
plt.ylabel("z [m]")
plt.legend()
plt.grid(True)

plt.subplot(3, 3, 5)
plt.plot(t[:-1], u[:, 0], label="T")
T_necesario = dron_real.m * dron_real.g / np.cos(x[:-1, 2])  # sostiene el peso inclinado
plt.plot(t[:-1], T_necesario, color="gray", linestyle=":", label="necesario: m·g/cos θ")
plt.axhline(T_max, color="red", linestyle=":", label="T_max")
plt.title("Empuje total")
plt.ylabel("T [N]")
plt.legend()
plt.grid(True)

plt.subplot(3, 3, 8)
plt.plot(t[:-1], u[:, 1], label="τ")
plt.axhline(tau_max, color="red", linestyle=":", label="±τ_max")
plt.axhline(-tau_max, color="red", linestyle=":")
plt.title("Par")
plt.xlabel("Tiempo [s]")
plt.ylabel("τ [N·m]")
plt.legend()
plt.grid(True)

# Columna 3: trayectoria con un punto cada 0,5 s (puntos más separados = va más rápido)
cada = round(0.5 / h_control)
plt.subplot(3, 3, (3, 9))
plt.plot(x[:, 0], x[:, 1], "o-", markevery=cada)
for k in range(0, len(t), cada):
    plt.annotate(f"{t[k]:.1f} s", (x[k, 0], x[k, 1]), textcoords="offset points", xytext=(0, 8))
plt.title("Trayectoria (vista lateral)")
plt.xlabel("x [m]")
plt.ylabel("z [m]")
plt.grid(True)

plt.tight_layout()
plt.show()

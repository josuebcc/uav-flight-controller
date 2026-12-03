"""Experimento 11: altura y actitud a la vez, PD frente a PID.

Escalón de altura (5 → 6 m) y de actitud (0 → 10°) al mismo tiempo:
    PD  : el del 06 (PD de altura con feedforward m·g + PD de actitud).
    PID : el PID de altura del 09 + el PID de actitud de tres polos, con anti-windup.
Al inclinarse, parte del empuje se va en horizontal: el dron baja y se desplaza en x.
Otros escenarios: cambia las variables de ESCENARIO y vuelve a ejecutar.
"""

import matplotlib.pyplot as plt
import numpy as np

from uav_sim.control.pd_altura_actitud_2d import control_pd_altura_actitud
from uav_sim.control.pid import PidAntiwindup
from uav_sim.dynamics.drone_2d import Drone2D
from uav_sim.integrators.one_step import rk4_step
from uav_sim.simulacion import simular_lazo_cerrado

# ESCENARIO (valor actual · prueba también)
z_ref = 6  # altura deseada [m] · 9: escalón grande, el empuje satura (windup)
theta_ref = np.radians(-15)  # inclinación deseada [rad] · 0: solo altura
x0 = np.array([0.0, 5.0, 0.0, 0.0, 0.0, 0.0])  # [x, z, θ, ẋ, ż, θ̇] · θ̇ = 1: golpe
tau_d = 0.0  # par de un motor débil [N·m] · 0.2: el controlador no lo conoce
m_real = 1.0  # masa del dron real [kg] (el controlador cree 1,0) · 1.2: 200 g de carga
J_real = 0.01  # inercia del dron real [kg·m²] (el controlador cree 0,01) · 0.015
h_control = 0.01  # periodo del controlador [s] · 0.05: el PID empieza a oscilar
h_fisica = 0.001  # paso de la física [s]
duracion = 4.0  # [s]

dron = Drone2D(m=1.0, J=0.01, r=0.1)  # el que cree el controlador
dron_real = Drone2D(m=m_real, J=J_real, r=0.1)
numero_pasos = round(duracion / h_control)
T_max = 2 * dron.m * dron.g  # [N]
tau_max = dron.r * T_max / 2  # [N·m] un motor a tope y el otro apagado


def control_pid(x, z_ref, theta_ref, pid_z, pid_th, m, g):
    """PID de altura (con feedforward m·g) y PID de actitud. Devuelve [T, τ]."""
    _, z, theta, _, z_dot, theta_dot = x
    T = pid_z.actualizar(z_ref, z, z_dot, u_ff=m * g)  # saturado a [0, T_max]
    tau = pid_th.actualizar(theta_ref, theta, theta_dot)  # saturado a ±τ_max
    return np.array([T, tau])


# PD (las ganancias del 06)
t_pd, x_pd, u_pd = simular_lazo_cerrado(
    rk4_step,
    lambda x, u: dron_real.f(x, u + np.array([0.0, tau_d])),  # dron real + par τ_d
    control_pd_altura_actitud,
    x0,
    numero_pasos,
    h_control,
    h_fisica=h_fisica,
    z_ref=z_ref,
    theta_ref=theta_ref,
    kp_z=8.41,
    kd_z=4.0,
    kp_th=4.0,
    kd_th=0.28,
    m=dron.m,
    g=dron.g,
    T_max=T_max,
)

# PID (altura: la del 09; actitud: tres polos). Tt = √(Kd/Ki)
pid_z = PidAntiwindup(kp=20.0, ki=24.4, kd=6.9, h=h_control, u_min=0.0, u_max=T_max, tt=0.53)
pid_th = PidAntiwindup(
    kp=9.6, ki=80.0, kd=0.48, h=h_control, u_min=-tau_max, u_max=tau_max, tt=0.077
)

t_pid, x_pid, u_pid = simular_lazo_cerrado(
    rk4_step,
    lambda x, u: dron_real.f(x, u + np.array([0.0, tau_d])),  # dron real + par τ_d
    control_pid,
    x0,
    numero_pasos,
    h_control,
    h_fisica=h_fisica,
    z_ref=z_ref,
    theta_ref=theta_ref,
    pid_z=pid_z,
    pid_th=pid_th,
    m=dron.m,
    g=dron.g,
)

plt.figure("Altura y actitud: PD frente a PID", figsize=(16, 8))

# Columna 1: lazo de altura (z y su mando T)
plt.subplot(2, 3, 1)
plt.plot(t_pd, x_pd[:, 1], label="PD")
plt.plot(t_pid, x_pid[:, 1], label="PID")
plt.axhline(z_ref, color="gray", linestyle=":", label="z_ref")
plt.title("Altura")
plt.xlabel("Tiempo [s]")
plt.ylabel("z [m]")
plt.legend()
plt.grid(True)

plt.subplot(2, 3, 4)
plt.plot(t_pd[:-1], u_pd[:, 0], label="PD")
plt.plot(t_pid[:-1], u_pid[:, 0], label="PID")
T_regimen = dron_real.m * dron_real.g / np.cos(theta_ref)  # sostiene el peso inclinado
plt.axhline(T_regimen, color="gray", linestyle=":", label="necesario: m·g/cos θ_ref")
plt.autoscale(False)  # T_max solo se ve si se llega a él (si no, aplastaría la escala)
plt.axhline(T_max, color="red", linestyle=":", label="T_max")
plt.title("Empuje total")
plt.xlabel("Tiempo [s]")
plt.ylabel("T [N]")
plt.legend()
plt.grid(True)

# Columna 2: lazo de actitud (θ y su mando τ)
plt.subplot(2, 3, 2)
plt.plot(t_pd, np.degrees(x_pd[:, 2]), label="PD")
plt.plot(t_pid, np.degrees(x_pid[:, 2]), label="PID")
plt.axhline(np.degrees(theta_ref), color="gray", linestyle=":", label="θ_ref")
plt.title("Inclinación")
plt.xlabel("Tiempo [s]")
plt.ylabel("θ [°]")
plt.legend()
plt.grid(True)

plt.subplot(2, 3, 5)
plt.plot(t_pd[:-1], u_pd[:, 1], label="PD")
plt.plot(t_pid[:-1], u_pid[:, 1], label="PID")
plt.axhline(-tau_d, color="gray", linestyle=":", label="necesario: −τ_d")
plt.axhline(tau_max, color="red", linestyle=":", label="±τ_max")
plt.axhline(-tau_max, color="red", linestyle=":")
plt.title("Par")
plt.xlabel("Tiempo [s]")
plt.ylabel("τ [N·m]")
plt.legend()
plt.grid(True)

# Columna 3: trayectoria con un punto cada 0,5 s (puntos más separados = va más rápido)
cada = round(0.5 / h_control)  # pasos de control entre marcas
plt.subplot(2, 3, (3, 6))
plt.plot(x_pd[:, 0], x_pd[:, 1], "o-", markevery=cada, label="PD")
plt.plot(x_pid[:, 0], x_pid[:, 1], "o-", markevery=cada, label="PID")
for k in range(0, len(t_pid), cada):  # el instante de cada marca, escrito encima
    punto = (x_pid[k, 0], x_pid[k, 1])
    plt.annotate(f"{t_pid[k]:.1f} s", punto, textcoords="offset points", xytext=(0, 8))
plt.title("Trayectoria (vista lateral)")
plt.xlabel("x [m]")
plt.ylabel("z [m]")
plt.legend()
plt.grid(True)

plt.tight_layout()

plt.show()

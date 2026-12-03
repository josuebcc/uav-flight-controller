"""Experimento 10: windup del PID de altura, sin y con anti-windup (back-calculation).

Escalón grande (4 m) para que el empuje se sature. Referencia: el mismo PID sin límite
de empuje, que es lo que haría si los motores pudieran dar todo lo que pide.
"""

import matplotlib.pyplot as plt
import numpy as np

from uav_sim.control.pid import Pid, PidAntiwindup
from uav_sim.dynamics.drone_2d import Drone2D
from uav_sim.integrators.one_step import rk4_step
from uav_sim.simulacion import simular_lazo_cerrado

dron = Drone2D(m=1.2, J=0.01, r=0.1)  # dron real: 1 kg + 200 g de carga
m_ctrl = 1.0  # masa que cree el controlador [kg]
h_control = 0.01  # periodo del controlador [s]
h_fisica = 0.001  # paso de la física [s]
duracion = 15.0  # [s]
numero_pasos = round(duracion / h_control)
T_max = 2 * dron.m * dron.g  # [N]

z_ref = 1.0  # escalón de 4 m: el PID pide más de T_max y se satura
estadoreposo = np.array([0.0, 7.0, 0.0, 0.0, 0.0, 0.0])


def control_pid_altura(x, z_ref, pid_z, m, g):
    """PID solo de altura (τ = 0). Devuelve [T, τ]."""
    _, z, _, _, z_dot, _ = x

    T = pid_z.actualizar(z_ref, z, z_dot, u_ff=m * g)  # feedforward + P + I + D, saturado

    return np.array([T, 0.0])


# --- Referencia: PID sin saturar (límites enormes: el motor da todo lo que pide,
# incluso empuje negativo; no es físico, es la respuesta lineal ideal)
pid_z_sin_saturar = Pid(kp=20.0, ki=24.4, kd=6.9, h=h_control, u_min=-1e6, u_max=1e6)

t_pid_sin_saturar, x_pid_sin_saturar, u_pid_sin_saturar = simular_lazo_cerrado(
    rk4_step,
    dron.f,
    control_pid_altura,
    estadoreposo,
    numero_pasos,
    h_control,
    h_fisica=h_fisica,
    z_ref=z_ref,
    pid_z=pid_z_sin_saturar,
    m=m_ctrl,
    g=dron.g,
)

# --- PID sin antiwindup
pid_z_sin_antiwindup = Pid(kp=20.0, ki=24.4, kd=6.9, h=h_control, u_min=0.0, u_max=T_max)

t_pid_sin_antiwindup, x_pid_sin_antiwindup, u_pid_sin_antiwindup = simular_lazo_cerrado(
    rk4_step,
    dron.f,
    control_pid_altura,
    estadoreposo,
    numero_pasos,
    h_control,
    h_fisica=h_fisica,
    z_ref=z_ref,
    pid_z=pid_z_sin_antiwindup,
    m=m_ctrl,
    g=dron.g,
)

# --- PID con antiwindup
pid_z_con_antiwindup = PidAntiwindup(
    kp=20.0, ki=24.4, kd=6.9, h=h_control, u_min=0.0, u_max=T_max, tt=np.sqrt(6.9 / 24.4)
)  # Tt = √(Kd/Ki) ≈ 0,53 s

t_pid_con_antiwindup, x_pid_con_antiwindup, u_pid_con_antiwindup = simular_lazo_cerrado(
    rk4_step,
    dron.f,
    control_pid_altura,
    estadoreposo,
    numero_pasos,
    h_control,
    h_fisica=h_fisica,
    z_ref=z_ref,
    pid_z=pid_z_con_antiwindup,
    m=m_ctrl,
    g=dron.g,
)

plt.figure(figsize=(12, 5))

# Gráfico 1: altura
plt.subplot(1, 2, 1)
plt.plot(t_pid_sin_saturar, x_pid_sin_saturar[:, 1], "--", color="gray", label="PID sin saturar")
plt.plot(t_pid_sin_antiwindup, x_pid_sin_antiwindup[:, 1], label="PID sin antiwindup")
plt.plot(t_pid_con_antiwindup, x_pid_con_antiwindup[:, 1], label="PID con antiwindup")
plt.axhline(z_ref, color="gray", linestyle=":", label="z_ref")
plt.title("Altura")
plt.xlabel("Tiempo [s]")
plt.ylabel("z [m]")
plt.legend()
plt.grid(True)

salto = z_ref - estadoreposo[1]
Mp_zpid_sin_saturar = 100 * (np.max(x_pid_sin_saturar[:, 1]) - z_ref) / salto
Mp_zpid_con_antiwindup = 100 * (np.max(x_pid_con_antiwindup[:, 1]) - z_ref) / salto
Mp_zpid_sin_antiwindup = 100 * (np.max(x_pid_sin_antiwindup[:, 1]) - z_ref) / salto
print(f"PID sin saturar:    overshoot = {Mp_zpid_sin_saturar:.1f} %")
print(f"PID con antiwindup: overshoot = {Mp_zpid_con_antiwindup:.1f} %")
print(f"PID sin antiwindup: overshoot = {Mp_zpid_sin_antiwindup:.1f} %")


# Gráfico 2: empuje
plt.subplot(1, 2, 2)
plt.plot(
    t_pid_sin_saturar[:-1], u_pid_sin_saturar[:, 0], "--", color="gray", label="PID sin saturar"
)
plt.plot(t_pid_sin_antiwindup[:-1], u_pid_sin_antiwindup[:, 0], label="PID sin antiwindup")
plt.plot(t_pid_con_antiwindup[:-1], u_pid_con_antiwindup[:, 0], label="PID con antiwindup")
plt.axhline(T_max, color="red", linestyle=":", label="T_max")
plt.title("Empuje T")
plt.xlabel("Tiempo [s]")
plt.ylabel("T [N]")
plt.legend()
plt.grid(True)

plt.tight_layout()
plt.show()

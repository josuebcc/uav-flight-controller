"""Experimento 09: PD frente a PID en altura con una carga que el controlador no conoce."""

import matplotlib.pyplot as plt
import numpy as np

from uav_sim.control.pd_altura_actitud_2d import control_pd_altura_actitud
from uav_sim.control.pid import Pid
from uav_sim.dynamics.drone_2d import Drone2D
from uav_sim.integrators.one_step import rk4_step
from uav_sim.simulacion import simular_lazo_cerrado

dron = Drone2D(m=1.2, J=0.01, r=0.1)  # dron real: 1 kg + 200 g de carga
m_ctrl = 1.0  # masa que cree el controlador [kg]
h_control = 0.01  # periodo del controlador [s]
h_fisica = 0.001  # paso de la física [s]
duracion = 8.0  # [s]
numero_pasos = round(duracion / h_control)
T_max = 2 * dron.m * dron.g  # [N]

z_ref = 5.5  # escalón de 0,5 m
estadoreposo = np.array([0.0, 5.0, 0.0, 0.0, 0.0, 0.0])


def control_pid_altura(x, z_ref, pid_z, m, g):

    # Aqui se pasa el feedforward porque se podría hacer que cambie.

    _, z, _, _, z_dot, _ = x

    T = pid_z.actualizar(z_ref, z, z_dot, u_ff=m * g)  # feedforward + P + I + D, saturado

    return np.array([T, 0.0])


# --- PD (el mismo del 06); actitud apagada: kp_th = kd_th = 0 → τ = 0 ---
t_pd, x_pd, u_pd = simular_lazo_cerrado(
    rk4_step,
    dron.f,
    control_pd_altura_actitud,
    estadoreposo,
    numero_pasos,
    h_control,
    h_fisica=h_fisica,
    z_ref=z_ref,
    theta_ref=0.0,
    kp_z=8.41,
    kd_z=4.0,
    kp_th=0.0,
    kd_th=0.0,
    m=m_ctrl,
    g=dron.g,
    T_max=T_max,
)

# --- PID (tres polos); las ganancias y T_max van dentro del objeto (tiene memoria) ---
pid_z = Pid(kp=20.0, ki=24.4, kd=6.9, h=h_control, u_min=0.0, u_max=T_max)

t_pid, x_pid, u_pid = simular_lazo_cerrado(
    rk4_step,
    dron.f,
    control_pid_altura,
    estadoreposo,
    numero_pasos,
    h_control,
    h_fisica=h_fisica,
    z_ref=z_ref,
    pid_z=pid_z,
    m=m_ctrl,
    g=dron.g,
)

plt.figure(figsize=(12, 5))

# Gráfico 1: altura
plt.subplot(1, 2, 1)
plt.plot(t_pd, x_pd[:, 1], label="PD")
plt.plot(t_pid, x_pid[:, 1], label="PID")
plt.axhline(z_ref, color="gray", linestyle=":", label="z_ref")
plt.title("Altura")
plt.xlabel("Tiempo [s]")
plt.ylabel("z [m]")
plt.legend()
plt.grid(True)

Mp_zpid = 100 * (np.max(x_pid[:, 1]) - z_ref) / (z_ref - estadoreposo[1])
print(f"PID: overshoot = {Mp_zpid:.1f} %")


# Gráfico 2: empuje
plt.subplot(1, 2, 2)
plt.plot(t_pd[:-1], u_pd[:, 0], label="PD")
plt.plot(t_pid[:-1], u_pid[:, 0], label="PID")
plt.axhline(dron.m * dron.g, color="gray", linestyle=":", label="m_real·g")
plt.axhline(m_ctrl * dron.g, color="black", linestyle=":", label="m_ctrl·g")
plt.title("Empuje T")
plt.xlabel("Tiempo [s]")
plt.ylabel("T [N]")
plt.legend()
plt.grid(True)

plt.tight_layout()
plt.show()

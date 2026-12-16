"""Experimento 01: escalón de θ_ref con el PID de partida a 920 DShot.

Se simula el mismo PID sobre las dos plantas:
- lineal   : PID → τ_ref → BalancinLineal              (modelo de diseño)
- no lineal: PID → τ_ref → mixer → [u₁, u₃] → Balancin
"""

import argparse

import matplotlib.pyplot as plt
import numpy as np

from balancin_sim.control import FiltroPasoBajo, Pid, mixer
from balancin_sim.dynamics import Balancin, BalancinLineal
from balancin_sim.integrators.one_step import rk4_step
from balancin_sim.simulacion import simular_lazo_cerrado

# ---------------------------------------------------------------- Ensayo
H_CONTROL = 1e-3   # periodo del controlador [s]
H_FISICA = 1e-4    # paso del integrador [s]
T_FINAL = 10.0     # duración de la simulación [s]

# ---------------------------------------------------------------- Plantas
nominal = Balancin()
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--inercia", type=float, default=nominal.inercia, help="I [kg·m²]")
parser.add_argument("--b", type=float, default=nominal.b, help="rozamiento [N·m·s/rad]")
parser.add_argument("--mgd", type=float, default=nominal.mgd, help="rigidez gravitatoria [N·m]")
args = parser.parse_args()
parametros = dict(inercia=args.inercia, b=args.b, mgd=args.mgd)
planta_real = Balancin(**parametros)
planta_lineal = BalancinLineal(**parametros)

# ---------------------------------------------------------------- PID del firmware
KP, KI, KD, BETA = 0.1907, 0.1418, 0.0333, 0.354
DU_MAX = 120       # margen de DShot alrededor de u₀
F_C = 15.0         # frecuencia de corte del filtro de θ̇ [Hz]
ORDEN_FILTRO = 2   # orden del filtro paso bajo de θ̇ (1 o 2: Butterworth)

r, K_u = planta_real.r, planta_real.K_u
TAU_MAX = 2 * r * K_u * DU_MAX  # saturación del par [N·m]

tt = np.sqrt(KD / KI)  # tiempo de tracking del anti-windup [s]
print(f"Kp = {KP:.4f}   Ki = {KI:.4f}   Kd = {KD:.4f}   Tt = {tt:.2f} s")


def control(x, referencias, pid, filtro):
    """Par pedido por el PID para la referencia de este periodo [N·m]."""
    theta, theta_punto = x[:2]
    theta_punto_f = filtro.actualizar(theta_punto)
    return pid.actualizar(next(referencias), theta, theta_punto_f)


def control_motores(x, referencias, pid, filtro):
    """Consignas DShot de los motores para el par pedido por el PID."""
    return mixer(control(x, referencias, pid, filtro), u0=planta_real.u0, r=r, K_u=K_u)


# ---------------------------------------------------------------- Simulaciones
numero_pasos = round(T_FINAL / H_CONTROL)
t_control = np.arange(numero_pasos) * H_CONTROL
referencias = np.where(t_control >= 1.0, np.deg2rad(5), 0.0)

t, x_lineal, tau_lineal = simular_lazo_cerrado(
    rk4_step,
    planta_lineal.f,
    control,
    [0, 0, 0],  # θ, θ̇, τ
    numero_pasos,
    H_CONTROL,
    h_fisica=H_FISICA,
    referencias=iter(referencias),
    pid=Pid(KP, KI, KD, H_CONTROL, -TAU_MAX, TAU_MAX, beta=BETA, tt=tt),
    filtro=FiltroPasoBajo(F_C, H_CONTROL, orden=ORDEN_FILTRO),
)
_, x_real, u_real = simular_lazo_cerrado(
    rk4_step,
    planta_real.f,
    control_motores,
    [0, 0, planta_real.T0, planta_real.T0],  # θ, θ̇, T₁, T₃ (motores en u₀)
    numero_pasos,
    H_CONTROL,
    h_fisica=H_FISICA,
    referencias=iter(referencias),
    pid=Pid(KP, KI, KD, H_CONTROL, -TAU_MAX, TAU_MAX, beta=BETA, tt=tt),
    filtro=FiltroPasoBajo(F_C, H_CONTROL, orden=ORDEN_FILTRO),
)

# Cada entrada corresponde al estado al principio de su periodo de control.
t_control = t[:-1]
tau_real = (u_real[:, 1] - u_real[:, 0]) * r * K_u  # par pedido, deshaciendo el mixer

# ---------------------------------------------------------------- Figuras
fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)

ax[0].plot(t_control, np.rad2deg(referencias), "k--", label="θ_ref")
ax[0].plot(t_control, np.rad2deg(x_lineal[:-1, 0]), label="lineal")
ax[0].plot(t_control, np.rad2deg(x_real[:-1, 0]), "--", label="no lineal")
ax[0].set_ylabel("θ [°]")
ax[0].legend()
ax[0].grid(True, alpha=0.3)

ax[1].plot(t_control, tau_lineal * 1e3, label="lineal")
ax[1].plot(t_control, tau_real * 1e3, "--", label="no lineal")
ax[1].set_ylabel("τ_ref [mN·m]")
ax[1].legend()
ax[1].grid(True, alpha=0.3)

ax[2].plot(t_control, u_real[:, 0], label="u₁ (M1)")
ax[2].plot(t_control, u_real[:, 1], label="u₃ (M3)")
ax[2].set_ylabel("consigna [DShot]")
ax[2].set_xlabel("t [s]")
ax[2].legend()
ax[2].grid(True, alpha=0.3)

fig.tight_layout()
plt.show()

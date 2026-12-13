"""Experimento 01: escalón de θ_ref con el PID diseñado por asignación de polos.

Se simula el mismo PID sobre las dos plantas:
- lineal   : PID → τ_ref → BalancinLineal              (modelo de diseño)
- real     : PID → τ_ref → mixer → [u₁, u₂] → Balancin (planta no lineal con los dos motores)

Diseño (cuaderno I6): se iguala el polinomio característico del lazo cerrado, despreciando
el motor, a (s + α·ωn)(s² + 2ζ·ωn·s + ωn²).
"""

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
planta_real = Balancin()
planta_lineal = BalancinLineal()

# ---------------------------------------------------------------- Diseño del PID
ZETA = 0.707        # damping ratio del lazo cerrado
ALPHA = 1.0       # tercer polo
WN = 5.0           # frecuencia natural [rad/s]
BETA = 0.5         # setpoint weighting de la P
DU_MAX = 120       # margen de DShot alrededor de u₀
F_C = 15.0         # frecuencia de corte del filtro de θ̇ [Hz]

Inercia, b_roz_eje, mgd = planta_real.inercia, planta_real.b, planta_real.mgd
r, K_u = planta_real.r, planta_real.K_u
TAU_MAX = 2 * r * K_u * DU_MAX  # saturación del par [N·m]

kp = (1 + 2 * ZETA * ALPHA) * Inercia * WN**2 + mgd
ki = ALPHA * Inercia * WN**3
kd = (2 * ZETA + ALPHA) * Inercia * WN - b_roz_eje
tt = np.sqrt(kd / ki)  # tiempo de tracking del anti-windup [s]
print(f"Kp = {kp:.4f}   Ki = {ki:.4f}   Kd = {kd:.4f}   Tt = {tt:.2f} s")


def control(x, referencias, pid, filtro):
    """Par pedido por el PID para la referencia de este periodo [N·m]."""
    theta, theta_punto = x[:2]
    theta_punto_f = filtro.actualizar(theta_punto)
    return pid.actualizar(next(referencias), theta, theta_punto_f)


def control_motores(x, referencias, pid, filtro):
    """Consignas DShot de los motores para el par pedido por el PID."""
    return mixer(control(x, referencias, pid, filtro))


# ---------------------------------------------------------------- Simulaciones
numero_pasos = round(T_FINAL / H_CONTROL)

#FUNCIÓN DE EXCITACIÓN
def referencia(t):
    """θ_ref [rad] en el instante t [s]. """
    return np.deg2rad(15) * np.cos(2 * np.pi * 1.5 * t)

numero_pasos = round(T_FINAL / H_CONTROL)
t_control = np.arange(numero_pasos) * H_CONTROL
referencias = np.array([referencia(tk) for tk in t_control])  # una por periodo de control

t, x_lineal, tau_lineal = simular_lazo_cerrado(
    rk4_step,
    planta_lineal.f,
    control,
    [0, 0, 0],  # θ, θ̇, τ
    numero_pasos,
    H_CONTROL,
    h_fisica=H_FISICA,
    referencias=iter(referencias),
    pid=Pid(kp, ki, kd, H_CONTROL, -TAU_MAX, TAU_MAX, beta=BETA, tt=tt),
    filtro=FiltroPasoBajo(F_C, H_CONTROL),
)
_, x_real, u_real = simular_lazo_cerrado(
    rk4_step,
    planta_real.f,
    control_motores,
    [0, 0, planta_real.T0, planta_real.T0],  # θ, θ̇, T₁, T₂ (motores en u₀)
    numero_pasos,
    H_CONTROL,
    h_fisica=H_FISICA,
    referencias=iter(referencias),
    pid=Pid(kp, ki, kd, H_CONTROL, -TAU_MAX, TAU_MAX, beta=BETA, tt=tt),
    filtro=FiltroPasoBajo(F_C, H_CONTROL),
)

# Cada entrada corresponde al estado al principio de su periodo de control.
t_control = t[:-1]
tau_real = (u_real[:, 0] - u_real[:, 1]) * r * K_u  # par pedido, deshaciendo el mixer

# ---------------------------------------------------------------- Figuras
fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)

ax[0].plot(t_control, np.rad2deg(referencias), "k--", label="θ_ref")
ax[0].plot(t_control, np.rad2deg(x_lineal[:-1, 0]), label="lineal")
ax[0].plot(t_control, np.rad2deg(x_real[:-1, 0]), "--", label="real")
ax[0].set_ylabel("θ [°]")
ax[0].legend()
ax[0].grid(True, alpha=0.3)

ax[1].plot(t_control, tau_lineal * 1e3, label="lineal")
ax[1].plot(t_control, tau_real * 1e3, "--", label="real")
ax[1].set_ylabel("τ_ref [mN·m]")
ax[1].legend()
ax[1].grid(True, alpha=0.3)

ax[2].plot(t_control, u_real[:, 0], label="u₁ (M1)")
ax[2].plot(t_control, u_real[:, 1], label="u₂ (M3)")
ax[2].set_ylabel("consigna [DShot]")
ax[2].set_xlabel("t [s]")
ax[2].legend()
ax[2].grid(True, alpha=0.3)

fig.tight_layout()
plt.show()

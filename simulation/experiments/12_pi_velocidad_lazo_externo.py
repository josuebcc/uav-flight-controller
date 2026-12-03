"""Experimento 12: control de velocidad horizontal en cascada (PI de velocidad → PID de actitud).

Un controlador por eje:
    Eje z (altura)   : PID de altura del 09 → T.
    Eje x (lateral)  : PI de velocidad → θ_ref → PID de actitud de la I4 → τ.
Las consignas de altura z_ref y de velocidad horizontal v_ref se aplican desde el
primer periodo de control. La pérdida de empuje vertical al inclinarse la compensa
el feedforward m·g/cos θ.
Otros escenarios: cambia las variables de ESCENARIO y vuelve a ejecutar.
"""

import matplotlib.pyplot as plt
import numpy as np

from uav_sim.control.pid import PidAntiwindup
from uav_sim.dynamics.drone_2d import Drone2D
from uav_sim.integrators.one_step import rk4_step
from uav_sim.simulacion import simular_lazo_cerrado

# ESCENARIO (valor actual · prueba también)
v_objetivo = 1.0  # velocidad horizontal final deseada [m/s] · 3: θ_ref se satura más tiempo
z_objetivo = 1.0  # altura final deseada [m]
x0 = np.array([0.0, 5.0, 0.0, 0.0, 0.0, 0.0])  # [x, z, θ, ẋ, ż, θ̇] · ẋ = −1: frenar
d_viento = 2  # aceleración del viento en x [m/s²] · 0.5: la integral la compensa
m_real = 1.5  # masa del dron real [kg]
J_real = 0.01  # inercia del dron real [kg·m²]
theta_max = np.radians(20)  # límite de inclinación [rad] · 10°: acelera más despacio
h_control = 0.01  # periodo del controlador [s]
h_fisica = 0.001  # paso de la física [s]
duracion = 6.0  # [s]

dron = Drone2D(m=1.0, J=0.01, r=0.1)  # el que cree el controlador
dron_real = Drone2D(m=m_real, J=J_real, r=0.1)
numero_pasos = round(duracion / h_control)
T_max = 2 * dron.m * dron.g  # [N]
tau_max = 3 * dron.r * T_max / 2  # [N·m]

# Ganancias del PI de velocidad: ω_v = 4 rad/s (5 veces más lento que la actitud), ζ = 0,7
zeta_v, w_v = 0.7, 4.0
kp_v = 2 * zeta_v * w_v / dron.g  # ≈ 0,57 rad/(m/s)
ki_v = w_v**2 / dron.g  # ≈ 1,63 rad/m


def f_real(x, u):
    """Dinámica del dron real más el viento (una aceleración constante en x)."""
    return dron_real.f(x, u) + np.array([0.0, 0.0, 0.0, d_viento, 0.0, 0.0])


def control_altura(x, z_ref, pid_z, m, g):
    """Eje z: PID de altura con feedforward m·g/cos θ. Devuelve T."""
    _, z, theta, _, z_dot, _ = x
    u_ff = m * g / np.cos(theta)
    return pid_z.actualizar(z_ref, z, z_dot, u_ff=u_ff)  # saturado a [0, T_max]


def control_lateral(x, v_ref, pid_v, pid_th):
    """Eje x: cascada PI de velocidad → PID de actitud. Devuelve τ."""
    _, _, theta, x_dot, _, theta_dot = x
    theta_ref = -pid_v.actualizar(v_ref, x_dot, 0.0)  # lazo exterior (signo − por el −g)
    return pid_th.actualizar(theta_ref, theta, theta_dot)  # lazo interior, sigue a θ_ref


def control(x, z_ref, v_ref, pid_z, pid_v, pid_th, m, g):
    """Junta los dos ejes en u = [T, τ] para el simulador."""
    T = control_altura(x, z_ref, pid_z, m, g)
    tau = control_lateral(x, v_ref, pid_v, pid_th)
    return np.array([T, tau])


# Controladores (con anti-windup)
pid_z = PidAntiwindup(kp=20.0, ki=24.4, kd=6.9, h=h_control, u_min=0.0, u_max=T_max, tt=0.53)
pid_th = PidAntiwindup(
    kp=9.6, ki=80.0, kd=0.48, h=h_control, u_min=-tau_max, u_max=tau_max, tt=0.077
)
pid_v = PidAntiwindup(
    kp=kp_v, ki=ki_v, kd=0.0, h=h_control, u_min=-theta_max, u_max=theta_max, tt=kp_v / ki_v
)  # PI: Tt = Ti = Kp/Ki (√(Kd/Ki) daría 0)

t, x, u = simular_lazo_cerrado(
    rk4_step,
    f_real,
    control,
    x0,
    numero_pasos,
    h_control,
    h_fisica=h_fisica,
    z_ref=z_objetivo,
    v_ref=v_objetivo,
    pid_z=pid_z,
    pid_v=pid_v,
    pid_th=pid_th,
    m=dron.m,
    g=dron.g,
)

theta_regimen = d_viento / dron.g  # en régimen: −g·θ + d = 0
print(f"v final : {x[-1, 3]:.3f} m/s (objetivo: {v_objetivo:.3f} m/s)")
print(f"θ final : {np.degrees(x[-1, 2]):.2f}°  (predicho d/g = {np.degrees(theta_regimen):.2f}°)")
print(f"z mínima: {x[:, 1].min():.3f} m · z final: {x[-1, 1]:.3f} m (objetivo: {z_objetivo:.3f} m)")
sentido_z = 1.0 if z_objetivo >= x0[1] else -1.0
sobreimpulso_z = max(0.0, np.max(sentido_z * (x[:, 1] - z_objetivo)))
print(f"Sobreimpulso de altura: {100 * sobreimpulso_z:.1f} cm")

plt.figure("Cascada de velocidad", figsize=(16, 8))

# Columna 1: eje x (velocidad y la inclinación que la produce)
plt.subplot(2, 3, 1)
plt.plot(t, x[:, 3], label="ẋ")
plt.axhline(v_objetivo, color="gray", linestyle=":", label="v_ref")
plt.title("Velocidad horizontal")
plt.xlabel("Tiempo [s]")
plt.ylabel("ẋ [m/s]")
plt.legend()
plt.grid(True)

plt.subplot(2, 3, 4)
plt.plot(t, np.degrees(x[:, 2]), label="θ")
plt.axhline(np.degrees(theta_max), color="red", linestyle=":", label="±θ_max")
plt.axhline(-np.degrees(theta_max), color="red", linestyle=":")
plt.axhline(np.degrees(theta_regimen), color="gray", linestyle=":", label="régimen: d/g")
plt.title("Inclinación")
plt.xlabel("Tiempo [s]")
plt.ylabel("θ [°]")
plt.legend()
plt.grid(True)

# Columna 2: eje z (altura y empuje)
plt.subplot(2, 3, 2)
plt.plot(t, x[:, 1], label="z")
plt.axhline(z_objetivo, color="gray", linestyle=":", label="z_ref")
plt.title("Altura")
plt.xlabel("Tiempo [s]")
plt.ylabel("z [m]")
plt.legend()
plt.grid(True)

plt.subplot(2, 3, 5)
plt.plot(t[:-1], u[:, 0], label="T")
T_necesario = dron_real.m * dron_real.g / np.cos(x[:-1, 2])  # sostiene el peso inclinado
plt.plot(t[:-1], T_necesario, color="gray", linestyle=":", label="necesario: m·g/cos θ")
plt.title("Empuje total")
plt.xlabel("Tiempo [s]")
plt.ylabel("T [N]")
plt.legend()
plt.grid(True)

# Columna 3: trayectoria con un punto cada 0,5 s (puntos más separados = va más rápido)
cada = round(0.5 / h_control)
plt.subplot(2, 3, (3, 6))
plt.plot(x[:, 0], x[:, 1], "o-", markevery=cada)
for k in range(0, len(t), cada):
    plt.annotate(f"{t[k]:.1f} s", (x[k, 0], x[k, 1]), textcoords="offset points", xytext=(0, 8))
plt.title("Trayectoria (vista lateral)")
plt.xlabel("x [m]")
plt.ylabel("z [m]")
plt.grid(True)

plt.tight_layout()
plt.show()

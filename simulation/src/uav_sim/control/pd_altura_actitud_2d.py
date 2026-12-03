"""PD de altura y PD de actitud para el dron plano (lazos independientes).

Altura:  T = m·g + Kp_z·(z_ref − z) − Kd_z·ż     (feedforward del peso + PD)
Actitud: τ = Kp_θ·(θ_ref − θ) − Kd_θ·θ̇           (PD)

Derivative on measurement (−Kd·ż, −Kd·θ̇): un escalón en la referencia no
produce derivative kick.
Ganancias por asignación de polos (cuaderno, sección 15):
    Kp_z = m·ω₀²,   Kd_z = 2·ζ·ω₀·m
    Kp_θ = J·ωθ²,   Kd_θ = 2·ζθ·ωθ·J
El lazo lateral (x → θ_ref) es el exterior de la cascada y va aparte (I5).
"""

import numpy as np


def control_pd_altura_actitud(x, z_ref, theta_ref, kp_z, kd_z, kp_th, kd_th, m, g, T_max):
    """Ley de control PD de altura y de actitud.

    x            : estado [x, z, θ, ẋ, ż, θ̇]
    z_ref        : altura deseada [m]
    theta_ref    : inclinación deseada [rad]
    kp_z, kd_z   : ganancias del PD de altura
    kp_th, kd_th : ganancias del PD de actitud
    m, g         : masa y gravedad que CREE el controlador (pueden diferir del dron real)
    T_max        : empuje máximo de los motores [N]
    Devuelve u = [T, τ], con T limitado a [0, T_max].
    """
    _, z, theta, _, z_dot, theta_dot = x

    T = m * g + kp_z * (z_ref - z) - kd_z * z_dot  # feedforward + P + D
    T = np.clip(T, 0.0, T_max)  # los motores no empujan hacia abajo ni más de T_max

    tau = kp_th * (theta_ref - theta) - kd_th * theta_dot  # P + D

    return np.array([T, tau])

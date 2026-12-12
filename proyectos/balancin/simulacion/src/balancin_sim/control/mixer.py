"""Mezclador del balancín: pasa del par pedido a las consignas DShot de los motores.

    u₁ = u₀ + τ_ref / (2·r·K_u)     (M1)
    u₂ = u₀ − τ_ref / (2·r·K_u)     (M3)

Reparte el par a partes iguales entre los dos motores, sin cambiar el empuje total.
"""

import numpy as np


def mixer(tau_ref, u0=920, r=0.175, K_u=4.88e-3):
    """Devuelve [u₁, u₂] en DShot para un par pedido tau_ref [N·m].

    u0  : consigna del punto de trabajo [DShot]
    r   : distancia del eje a cada motor [m]
    K_u : pendiente del empuje alrededor de u₀ [N/DShot]
    """
    return np.array([u0 + tau_ref / (2 * r * K_u), u0 - tau_ref / (2 * r * K_u)])

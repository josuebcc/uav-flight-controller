"""Modelo del balancín con un grado de libertad y dinámica de los motores.

Estado x = [θ, θ̇, T₁, T₂] en rad, rad/s y N, con θ > 0 cuando sube M1.
Entrada u = [u₁, u₂], consignas DShot de los motores M1 y M3.

    I·θ̈ = r·(T₁ − T₂) − b·θ̇ − m·g·d·sin θ
    τ_m·Ṫᵢ = T_ss(uᵢ) − Tᵢ, con T_ss(u) = T₀ + K_u·(u − u₀)
"""

import numpy as np


class Balancin:
    """Balancín con sus parámetros mecánicos y los de sus dos motores iguales."""

    def __init__(
        self,
        inercia=5.74748576e-3,
        b=34.28894456e-3,
        mgd=0.03428044393,
        r=0.175,
        tau_m=0.048,
        u0=920,
        T0=2.49,
        K_u=4.88e-3,
    ):
        # I [kg·m²], b [N·m·s/rad] y mgd [N·m]: ajuste original con bode_balancin.py
        # sobre 2026-12-11_16-37-52_barrido.csv. El Bode usa −mgd en el denominador;
        # esta ecuación usa mgd como coeficiente del par restaurador −mgd·sin θ.
        self.inercia = inercia
        self.b = b
        self.mgd = mgd
        self.r = r  # [m], brazo de cada motor del balancín
        # Anexo C de la memoria: constante de tiempo [s] y linealización del empuje.
        self.tau_m = tau_m
        self.u0 = u0  # [DShot], punto de trabajo
        self.T0 = T0  # [N], empuje en el punto de trabajo
        self.K_u = K_u  # [N/DShot], pendiente cerca del punto de trabajo

    def empuje_estacionario(self, u):
        """Empuje estacionario en N para una o varias consignas DShot."""
        u = np.clip(u, 48, 2047)
        return np.maximum(0.0, self.T0 + self.K_u * (u - self.u0))

    def f(self, x, u):
        """Devuelve [θ̇, θ̈, Ṫ₁, Ṫ₂] para el estado y la entrada del paso."""
        theta, theta_punto, T1, T2 = x
        T1_ss, T2_ss = self.empuje_estacionario(u)
        par = self.r * (T1 - T2) - self.b * theta_punto - self.mgd * np.sin(theta)
        return np.array(
            [
                theta_punto,
                par / self.inercia,
                (T1_ss - T1) / self.tau_m,
                (T2_ss - T2) / self.tau_m,
            ]
        )

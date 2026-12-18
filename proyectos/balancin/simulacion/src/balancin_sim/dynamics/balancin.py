"""Modelo del balancín: barra de un grado de libertad con dos motores.

Estado   x = [θ, θ̇, T₁, T₃]   ángulo [rad], velocidad angular [rad/s], empujes [N]
Entrada  u = [u₁, u₃]         consignas DShot de los motores M1 y M3
θ > 0 cuando baja el lado de M1 (derecha), como en el firmware.

Barra (d positivo con el CM por debajo del eje y centrado lateralmente):
    I·θ̈ = r·(T₃ − T₁) − b·θ̇ − m·g·d·sin θ

Cada motor, de primer orden:
    τ_m·Ṫᵢ = T_ss(uᵢ) − Tᵢ,   con T_ss(u) = T₀ + K_u·(u − u₀)
"""

import numpy as np


class Balancin:
    """Balancín con dos motores iguales."""

    def __init__(
        self,
        inercia=8.74e-3,   # I   [kg·m²]     PROVISIONAL: falta medir
        b=0.0283,          # b   [N·m·s/rad] PROVISIONAL
        mgd=0.0326,        # mgd [N·m]       magnitud provisional; d > 0 bajo el eje
        r=0.175,           # r   [m]         distancia del eje a cada motor
        tau_m=0.048,       # τ_m [s]         constante de tiempo de los motores (medida)
        u0=920,            # u₀  [DShot]     consigna del punto de trabajo
        T0=2.49,           # T₀  [N]         empuje de cada motor en u₀ (medido)
        K_u=4.88e-3,       # K_u [N/DShot]   pendiente del empuje alrededor de u₀ (medida)
        *,
        par_seco=0.0,      # τ_c [N·m]       rozamiento seco en movimiento
    ):
        self.inercia = inercia
        self.b = b
        self.mgd = mgd
        self.r = r
        self.tau_m = tau_m
        self.u0 = u0
        self.T0 = T0
        self.K_u = K_u
        self.par_seco = par_seco

    def empuje_estacionario(self, u):
        """Empuje [N] al que tiende cada motor con la consigna u (uno o varios)."""
        u = np.asarray(u)
        T_ss = self.T0 + self.K_u * (np.clip(u, 48, 2047) - self.u0)
        return np.where(u > 0, np.maximum(0.0, T_ss), 0.0)

    def f(self, x, u):
        """Derivadas del estado: devuelve [θ̇, θ̈, Ṫ₁, Ṫ₃]."""
        theta, theta_punto, T1, T3 = x
        T1_ss, T3_ss = self.empuje_estacionario(u)

        # Suma de pares sobre la barra
        par_motores = self.r * (T3 - T1)
        # Aproxima el signo de la velocidad con una transición suave cerca de cero.
        par_rozamiento = -self.b * theta_punto - self.par_seco * np.tanh(theta_punto / 0.005)
        par_gravedad = -self.mgd * np.sin(theta)
        par = par_motores + par_rozamiento + par_gravedad

        return np.array(
            [
                theta_punto,                   # θ̇
                par / self.inercia,            # θ̈ = Σpares / I
                (T1_ss - T1) / self.tau_m,     # Ṫ₁: motor 1 de primer orden
                (T3_ss - T3) / self.tau_m,     # Ṫ₃: motor M3 de primer orden
            ]
        )


class BalancinLineal:
    """Balancín linealizado con el par de los motores como estado (modelo de diseño).

    Estado   x = [θ, θ̇, τ]   ángulo [rad], velocidad angular [rad/s], par de los motores [N·m]
    Entrada  u = τ_ref       par pedido por el controlador [N·m]

        ẋ = A·x + B·u

            ⎡   0       1       0    ⎤        ⎡   0   ⎤
        A = ⎢−mgd/I   −b/I     1/I   ⎥    B = ⎢   0   ⎥
            ⎣   0       0    −1/τ_m  ⎦        ⎣ 1/τ_m ⎦

    Hipótesis: θ pequeño (sin θ ≈ θ), motores iguales y sin saturación.
    """

    def __init__(
        self,
        inercia=8.74e-3,   # I   [kg·m²]     PROVISIONAL: falta medir
        b=0.0283,          # b   [N·m·s/rad] PROVISIONAL: falta medir
        mgd=0.0326,        # mgd [N·m]       magnitud provisional; d > 0 bajo el eje
        tau_m=0.048,       # τ_m [s]         constante de tiempo de los motores (medida)
    ):
        self.inercia = inercia
        self.b = b
        self.mgd = mgd
        self.tau_m = tau_m

        self.A = np.array(
            [
                [0.0, 1.0, 0.0],
                [-mgd / inercia, -b / inercia, 1.0 / inercia],
                [0.0, 0.0, -1.0 / tau_m],
            ]
        )
        self.B = np.array([0.0, 0.0, 1.0 / tau_m])

    def f(self, x, u):
        """Derivadas del estado: devuelve [θ̇, θ̈, τ̇] = A·x + B·u."""
        return self.A @ x + self.B * u

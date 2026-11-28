"""Modelo del dron plano (planar quadrotor): se mueve en el plano vertical x–z.

Un cuadricóptero visto de lado y restringido a ese plano: las dos hélices de
cada lado se agrupan en una y todo el dron es un único cuerpo rígido.
3 grados de libertad (x, z, θ) y 2 entradas (T, τ): es infraactuado.

Estado x = [x, z, θ, ẋ, ż, θ̇]:
    x, z : posición horizontal y vertical del centro de masas [m] (z positiva hacia arriba)
    θ    : inclinación [rad]
    ẋ, ż : velocidades [m/s]
    θ̇    : velocidad angular [rad/s]
Entrada u = [T, τ]:
    T : empuje total [N]
    τ : par respecto al centro de masas [N·m]

Ecuaciones (Newton–Euler, cuaderno):
    m·ẍ = −T·sin θ
    m·z̈ =  T·cos θ − m·g
    J·θ̈ =  τ

Equilibrio (hover): θ = 0, velocidades nulas, T = m·g, τ = 0.

Convenios:
    - θ > 0 lleva el empuje hacia −x.
    - u₁ es la hélice del lado +x; T = u₁ + u₂, τ = r·(u₁ − u₂).
    - Notación: en el código z y J; en el cuaderno (T6) y e I.

Hipótesis (cuaderno, sección 4.1):
    - Empuje instantáneo en los motores (sin dinámica del motor).
    - Sin efectos aerodinámicos (ni drag, ni viento, ni efecto suelo).
    - Empuje perpendicular al cuerpo: gira con el dron.
    - Gravedad constante.
    - Centro de masas en el centro geométrico.
"""

import numpy as np


class Drone2D:
    """Dron plano con sus parámetros físicos."""

    def __init__(self, m, J, r, g=9.81):
        """
        m : masa [kg]
        J : momento de inercia [kg·m²]
        r : distancia de cada hélice al centro de masas [m]
        g : gravedad [m/s²]
        """
        self.m = m
        self.J = J
        self.r = r
        self.g = g

    def f(self, x, u):
        """Derivadas del estado: ẋ = f(x, u).

        x : estado [x, z, θ, ẋ, ż, θ̇]
        u : entrada [T, τ], constante durante el paso (ZOH)
        Devuelve un array de 6 componentes.
        """
        # Desempaquetar x y u
        x, z, theta, x_dot, z_dot, theta_dot = x
        T, tau = u
        # Calcular las tres aceleraciones
        x_ddot = -T * np.sin(theta) / self.m
        z_ddot = T * np.cos(theta) / self.m - self.g
        theta_ddot = tau / self.J

        # Devolver np.array([...]) en el mismo orden que el estado
        return np.array([x_dot, z_dot, theta_dot, x_ddot, z_ddot, theta_ddot])

    def h(self, x, u=None):
        """Salida del sistema: y = h(x, u) = [x, z]."""
        return np.array([x[0], x[1]], dtype=float)

    def mixer(self, T, tau):
        """(T, τ) → (u₁, u₂): reparte empuje y par entre las dos hélices."""

        u1 = 0.5 * (T + tau / self.r)
        u2 = 0.5 * (T - tau / self.r)
        return u1, u2

    def mixer_inverso(self, u1, u2):
        """(u₁, u₂) → (T, τ)."""
        T = u1 + u2
        tau = self.r * (u1 - u2)
        return T, tau

    def empuje_hover(self):
        """Entrada que mantiene el dron quieto en θ = 0 (equilibrio u_e)."""
        ue = np.array([self.m * self.g, 0.0])
        return ue


class Drone2DLinealizado:
    """Dron plano linealizado alrededor del hover (cuaderno, sección 4.4).

    Equivale a ẋ = A·(x − x_e) + B·(u − u_e), escrito componente a componente:
        ẍ = −g·θ
        z̈ = (T − m·g)/m
        θ̈ = τ/J
    Recibe x y u absolutas, igual que Drone2D, para poder simular los dos modelos
    con las mismas condiciones iniciales y entradas.
    """

    def __init__(self, dron):
        """
        dron : instancia de Drone2D; se guarda la referencia, así el modelo lineal
               usa siempre los mismos parámetros (m, J, g) que el no lineal.
        """
        self.dron = dron

    def f(self, x, u):
        """Derivadas del estado linealizado en hover: ẋ = f_lin(x, u).

        x : estado [x, z, θ, ẋ, ż, θ̇]
        u : entrada [T, τ], constante durante el paso (ZOH)
        Devuelve un array de 6 componentes.
        """
        x, z, theta, x_dot, z_dot, theta_dot = x
        T, tau = u
        m, J, g = self.dron.m, self.dron.J, self.dron.g

        x_ddot = -g * theta
        z_ddot = T / m - g
        theta_ddot = tau / J

        return np.array([x_dot, z_dot, theta_dot, x_ddot, z_ddot, theta_ddot])

    def h(self, x, u=None):
        """Salida del sistema: y = h(x, u) = [x, z]."""
        return np.array([x[0], x[1]], dtype=float)

    def empuje_hover(self):
        """Entrada de equilibrio u_e: la misma que la del modelo no lineal."""
        return self.dron.empuje_hover()

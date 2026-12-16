"""Filtros IIR discretos (paso bajo de 1.er/2.º orden y notch biquad), igual que filtro.h.

    Forma Directa II Transpuesta (orden ≤ 2, ganancia DC unidad):
        y_k    = b0·x_k + z1
        z1_k+1 = b1·x_k − a1·y_k + z2
        z2_k+1 = b2·x_k − a2·y_k
"""

import numpy as np

NOTCH_F_MIN = 60.0  # límite inferior de seguridad [Hz]


class Filtro:
    """Base común IIR de orden ≤ 2 en Forma Directa II Transpuesta."""

    def __init__(self):
        self.b0 = 1.0
        self.b1 = 0.0
        self.b2 = 0.0
        self.a1 = 0.0
        self.a2 = 0.0
        self.z1 = 0.0
        self.z2 = 0.0
        self.f_0 = 0.0
        self.q = 0.0
        self.h = 0.0

    def reiniciar(self, valor=0.0):
        """Lleva los estados al equilibrio para una señal constante (por defecto, 0)."""
        v = float(valor)
        self.z1 = (1.0 - self.b0) * v
        self.z2 = (self.b2 - self.a2) * v

    def actualizar(self, x):
        """Un paso del filtro: recibe la muestra x y devuelve la salida filtrada."""
        x_f = float(x)
        y = self.b0 * x_f + self.z1
        self.z1 = self.b1 * x_f - self.a1 * y + self.z2
        self.z2 = self.b2 * x_f - self.a2 * y
        return y


class FiltroPasoBajo(Filtro):
    """Filtro paso bajo discreto de 1.er orden (Euler) o 2.º orden (Butterworth)."""

    def __init__(self, f_c, h, orden=2):
        """
        f_c   : frecuencia de corte [Hz]
        h     : periodo de muestreo [s]
        orden : 1 (Euler hacia atrás) o 2 (Butterworth, Q = 1/√2)
        """
        if orden not in (1, 2):
            raise ValueError("orden debe ser 1 o 2")
        super().__init__()
        self.h = float(h)
        f_c = float(f_c)
        if orden == 2:
            f_c_lim = min(f_c, 0.45 / self.h)
            q = float(1.0 / np.sqrt(2.0))
            w0 = 2.0 * np.pi * f_c_lim * self.h
            c = float(np.cos(w0))
            alpha = float(np.sin(w0)) / (2.0 * q)
            inv_a0 = 1.0 / (1.0 + alpha)
            b0 = 0.5 * (1.0 - c) * inv_a0

            self.b0 = b0
            self.b1 = 2.0 * b0
            self.b2 = b0
            self.a1 = -2.0 * c * inv_a0
            self.a2 = (1.0 - alpha) * inv_a0
            self.f_0 = f_c_lim
            self.q = q
        else:
            t_f = 1.0 / (2.0 * np.pi * f_c)  # constante de tiempo del filtro [s]
            a = self.h / (t_f + self.h)      # peso de la muestra nueva (0 < a ≤ 1)

            self.b0 = a
            self.a1 = a - 1.0
            self.f_0 = f_c
        self.reiniciar()


class FiltroNotch(Filtro):
    """Filtro notch biquad centrado en f_0 [Hz] con factor de calidad Q."""

    def __init__(self, f_0, q, h):
        super().__init__()
        self.q = max(float(q), 0.1)
        self.h = float(h) if h > 0.0 else 1e-3
        self.set_freq(f_0)
        self.reiniciar()

    def set_freq(self, f_0):
        """Recalcula los coeficientes para una nueva f_0 [Hz] sin borrar los estados."""
        f_lim = float(np.clip(f_0, NOTCH_F_MIN, 0.45 / self.h))
        w0 = 2.0 * np.pi * f_lim * self.h
        c = float(np.cos(w0))
        alpha = float(np.sin(w0)) / (2.0 * self.q)
        inv_a0 = 1.0 / (1.0 + alpha)

        self.b0 = inv_a0
        self.b1 = -2.0 * c * inv_a0
        self.b2 = inv_a0
        self.a1 = self.b1
        self.a2 = (1.0 - alpha) * inv_a0
        self.f_0 = f_lim

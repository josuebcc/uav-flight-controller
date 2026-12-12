"""Filtro paso bajo de primer orden discreto, para la velocidad angular medida.

    Continuo:  T_f·ẏ_f = −y_f + x,   con T_f = 1 / (2π·f_c)
    Discreto:  y_f,k = y_f,k−1 + a·(x_k − y_f,k−1),   con a = h / (T_f + h)
"""

import numpy as np


class FiltroPasoBajo:
    """Filtro paso bajo de primer orden. La memoria es la última salida filtrada."""

    def __init__(self, f_c, h):
        """
        f_c : frecuencia de corte [Hz]
        h   : periodo de muestreo [s]
        """
        T_f = 1 / (2 * np.pi * f_c)  # constante de tiempo del filtro [s]
        self.a = h / (T_f + h)       # peso de la muestra nueva (0 < a ≤ 1)
        self.reiniciar()

    def reiniciar(self, valor=0.0):
        """Fija la salida filtrada (por defecto, 0)."""
        self.y_f = valor

    def actualizar(self, x):
        """Un paso del filtro: recibe la muestra x y devuelve la salida filtrada."""
        self.y_f += self.a * (x - self.y_f)
        return self.y_f

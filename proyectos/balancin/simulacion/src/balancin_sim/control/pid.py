"""PID discreto con setpoint weighting en la P, D sobre la velocidad medida y
anti-windup por back-calculation opcional (cuaderno I6).

    e_k = r − y_k
    P_k = Kp·(β·r − y_k)
    D_k = −Kd·ẏ_k
    v_k = u_ff + P_k + I_k + D_k
    u_k = sat(v_k)
    I_{k+1} = I_k + Ki·h·e_k [+ (h/Tt)·(u_k − v_k)]
"""

import numpy as np


class Pid:
    """PID discreto. La memoria es la integral I."""

    def __init__(self, kp, ki, kd, h, u_min, u_max, beta=1.0, tt=None):
        """
        kp, ki, kd   : ganancias
        h            : periodo del controlador [s]
        u_min, u_max : límites del actuador
        beta         : peso de la referencia en la P, β ∈ [0, 1]
        tt           : tiempo de tracking del anti-windup [s] (None = sin anti-windup)
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.h = h
        self.u_min = u_min
        self.u_max = u_max
        self.beta = beta
        self.tt = tt
        self.reiniciar()

    def reiniciar(self):
        """Borra la integral."""
        self.I = 0.0

    def actualizar(self, r, y, y_punto, u_ff=0.0):
        """Un paso del PID; devuelve u saturada."""
        e = r - y
        P = self.kp * (self.beta * r - y)
        D = -self.kd * y_punto
        v = u_ff + P + self.I + D
        u = float(np.clip(v, self.u_min, self.u_max))
        self.I += self.ki * self.h * e
        if self.tt is not None:
            self.I += (self.h / self.tt) * (u - v)
        return u

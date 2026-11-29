"""PID discreto con D sobre la velocidad medida (sin filtro).

Un paso k (cuaderno, sección 16.2):
    e_k     = r − y_k
    P_k     = Kp·e_k
    D_k     = −Kd·ẏ_k
    v_k     = u_ff + P_k + I_k + D_k        (lo que pide el PID)
    u_k     = sat(v_k)                      (lo que da el actuador)

Integral para el paso siguiente:
    Pid           : I_{k+1} = I_k + Ki·h·e_k                         (sin anti-windup)
    PidAntiwindup : I_{k+1} = I_k + Ki·h·e_k + (h/Tt)·(u_k − v_k)    (back-calculation)

Mientras no satura, u_k = v_k y las dos son iguales. Saturado, (u_k − v_k) tiene el
signo contrario al exceso y descarga la integral. Regla para Tt: Tt = √(Ti·Td) = √(Kd/Ki).
"""

import numpy as np


class Pid:
    """PID discreto. La memoria es la integral I (= Ki·ξ de la A_cl)."""

    def __init__(self, kp, ki, kd, h, u_min, u_max):
        """
        kp, ki, kd   : ganancias
        h            : periodo del controlador [s]
        u_min, u_max : límites del actuador
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.h = h
        self.u_min = u_min
        self.u_max = u_max
        self.reiniciar()

    def reiniciar(self):
        """Borra la memoria (la integral)."""
        self.I = 0.0

    def actualizar(self, r, y, y_punto, u_ff=0.0):
        """Un paso del PID; devuelve u saturada.

        r       : referencia
        y       : medida
        y_punto : derivada de la medida (del estado)
        u_ff    : feedforward (m·g en altura, 0 en actitud)
        """
        e = r - y
        P = self.kp * e
        D = -self.kd * y_punto
        v = u_ff + P + self.I + D  # con la I de este paso
        u = float(np.clip(v, self.u_min, self.u_max))
        self.I += self.ki * self.h * e  # I para el paso siguiente que se mantiene en memoria
        return u


class PidAntiwindup(Pid):
    """PID discreto con anti-windup por back-calculation (hereda de Pid)."""

    def __init__(self, kp, ki, kd, h, u_min, u_max, tt):
        """
        kp, ki, kd   : ganancias
        h            : periodo del controlador [s]
        u_min, u_max : límites del actuador
        tt           : tiempo de tracking del anti-windup [s] (regla: Tt = √(Kd/Ki));
                       cuanto menor, más rápido se descarga la integral al saturar
        """
        super().__init__(kp, ki, kd, h, u_min, u_max)
        self.tt = tt

    def actualizar(self, r, y, y_punto, u_ff=0.0):
        """Un paso del PID con anti-windup; devuelve u saturada.

        r       : referencia
        y       : medida
        y_punto : derivada de la medida (del estado)
        u_ff    : feedforward (m·g en altura, 0 en actitud)
        """
        e = r - y
        P = self.kp * e
        D = -self.kd * y_punto
        v = u_ff + P + self.I + D  # con la I de este paso
        u = float(np.clip(v, self.u_min, self.u_max))
        # anti-windup: la integral se actualiza con el error y con la diferencia entre v y u
        self.I += self.ki * self.h * e + (self.h / self.tt) * (u - v)
        return u

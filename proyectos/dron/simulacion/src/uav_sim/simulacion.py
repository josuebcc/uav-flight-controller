"""Bucle de simulación con entrada constante en cada paso (ZOH)."""

import numpy as np


def simular(solver, f, x0, us, h):
    """Simula el sistema ẋ = f(x, u) aplicando la entrada us[k] durante el paso k.

    solver : integrador (euler_step, heun_step o rk4_step)
    f      : modelo, f(x, u) -> derivadas del estado
    x0     : estado inicial (array)
    us     : entradas, una por paso (la entrada k se mantiene constante en el paso k)
    h      : tamaño del paso

    Devuelve (ts, xs):
    ts : instantes t_k = k·h, de 0 a N·h  (N + 1 valores)
    xs : estados en esos instantes, una fila por instante  (N + 1 filas)
    """
    N = len(us)
    ts = np.arange(N + 1) * h
    xs = np.zeros((N + 1, len(x0)))
    xs[0] = x0

    for k in range(N):
        xs[k + 1] = solver(f, xs[k], us[k], h)

    return ts, xs


def simular_lazo_cerrado(solver, f, control, x0, N, h_control, h_fisica=None, **parametros_control):
    """Simula N periodos de control en lazo cerrado: u = control(x, **parametros_control).

    solver  : integrador (p. ej. rk4_step)
    f       : modelo, f(x, u)
    control : función que recibe el estado x y sus parámetros y devuelve u
    x0      : estado inicial
    N       : número de periodos de control
    h_control : periodo del controlador [s] (u constante durante h_control: ZOH)
    h_fisica  : paso del integrador [s]; si no se da (None), igual a h_control.
                Debe caber un número entero de veces en h_control.
    parametros_control : parámetros adicionales del controlador, pasados por nombre
    Devuelve ts, xs y us (el u aplicado en cada periodo de control, para dibujarlo).
    El controlador se llama exactamente una vez por periodo de control, como en el
    firmware: imprescindible si tiene memoria (p. ej. la integral del PID).
    """
    if h_fisica is None:
        h_fisica = h_control  # un solo paso de física por periodo de control
    sub_pasos = round(h_control / h_fisica)  # pasos de física por periodo de control
    if abs(sub_pasos * h_fisica - h_control) > 1e-12:
        raise ValueError("h_control debe ser un múltiplo de h_fisica")

    ts = np.arange(N + 1) * h_control
    xs = np.zeros((N + 1, len(x0)))
    us = []  # lista vacía: se van añadiendo los u de cada periodo de control
    xs[0] = x0
    for k in range(N):
        u = control(xs[k], **parametros_control)  # 1. una sola llamada por periodo
        us.append(u)
        x = xs[k]
        for _ in range(sub_pasos):  # 2. la física avanza h_control con ese u, a pasos de h_fisica
            x = solver(f, x, u, h_fisica)
        xs[k + 1] = x
    return ts, xs, np.array(us)  # 1D: (N,) · 2D: (N, 2)

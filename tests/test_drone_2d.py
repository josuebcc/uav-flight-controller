import numpy as np
import pytest

from uav_sim.dynamics.drone_2d import Drone2D, Drone2DLinealizado
from uav_sim.integrators.one_step import rk4_step


def integrar(solver, f, x0, u, T, h):
    """Integra desde t=0 hasta T con pasos h y devuelve el estado final."""
    n = round(T / h)
    x = x0
    for _ in range(n):
        x = solver(f, x, u, h)
    return x


# RK4 tiene error global O(h⁴), con h=0.01 en los tests de integración.
# Las componentes comparadas son polinomios de grado ≤2: RK4 las integra
# exactamente en aritmética exacta. Usamos abs=1e-12 y rel=0 para el redondeo.


def test_equilibrio():
    """En hover, sin integrar: θ = 0, velocidades nulas, T = m·g y τ = 0 ⇒ f = 0."""
    dron = Drone2D(m=1.0, J=0.01, r=0.1)
    xe = np.array([2.0, 5.0, 0.0, 0.0, 0.0, 0.0])

    assert dron.f(xe, dron.empuje_hover()) == pytest.approx(np.zeros(6), rel=0, abs=1e-12)


def test_par_constante():
    """Con τ₀ constante desde el reposo: θ(t) = τ₀·t²/(2J), θ̇(t) = τ₀·t/J."""
    dron = Drone2D(m=1.0, J=0.01, r=0.1)
    tau0, t = 0.01, 1.0
    x0 = np.zeros(6)
    u = np.array([dron.m * dron.g, tau0])
    x = integrar(rk4_step, dron.f, x0, u, t, 0.01)

    assert x[2] == pytest.approx(tau0 * t**2 / (2 * dron.J), rel=0, abs=1e-12)
    assert x[5] == pytest.approx(tau0 * t / dron.J, rel=0, abs=1e-12)


def test_inclinado():
    """Con T = m·g, τ = 0 y reposo inicial, comprueba el signo del movimiento.

    x(t) = −½·g·sin(θ₀)·t², z(t) = ½·g·(cos(θ₀) − 1)·t², θ(t) = θ₀.
    """
    dron = Drone2D(m=1.0, J=0.01, r=0.1)
    theta0, t = 0.1, 1.0
    x0 = np.array([0.0, 0.0, theta0, 0.0, 0.0, 0.0])
    u = np.array([dron.m * dron.g, 0.0])
    x = integrar(rk4_step, dron.f, x0, u, t, 0.01)

    assert x[0] == pytest.approx(-0.5 * dron.g * np.sin(theta0) * t**2, rel=0, abs=1e-12)
    assert x[1] == pytest.approx(0.5 * dron.g * (np.cos(theta0) - 1) * t**2, rel=0, abs=1e-12)
    assert x[2] == pytest.approx(theta0, rel=0, abs=1e-12)


def test_lineal_equilibrio():
    """En el equilibrio (xe, ue), el modelo linealizado da derivada nula y salida [x, z]."""
    dron = Drone2D(m=1.0, J=0.01, r=0.1)
    xe = np.array([2.0, 5.0, 0.0, 0.0, 0.0, 0.0])
    dron_lin = Drone2DLinealizado(dron)
    ue = dron_lin.empuje_hover()

    assert dron_lin.f(xe, ue) == pytest.approx(np.zeros(6), rel=0, abs=1e-12)
    assert dron_lin.h(xe) == pytest.approx(np.array([2.0, 5.0]), rel=0, abs=1e-12)


def test_lineal_empuje_vertical():
    """Con θ = 0 y exceso de empuje δT: z(t) = zₑ + ½·(δT/m)·t² y coincide con el no lineal."""
    dron = Drone2D(m=1.0, J=0.01, r=0.1)
    xe = np.array([0.0, 5.0, 0.0, 0.0, 0.0, 0.0])
    dron_lin = Drone2DLinealizado(dron)

    dT, t = 0.5, 1.0
    u = dron_lin.empuje_hover() + np.array([dT, 0.0])
    x_lin = integrar(rk4_step, dron_lin.f, xe, u, t, 0.01)
    x_nl = integrar(rk4_step, dron.f, xe, u, t, 0.01)

    dz_esperado = 0.5 * (dT / dron.m) * t**2
    assert x_lin[1] == pytest.approx(xe[1] + dz_esperado, rel=0, abs=1e-12)
    assert dron_lin.h(x_lin) == pytest.approx(
        np.array([0.0, xe[1] + dz_esperado]), rel=0, abs=1e-12
    )
    assert x_lin == pytest.approx(x_nl, rel=0, abs=1e-12)


def test_lineal_inclinado():
    """En el linealizado con T = m·g y θ₀ pequeño: x(t) = −½·g·θ₀·t² y z(t) = zₑ."""
    dron = Drone2D(m=1.0, J=0.01, r=0.1)
    xe = np.array([0.0, 5.0, 0.0, 0.0, 0.0, 0.0])
    dron_lin = Drone2DLinealizado(dron)

    theta0, t = 0.01, 1.0
    x0 = xe + np.array([0.0, 0.0, theta0, 0.0, 0.0, 0.0])
    u = dron_lin.empuje_hover()
    x_lin = integrar(rk4_step, dron_lin.f, x0, u, t, 0.01)
    x_nl = integrar(rk4_step, dron.f, x0, u, t, 0.01)

    assert x_lin[0] == pytest.approx(-0.5 * dron.g * theta0 * t**2, rel=0, abs=1e-12)
    assert x_lin[1] == pytest.approx(xe[1], rel=0, abs=1e-12)
    assert x_lin[2] == pytest.approx(theta0, rel=0, abs=1e-12)
    assert x_lin[0] == pytest.approx(x_nl[0], rel=1e-4, abs=1e-6)

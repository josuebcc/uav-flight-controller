"""Simula el PID de roll y superpone, si se indica, el CSV del monitor."""

import argparse

import matplotlib.pyplot as plt
import numpy as np

from balancin_sim.control import FiltroNotch, FiltroPasoBajo, Pid, mixer
from balancin_sim.control.ajuste_roll import (
    B_SOBRE_I,
    BETA,
    INERCIA_ENSAYO,
    KD,
    KI,
    KP,
    MGD_SOBRE_I,
    PAR_SECO_SOBRE_I,
)
from balancin_sim.dynamics import Balancin, BalancinLineal
from balancin_sim.integrators.one_step import rk4_step
from balancin_sim.simulacion import simular_lazo_cerrado

H = 1e-3
PID_NUEVO = KP, KI, KD, BETA
PID_ANTERIOR = 0.1907, 0.1418, 0.0333, 0.354
DU_MAX = 120


def leer_ensayo(ruta):
    """Extrae un tramo armado con cambios de referencia y usa el reloj de la placa."""
    columnas = ("t_placa_ms", "arm", "roll_deg", "p_dps", "ref_deg")
    registro = np.genfromtxt(ruta, delimiter=",", names=True, usecols=columnas, ndmin=1)
    t_ms, armado, roll, p, ref = (registro[c] for c in columnas)
    if not np.all(np.diff(t_ms) > 0) or not np.isfinite([t_ms, armado, roll, p, ref]).all():
        raise ValueError("El CSV debe tener muestras finitas y tiempos de placa crecientes")
    bordes = np.flatnonzero(np.diff(armado == 1, prepend=False, append=False))
    tramos = [slice(a, b) for a, b in zip(bordes[::2], bordes[1::2], strict=True)
              if b - a > 1 and np.ptp(ref[a:b]) > 0]
    if not tramos:
        raise ValueError("Graba un tramo con el PID armado y un cambio en la referencia de roll")
    tramo = max(tramos, key=lambda s: t_ms[s.stop - 1] - t_ms[s.start])
    t = (t_ms[tramo] - t_ms[tramo.start]) / 1000
    return t, roll[tramo], p[tramo], ref[tramo]


def simular_pid(planta, referencias, x0, ganancias, limite, actuador):
    kp, ki, kd, beta = ganancias
    pid = Pid(kp, ki, kd, H, -limite, limite, beta=beta, tt=np.sqrt(kd / ki))
    # Los dos notch se modelan a su frecuencia nominal en el punto de trabajo.
    filtros = (FiltroNotch(104, 5, H), FiltroNotch(104, 5, H), FiltroPasoBajo(25, H))
    for filtro in filtros:
        filtro.reiniciar(x0[1])
    ref = iter(referencias)
    velocidad_filtrada = []
    par_pedido = []

    def control(x):
        p = x[1]
        for filtro in filtros:
            p = filtro.actualizar(p)
        velocidad_filtrada.append(p)
        par = pid.actualizar(next(ref), x[0], p)
        par_pedido.append(par)
        return actuador(par)

    t, x, _ = simular_lazo_cerrado(rk4_step, planta.f, control, x0, len(referencias), H)
    return t[:-1], np.rad2deg(x[:-1, 0]), np.rad2deg(velocidad_filtrada), np.array(par_pedido)


def metricas_escalon(etiqueta, t, roll, ref):
    cambios = np.flatnonzero(np.diff(ref)) + 1
    if not len(cambios):
        return
    inicio = cambios[0]
    fin = cambios[1] if len(cambios) > 1 else len(t)
    salto = ref[inicio] - ref[inicio - 1]
    objetivo = ref[inicio]
    error = roll[inicio:fin] - objetivo
    sobreimpulso = max(0.0, float(np.max(error / salto))) * 100
    fuera = np.flatnonzero(np.abs(error) > 0.05 * abs(salto))
    entra = fuera[-1] + 1 if len(fuera) else 0
    asentamiento = (
        f"{t[inicio + entra] - t[inicio]:.2f} s"
        if entra < len(error) and t[fin - 1] - t[inicio + entra] >= 0.25
        else "fuera de banda durante el escalón"
    )
    print(f"{etiqueta} — sobreimpulso {sobreimpulso:.1f} %, asentamiento al 5 % {asentamiento}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", help="CSV del monitor con roll, p y referencia")
    parser.add_argument("--salida", help="archivo de imagen para guardar la comparación")
    parser.add_argument("--inercia", type=float, default=INERCIA_ENSAYO, help="I [kg·m²]")
    parser.add_argument("--b", type=float, help="rozamiento viscoso [N·m·s/rad]")
    parser.add_argument("--mgd", type=float, help="rigidez gravitatoria [N·m]")
    parser.add_argument("--par-seco", type=float, help="rozamiento seco [N·m]")
    args = parser.parse_args()
    inercia = args.inercia
    b = B_SOBRE_I * inercia if args.b is None else args.b
    mgd = MGD_SOBRE_I * inercia if args.mgd is None else args.mgd
    par_seco = PAR_SECO_SOBRE_I * inercia if args.par_seco is None else args.par_seco
    if not np.isfinite([inercia, b, mgd, par_seco]).all() or min(inercia, mgd) <= 0:
        parser.error("I y mgd deben ser finitos y positivos")
    if min(b, par_seco) < 0:
        parser.error("El rozamiento debe ser no negativo")

    parametros = dict(inercia=inercia, b=b, mgd=mgd)
    planta = Balancin(**parametros, par_seco=par_seco)
    lineal = BalancinLineal(**parametros)
    limite = 2 * planta.r * planta.K_u * DU_MAX

    def actuador(par):
        # El firmware convierte las consignas a un entero antes de enviarlas por DShot.
        return np.trunc(mixer(par, u0=planta.u0, r=planta.r, K_u=planta.K_u))

    medida = None
    if args.csv:
        try:
            medida = leer_ensayo(args.csv)
        except (OSError, ValueError) as error:
            parser.error(str(error))
        t_m, roll_m, p_m, ref_m = medida
        t_control = np.arange(0, t_m[-1] + H, H)
        referencias = ref_m[np.searchsorted(t_m, t_control, side="right") - 1]
        roll0, p0 = np.deg2rad([roll_m[0], p_m[0]])
    else:
        t_control = np.arange(0, 11, H)
        referencias = np.where((t_control >= 2) & (t_control < 7), 3.0, 0.0)
        roll0 = p0 = 0.0
    referencias_rad = np.deg2rad(referencias)
    x0 = [roll0, p0, planta.T0, planta.T0]
    t, roll, p, par = simular_pid(planta, referencias_rad, x0, PID_NUEVO, limite, actuador)
    _, roll_ant, _, par_ant = simular_pid(
        planta, referencias_rad, x0, PID_ANTERIOR, limite, actuador,
    )
    _, roll_lin, _, _ = simular_pid(
        lineal, referencias_rad, [roll0, p0, 0], PID_NUEVO, limite, lambda par: par,
    )
    print(f"PID nuevo — Kp={KP:.5f}, Ki={KI:.5f}, Kd={KD:.5f}, beta={BETA:.5f}")
    metricas_escalon("PID anterior simulado", t, roll_ant, referencias)
    metricas_escalon("PID nuevo simulado", t, roll, referencias)
    print(f"Pico de par pedido en la simulación nueva: {1e3 * np.max(np.abs(par)):.1f} mN·m")

    fig, ejes = plt.subplots(3, 1, figsize=(9, 8), sharex=True, layout="constrained")
    ejes[0].step(t, referencias, where="post", color="0.25", ls="--", label="Referencia")
    ejes[0].plot(t, roll_ant, color="tab:orange", label="PID anterior simulado")
    ejes[0].plot(t, roll, color="tab:blue", label="PID nuevo simulado")
    if medida is None:
        ejes[0].plot(t, roll_lin, color="tab:blue", ls=":", label="PID nuevo, planta lineal")
    else:
        ejes[0].plot(t_m, roll_m, color="black", label="Roll medido")
        ejes[1].plot(t_m, p_m, color="black", label="Giro medido")
        rmse = np.sqrt(np.mean((roll_m - np.interp(t_m, t, roll)) ** 2))
        print(f"RMSE entre roll medido y simulado: {rmse:.3f}°")
        metricas_escalon("Grabación", t_m, roll_m, ref_m)
    ejes[1].plot(t, p, color="tab:blue", label="Giro simulado, filtrado")
    ejes[2].plot(t, par_ant * 1e3, color="tab:orange", label="PID anterior simulado")
    ejes[2].plot(t, par * 1e3, color="tab:blue", label="PID nuevo simulado")
    for eje, unidad in zip(ejes, ("Roll [°]", "Velocidad [°/s]", "Par pedido [mN·m]"), strict=True):
        eje.set_ylabel(unidad)
        eje.grid(alpha=0.25)
        eje.legend()
    ejes[-1].set_xlabel("Tiempo [s]")
    if args.salida:
        fig.savefig(args.salida, dpi=160)
    else:
        plt.show()


if __name__ == "__main__":
    main()

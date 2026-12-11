"""Optimización bayesiana de las ganancias del PID en el balancín real (diseño experimental).

Cada ensayo: el PC manda unas ganancias ("k Kp Ki Kd") y dos escalones de referencia,
−A → +A → −A, de T_ESCALON s cada uno. Mide θ y τref por la línea CTL (200 Hz) y calcula

    J = IAE / tamaño del escalón (s)  +  W_RUIDO · (ruido de par en mN·m) / 10

El IAE castiga la lentitud, el overshoot y las oscilaciones. El ruido de par (lo que queda
de τref al quitarle su media móvil de 50 ms) castiga una D que meta la vibración en los motores.

Un proceso gaussiano (scikit-learn) modela J frente a las ganancias, y la mejora esperada
elige el siguiente ensayo dentro de una caja en torno a las ganancias de diseño, y solo
entre las que el gemelo considera seguras: ζ ≥ ZETA_MIN en el peor caso de la incertidumbre
del modelo (I, mgd, ganancia de par). Si aun así θ pasa de LIMITE_GRADOS, el ensayo se
aborta, se vuelve a las ganancias de diseño y se le pone el coste J_ABORTADO.

Antes de empezar: firmware con la orden "k", control DESARMADO, barra libre y la ventana del
monitor desconectada. Al terminar deja en la placa las mejores ganancias, para el control y
guarda en datos/ todas las muestras (_optimizacion.csv) y el resumen por ensayo
(_optimizacion_resumen.csv), y la figura en figuras/.  Ctrl+C para todo en cualquier momento.
"""
import csv
import re
import sys
import time
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import serial
import serial.tools.list_ports
from scipy.stats import norm, qmc
from sklearn.gaussian_process import GaussianProcessRegressor
from sklearn.gaussian_process.kernels import ConstantKernel, Matern, WhiteKernel

# ESCENARIO
N_ENSAYOS = 20              # ensayos en total (unos 5 s cada uno: ~1 min y 40 s)
N_INICIAL = 6               # el diseño + 5 puntos repartidos por la caja, antes de usar el GP
A = 8.0                     # grados: escalones de −A a +A (16°)
T_ESCALON = 2.5             # s por escalón
W_RUIDO = 0.3               # peso del ruido de par en el coste
J_ABORTADO = 3.0            # coste de un ensayo abortado
LIMITE_GRADOS = 22.0        # |θ| por encima de esto aborta el ensayo (topes en ~±27°)
# Ganancias de diseño (controller/control.c) y caja de búsqueda en múltiplos de ellas
KP0, KI0, KD0 = 0.2198, 0.1608, 0.0656
CAJA = [(0.7, 2.0), (0.4, 2.0), (0.6, 2.0)]     # Kp, Ki, Kd
# Gemelo para la seguridad: peor caso de estas combinaciones
ZETA_MIN = 0.2
TAU_M, TF, BETA = 0.055, 1 / (2 * np.pi * 15), 0.7
INCERTIDUMBRE = [(I, mgd, kg) for I in (5.75e-3, 9e-3) for mgd in (0.0, 0.036, 0.072) for kg in (0.78, 1.0)]

ENSAYO = Path(__file__).resolve().parents[1]
CTL = re.compile(r"CTL t=(\d+) th=([-\d.]+) thd=([-\d.]+) ref=([-\d.]+) tau=([-\d.]+) rpm=\(([\d.]+),([\d.]+)\)")
lo, hi = np.log2([c[0] for c in CAJA]), np.log2([c[1] for c in CAJA])
ganancias = lambda x: np.array([KP0, KI0, KD0]) * 2.0 ** x    # x: log2 de los múltiplos
normalizar = lambda x: (x - lo) / (hi - lo)                   # a [0, 1] para el GP


def zeta_peor(x):
    """ζ mínimo del lazo cerrado del gemelo (motor + barra + PID con filtro en la D)."""
    kp, ki, kd = ganancias(x)
    s, F = np.poly1d([1, 0]), np.poly1d([TF, 1])
    peor = 1.0
    for I, mgd, kg in INCERTIDUMBRE:
        num = kg * (np.poly1d([kp, ki]) * F + np.poly1d([kd, 0, 0]))
        den = s * F * np.poly1d([TAU_M, 1]) * np.poly1d([I, 0, -mgd])
        polos = (den + num).roots
        peor = min(peor, np.min(-polos.real / np.abs(polos)))
    return peor


# Candidatos seguros (una vez): puntos al azar en la caja que el gemelo da por estables
rng = np.random.default_rng(0)
candidatos = lo + (hi - lo) * rng.random((2500, 3))
candidatos = candidatos[[zeta_peor(c) >= ZETA_MIN for c in candidatos]]
assert zeta_peor(np.zeros(3)) >= ZETA_MIN, "las ganancias de diseño no pasan el filtro de seguridad"
iniciales = [np.zeros(3)]
for p in qmc.LatinHypercube(d=3, seed=1).random(200):
    x = lo + (hi - lo) * p
    if len(iniciales) < N_INICIAL and zeta_peor(x) >= ZETA_MIN:
        iniciales.append(x)
print(f"{len(candidatos)} candidatos seguros de 2500")

# Puerto y ficheros
puerto = next((p.device for p in serial.tools.list_ports.comports() if (p.vid, p.pid) == (0x0483, 0x5740)), None)
if puerto is None:
    sys.exit("No encuentro la placa (0483:5740)")
ser = serial.Serial(puerto, timeout=0.02, exclusive=True)
fecha = f"{datetime.now():%Y-%m-%d_%H-%M-%S}"
(ENSAYO / "datos").mkdir(exist_ok=True)
(ENSAYO / "figuras").mkdir(exist_ok=True)
muestras = csv.writer(open(ENSAYO / "datos" / f"{fecha}_optimizacion.csv", "w", newline="", buffering=1))
muestras.writerow(["ensayo", "t_placa_ms", "th_deg", "thd_dps", "ref_deg", "tau_Nm", "rpm_m1", "rpm_m3"])
buffer = b""


def enviar(orden):
    ser.write((orden + "\n").encode())


def medir(segundos, ensayo, abortar=True):
    """Lee CTL durante unos segundos. Devuelve las filas y si hay que abortar (|θ| > LIMITE_GRADOS)."""
    global buffer
    filas, fin, ultima = [], time.monotonic() + segundos, time.monotonic()
    while time.monotonic() < fin:
        buffer += ser.read(4096)
        *lineas, buffer = buffer.split(b"\n")
        for linea in lineas:
            m = CTL.match(linea.decode(errors="replace"))
            if m:
                v = [float(g) for g in m.groups()]
                filas.append(v)
                muestras.writerow([ensayo] + v)
                ultima = time.monotonic()
                if abortar and abs(v[1]) > LIMITE_GRADOS:
                    return np.array(filas), True
        if time.monotonic() - ultima > 0.5:
            raise RuntimeError("No llega CTL: el control se ha desarmado")
    return np.array(filas), False


def llevar_a(grados, ensayo):
    """Manda la referencia y espera a que la barra se quede en ella (±3° durante 0,5 s, 8 s como mucho)."""
    enviar(f"r {grados}")
    for _ in range(16):
        filas, _ = medir(0.5, ensayo, abortar=False)
        if len(filas) and np.all(np.abs(filas[:, 1] - grados) < 3.0):
            return
    raise RuntimeError(f"la barra no llega a {grados}°")


resumen, X, Y, trazas, mejor = [], [], [], {}, None
try:
    # Armar y llevar la barra a −A con las ganancias de diseño
    enviar("0")
    enviar(f"k {KP0} {KI0} {KD0}")
    time.sleep(0.2)
    ser.reset_input_buffer()
    enviar("a")
    medir(1.5, -1, abortar=False)                     # rampa de 1 s (la barra puede estar en un tope)
    llevar_a(-A, -1)

    gp = GaussianProcessRegressor(ConstantKernel() * Matern(length_scale=[0.3] * 3, nu=2.5) + WhiteKernel(0.01),
                                  normalize_y=True, n_restarts_optimizer=3)
    for n in range(N_ENSAYOS):
        if n < len(iniciales):
            x = iniciales[n]
        else:
            gp.fit(normalizar(np.array(X)), Y)
            # Mejora esperada, sin repetir puntos ya probados (a menos de 0,05 en la caja normalizada)
            libres = candidatos[np.min(np.linalg.norm(normalizar(candidatos)[:, None] - normalizar(np.array(X))[None], axis=2), axis=1) > 0.05]
            mu, sd = gp.predict(normalizar(libres), return_std=True)
            z = (min(Y) - mu - 0.03) / np.maximum(sd, 1e-9)
            x = libres[np.argmax((min(Y) - mu - 0.03) * norm.cdf(z) + sd * norm.pdf(z))]
        kp, ki, kd = ganancias(x)
        enviar(f"k {kp:.5f} {ki:.5f} {kd:.5f}")
        datos, abortado = medir(0.05, n)
        trozos = []
        for ref in (A, -A):
            if not abortado:
                enviar(f"r {ref}")
                datos, abortado = medir(T_ESCALON, n)
                trozos.append(datos)
        if abortado:
            enviar(f"k {KP0} {KI0} {KD0}")
            llevar_a(-A, n)
            J, iae, ruido = J_ABORTADO, np.nan, np.nan
        else:
            d = np.vstack(trozos)
            iae = np.sum(np.abs(d[:, 3] - d[:, 1])) * 0.005 / (2 * 2 * A)     # s, por escalón
            tau = d[:, 4] * 1000                                                # mN·m
            ruido = np.std(tau - np.convolve(tau, np.ones(10) / 10, mode="same"))
            J = iae + W_RUIDO * ruido / 10
            trazas[n] = d
        X.append(x)
        Y.append(J)
        resumen.append([n, kp, ki, kd, J, iae, ruido, zeta_peor(x), abortado])
        print(f"{n:2d}  Kp={kp:.4f} Ki={ki:.4f} Kd={kd:.4f}  J={J:.3f}  (IAE {iae:.3f} s, ruido {ruido:.1f} mN·m)"
              + ("  ABORTADO" if abortado else ""))

    # Mejor: el mínimo del coste según el GP entre los ensayos hechos (filtra el ruido de un solo ensayo)
    gp.fit(normalizar(np.array(X)), Y)
    mejor = int(np.argmin(gp.predict(normalizar(np.array(X)))))
    kp, ki, kd = ganancias(X[mejor])
    enviar(f"k {kp:.5f} {ki:.5f} {kd:.5f}")
    enviar("r 0")
    medir(2.0, N_ENSAYOS)
except (KeyboardInterrupt, RuntimeError) as error:
    print(f"\nParado antes de acabar: {error!r}")
finally:
    enviar("0")                                       # pase lo que pase, motores parados
    ser.close()
if not Y:
    sys.exit("Ningún ensayo completo")
if mejor is None:                                     # parado a medias: el mejor medido
    mejor = int(np.argmin(Y))
    kp, ki, kd = ganancias(X[mejor])

print(f"\nMejor ensayo {mejor}: Kp = {kp:.4f}, Ki = {ki:.4f}, Kd = {kd:.4f}"
      f"  (×{kp / KP0:.2f}, ×{ki / KI0:.2f}, ×{kd / KD0:.2f} las de diseño). Si acabó entero, quedan cargadas"
      " en la placa hasta que se reinicie; para fijarlas, cambia KP, KI y KD en control.c.")
with open(ENSAYO / "datos" / f"{fecha}_optimizacion_resumen.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["ensayo", "kp", "ki", "kd", "J", "iae_s", "ruido_mNm", "zeta_gemelo", "abortado"])
    w.writerows(resumen)

# Figura: coste por ensayo, ganancias exploradas y escalones del diseño frente al mejor
fig, ax = plt.subplots(1, 3, figsize=(15, 4.5))
ax[0].plot(Y, "o-", label="J del ensayo")
ax[0].plot(np.minimum.accumulate(Y), "k--", label="mejor hasta ahora")
ax[0].axvline(N_INICIAL - 0.5, color="#999", lw=0.8)
ax[0].set(xlabel="ensayo", ylabel="coste J", title="Coste (a la izquierda de la línea, puntos iniciales)")
ax[0].legend()
for i, nombre in enumerate(("Kp", "Ki", "Kd")):
    ax[1].plot(2.0 ** np.array(X)[:, i], "o-", label=nombre)
ax[1].set(xlabel="ensayo", ylabel="× ganancia de diseño", yscale="log", title="Ganancias probadas")
ax[1].legend()
for n, nombre in ((0, "diseño"), (mejor, f"mejor (ensayo {mejor})")):
    if n in trazas:
        d = trazas[n]
        ax[2].plot(np.arange(len(d)) * 0.005, d[:, 1], label=f"θ {nombre}")
if trazas:
    d = next(iter(trazas.values()))
    ax[2].plot(np.arange(len(d)) * 0.005, d[:, 3], "k--", lw=0.8, label="θref")
ax[2].set(xlabel="t (s)", ylabel="θ (°)", title="Escalones ±8°")
ax[2].legend()
for a in ax:
    a.grid(True, alpha=0.3)
fig.tight_layout()
fig.savefig(ENSAYO / "figuras" / f"{fecha}_optimizacion.png", dpi=150)
plt.show()

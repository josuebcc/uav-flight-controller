"""Espectros de los seis ejes de la IMU grabados por la Blackbox (anexo D).

La Blackbox guarda el acelerómetro antes del Butterworth del firmware. Con
ACEL_CORTE_HZ = None se dibuja la señal grabada (figura del ensayo 01); con un
corte, el acelerómetro se pasa offline por el mismo Butterworth de 2.º orden
que filtro.c para ver lo que entra a Fusion.

Casos:
  ensayo 01: CSV = ..._imu_bruta_..., ACEL_CORTE_HZ = None
  ensayo 02 grabado: CSV = ..._imu_acc_lp15hz_..., ACEL_CORTE_HZ = None
  ensayo 02 a la entrada de Fusion: CSV = ..._imu_acc_lp15hz_..., ACEL_CORTE_HZ = 15
"""
import csv
import math
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import lfilter, welch

# ESCENARIO
CSV = "2026-12-16_14-20-54-864257_imu_acc_lp15hz_balancin_blackbox.csv"
SALIDA = "2026-12-16_14-20-54_imu_espectro_0_500hz.pdf"
ACEL_CORTE_HZ = None  # None: acelerómetro grabado; 15: tras el Butterworth
T_ESPERA_S = 5.0      # el tramo armado empieza 5 s después del armado

CARPETA = Path(__file__).resolve().parent
with open(CARPETA.parent / "datos" / CSV) as fp:
    filas = list(csv.DictReader(fp))
t = np.array([float(f["t_placa_ms"]) for f in filas]) / 1000.0
arm = np.array([int(f["arm"]) for f in filas])
fs = 1.0 / np.median(np.diff(t))

t_arm = t[np.argmax(arm == 1)]
sin_armar = (arm == 0) & (t < t_arm)
armado = (arm == 1) & (t >= t_arm + T_ESPERA_S)

acel = np.array([[float(f[c]) for c in ("ax_g", "ay_g", "az_g")] for f in filas]).T
giro = np.array([[float(f[c]) for c in ("gx_dps", "gy_dps", "gz_dps")] for f in filas]).T

if ACEL_CORTE_HZ is not None:
    # Mismos coeficientes y arranque que filtro_paso_bajo_init / filtro_reiniciar
    # (el firmware usa h = 1 / ICM42688_ODR_HZ = 1 ms, no el periodo medido).
    w0 = 2.0 * math.pi * ACEL_CORTE_HZ * 1e-3
    alpha = math.sin(w0) / math.sqrt(2.0)
    b0 = 0.5 * (1.0 - math.cos(w0)) / (1.0 + alpha)
    b = [b0, 2.0 * b0, b0]
    a = [1.0, -2.0 * math.cos(w0) / (1.0 + alpha), (1.0 - alpha) / (1.0 + alpha)]
    acel = np.array([lfilter(b, a, x, zi=[(1.0 - b[0]) * x[0], (b[2] - a[2]) * x[0]])[0] for x in acel])

# Armónicos del pico del giro de roll en el tramo armado.
f, p = welch(giro[0][armado], fs=fs, window="hann", nperseg=1024, noverlap=512)
f_1 = f[(f > 50)][np.argmax(p[f > 50])]

TINTA = "#24384a"
COLORES = ("#146887", "#b65122", "#117660")
plt.rcParams.update({"font.family": "DejaVu Sans", "text.color": TINTA, "axes.labelcolor": TINTA,
                     "xtick.color": TINTA, "ytick.color": TINTA, "axes.edgecolor": "#8196a6"})
fig, ejes = plt.subplots(2, 1, figsize=(7.85, 5.95), sharex=True)
titulo_acel = "Acelerómetro" if ACEL_CORTE_HZ is None else f"Acelerómetro tras el Butterworth de {ACEL_CORTE_HZ:g} Hz"
for ax, senal, titulo, ref, y_lim in ((ejes[0], acel, titulo_acel, "Ref. 1 g²/Hz", (-140, 5)),
                                      (ejes[1], giro, "Giróscopo", "Ref. 1 (°/s)²/Hz", (-95, 30))):
    for x, color, nombre in zip(senal, COLORES, ("Eje X", "Eje Y", "Eje Z")):
        f, p = welch(x[sin_armar], fs=fs, window="hann", nperseg=1024, noverlap=512)
        ax.plot(f, 10 * np.log10(p), "--", color=color, lw=0.7, alpha=0.7)
        f, p = welch(x[armado], fs=fs, window="hann", nperseg=1024, noverlap=512)
        ax.plot(f, 10 * np.log10(p), color=color, lw=1.3, label=nombre)
    for k in (1, 2, 3):
        ax.axvline(k * f_1, color=TINTA, ls=":", lw=0.8)
    ax.set_title(titulo, loc="left", fontweight="bold")
    ax.text(0.99, 0.95, ref, transform=ax.transAxes, ha="right", va="top", fontsize=7)
    ax.set_ylabel("Densidad espectral (dB)")
    ax.set_xlim(0, 500)
    if ACEL_CORTE_HZ is None or ax is ejes[1]:
        ax.set_ylim(y_lim)  # mismos límites que la figura del ensayo 01
    ax.grid(color="#d9e3eb", lw=0.8)
    ax.spines[["top", "right"]].set_visible(False)
ejes[1].set_xlabel("Frecuencia (Hz)")
ejes[0].plot([], [], "--", color=TINTA, lw=0.9, label="Sin armar")
ejes[0].plot([], [], color=TINTA, lw=1.3, label=f"Armado, desde {T_ESPERA_S:g} s")
fig.legend(*ejes[0].get_legend_handles_labels(), loc="upper center", ncol=5, frameon=False)
fig.tight_layout(rect=(0, 0, 1, 0.95), h_pad=2.5)
fig.savefig(CARPETA / SALIDA, bbox_inches="tight")
print(f"fs = {fs:.1f} Hz · pico del giro x = {f_1:.1f} Hz · {CARPETA / SALIDA}")

"""Validación del Butterworth del acelerómetro (anexo D, ensayo 03).

Firmware temporal: el hueco de a_z en la Blackbox lleva a_x a la salida del
filtro. Se compara con a_x grabado y filtrado offline con los mismos
coeficientes (h = 1 / ICM42688_ODR_HZ = 1 ms) y el mismo arranque que filtro.c.
"""
import csv
import math
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import lfilter, welch

# ESCENARIO
CSV = "2026-12-16_15-12-00-764551_imu_acc_lp15hz_balancin_blackbox.csv"
SALIDA = "2026-12-16_15-12-00_validacion_filtro_acel.pdf"
CORTE_HZ = 15
T_ESPERA_S = 5.0     # el tramo armado empieza 5 s después del armado
T_ARRANQUE_S = 0.05  # transitorio: la placa ya filtraba antes de empezar la captura

CARPETA = Path(__file__).resolve().parent
with open(CARPETA.parent / "datos" / CSV) as fp:
    filas = list(csv.DictReader(fp))
t = np.array([float(f["t_placa_ms"]) for f in filas]) / 1000.0
arm = np.array([int(f["arm"]) for f in filas])
ax_bruto = np.array([float(f["ax_g"]) for f in filas])
ax_placa = np.array([float(f["ax_filtrado_g"]) for f in filas])
fs = 1.0 / np.median(np.diff(t))
t = t - t[np.argmax(arm == 1)]  # tiempo desde el armado
armado = (arm == 1) & (t >= T_ESPERA_S)

w0 = 2.0 * math.pi * CORTE_HZ * 1e-3
alpha = math.sin(w0) / math.sqrt(2.0)
b0 = 0.5 * (1.0 - math.cos(w0)) / (1.0 + alpha)
b = [b0, 2.0 * b0, b0]
a = [1.0, -2.0 * math.cos(w0) / (1.0 + alpha), (1.0 - alpha) / (1.0 + alpha)]
ax_offline = lfilter(b, a, ax_bruto, zi=[(1.0 - b[0]) * ax_bruto[0], (b[2] - a[2]) * ax_bruto[0]])[0]
error_mg = (ax_placa - ax_offline) * 1000.0
estable = t >= t[0] + T_ARRANQUE_S

TINTA = "#24384a"
plt.rcParams.update({"font.family": "DejaVu Sans", "text.color": TINTA, "axes.labelcolor": TINTA,
                     "xtick.color": TINTA, "ytick.color": TINTA, "axes.edgecolor": "#8196a6"})
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(7.85, 5.95))

for x, color, estilo, ancho, nombre in ((ax_bruto, "#8196a6", "-", 1.0, "$a_x$ grabado, sin filtrar"),
                                        (ax_placa, "#146887", "-", 1.6, "$a_x$ filtrado en la placa"),
                                        (ax_offline, "#b65122", "--", 1.0, "$a_x$ filtrado offline")):
    f, p = welch(x[armado], fs=fs, window="hann", nperseg=1024, noverlap=512)
    ax1.plot(f, 10 * np.log10(p), estilo, color=color, lw=ancho, label=nombre)
ax1.axvline(CORTE_HZ, color=TINTA, ls=":", lw=0.8)
ax1.set_title(f"Espectro de $a_x$ armado, desde {T_ESPERA_S:g} s", loc="left", fontweight="bold")
ax1.text(0.99, 0.95, "Ref. 1 g²/Hz", transform=ax1.transAxes, ha="right", va="top", fontsize=7)
ax1.set_xlabel("Frecuencia (Hz)")
ax1.set_ylabel("Densidad espectral (dB)")
ax1.set_xlim(0, 500)
ax1.legend(loc="lower left", frameon=False, fontsize=8)

ax2.plot(t, error_mg, color="#146887", lw=0.5)
for y in (-0.5, 0.5):
    ax2.axhline(y, color=TINTA, ls=":", lw=0.8)
ax2.axvline(0.0, color=TINTA, ls="--", lw=0.8)
ax2.text(0.3, 1.6, "armado", fontsize=8)
ax2.set_title("Filtrado en la placa menos filtrado offline", loc="left", fontweight="bold")
ax2.set_xlabel("Tiempo desde el armado (s)")
ax2.set_ylabel("Diferencia (mg)")
ax2.set_xlim(t[0], t[-1])
ax2.set_ylim(-2.2, 2.2)

for ax in (ax1, ax2):
    ax.grid(color="#d9e3eb", lw=0.8)
    ax.spines[["top", "right"]].set_visible(False)
fig.tight_layout(h_pad=2.0)
fig.savefig(CARPETA / SALIDA, bbox_inches="tight")

dt = np.diff(t)
print(f"{len(t)} muestras en {t[-1] - t[0]:.2f} s · fs = {fs:.1f} Hz · salto máximo {dt.max() * 1e3:.2f} ms")
print(f"armado {t[-1]:.2f} s · arranque: diferencia inicial {error_mg[0]:.2f} mg")
print(f"tras {T_ARRANQUE_S * 1e3:.0f} ms: máx {np.abs(error_mg[estable]).max():.2f} mg · "
      f"RMS {np.sqrt(np.mean(error_mg[estable] ** 2)):.2f} mg")
print(f"armado desde {T_ESPERA_S:g} s: desv. típica a_x bruto {ax_bruto[armado].std():.3f} g · "
      f"filtrado {ax_placa[armado].std():.4f} g")

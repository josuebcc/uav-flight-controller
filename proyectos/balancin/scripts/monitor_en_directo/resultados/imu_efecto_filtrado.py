"""Efecto del filtrado en el acelerómetro y en el giro de roll (anexo D, ensayo 02).

La Blackbox graba la IMU antes de filtrar. Los filtros se aplican offline con
los coeficientes del firmware (h = 1 ms):
  - a_x: Butterworth de 2.º orden a 15 Hz (estado.c), validado contra la salida
    de la placa en la captura de 15-12-00 (0,31 mg RMS).
  - g_x: dos notch guiados por RPM y Butterworth de 25 Hz (control.c), con el
    reinicio de control_onoff() en el armado.
"""
import csv
import math
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import lfilter, welch

# ESCENARIO
CSV = "2026-12-16_14-20-54-864257_imu_acc_lp15hz_balancin_blackbox.csv"
SALIDA = "2026-12-16_14-20-54_imu_efecto_filtrado.pdf"
T_ESPERA_S = 5.0    # el tramo armado empieza 5 s después del armado
T_VENTANA_S = 20.0  # inicio de la ventana temporal, desde el armado
DURACION_S = 0.1

CARPETA = Path(__file__).resolve().parent
with open(CARPETA.parent / "datos" / CSV) as fp:
    filas = list(csv.DictReader(fp))
t = np.array([float(f["t_placa_ms"]) for f in filas]) / 1000.0
arm = np.array([int(f["arm"]) for f in filas])
ax = np.array([float(f["ax_g"]) for f in filas])
gx = np.array([float(f["gx_dps"]) for f in filas])
rpm = np.array([[float(f["rpm_m1"]), float(f["rpm_m3"])] for f in filas])
fs = 1.0 / np.median(np.diff(t))
i_arm = int(np.argmax(arm == 1))
t = t - t[i_arm]
armado = (arm == 1) & (t >= T_ESPERA_S)
ventana = (t >= T_VENTANA_S) & (t < T_VENTANA_S + DURACION_S)


def butter2(f_c):
    w0 = 2.0 * math.pi * f_c * 1e-3
    alpha = math.sin(w0) / math.sqrt(2.0)
    b0 = 0.5 * (1.0 - math.cos(w0)) / (1.0 + alpha)
    return [b0, 2.0 * b0, b0], [1.0, -2.0 * math.cos(w0) / (1.0 + alpha), (1.0 - alpha) / (1.0 + alpha)]


# Acelerómetro: Butterworth de 15 Hz desde la primera muestra, como estado.c.
b, a = butter2(15.0)
ax_f = lfilter(b, a, ax, zi=[(1.0 - b[0]) * ax[0], (b[2] - a[2]) * ax[0]])[0]

# Giro de roll: p sin bias -> notch M1 -> notch M3 -> Butterworth de 25 Hz, desde el armado.
def notch(f_0, q=5.0):
    w0 = 2.0 * math.pi * f_0 * 1e-3
    alpha = math.sin(w0) / (2.0 * q)
    n0 = 1.0 / (1.0 + alpha)
    return [n0, -2.0 * math.cos(w0) * n0, n0], [1.0, -2.0 * math.cos(w0) * n0, (1.0 - alpha) * n0]


p = gx - gx[:i_arm].mean()
a_suave = 1e-3 / (1.0 / (2.0 * math.pi * 10.0) + 1e-3)  # suavizado de f_0 a 10 Hz (1.er orden)
etapas = [notch(104.0), notch(104.0), butter2(25.0)]     # control_onoff(): f_0 = 104 Hz
estados = [[(1.0 - b[0]) * p[i_arm], (b[2] - a[2]) * p[i_arm]] for b, a in etapas]
f_0 = [104.0, 104.0]
f_suave = [104.0, 104.0]
p_notch = np.full_like(p, np.nan)
p_f = np.full_like(p, np.nan)
for i in range(i_arm, len(p)):
    for m in range(2):  # filtro_notch_actualizar_rpm()
        f_obj = rpm[i, m] / 60.0
        f_obj = 104.0 if f_obj < 60.0 else min(f_obj, 350.0)
        f_suave[m] += a_suave * (f_obj - f_suave[m])
        if abs(f_suave[m] - f_0[m]) >= 0.5:
            f_0[m] = f_suave[m]
            etapas[m] = notch(f_0[m])
    y = p[i]
    for k, ((b, a), z) in enumerate(zip(etapas, estados)):  # filtro_actualizar()
        salida = b[0] * y + z[0]
        estados[k] = [b[1] * y - a[1] * salida + z[1], b[2] * y - a[2] * salida]
        y = salida
        if k == 1:
            p_notch[i] = y
    p_f[i] = y

TINTA = "#24384a"
GRIS = "#8196a6"
plt.rcParams.update({"font.family": "DejaVu Sans", "text.color": TINTA, "axes.labelcolor": TINTA,
                     "xtick.color": TINTA, "ytick.color": TINTA, "axes.edgecolor": GRIS})
fig, ejes = plt.subplots(2, 2, figsize=(7.85, 5.95), gridspec_kw={"width_ratios": (1.6, 1)})
filas_fig = (
    ("Acelerómetro, eje x", "g", "Ref. 1 g²/Hz",
     ((ax, GRIS, 1.0, "Sin filtrar"), (ax_f, "#146887", 1.4, "Butterworth 15 Hz"))),
    ("Giróscopo, eje x (velocidad de roll)", "°/s", "Ref. 1 (°/s)²/Hz",
     ((p, GRIS, 1.0, "Sin filtrar"), (p_notch, "#117660", 1.1, "Notch por RPM"),
      (p_f, "#b65122", 1.4, "Notch + Butterworth 25 Hz"))),
)
for (titulo, unidad, ref, curvas), (izq, der) in zip(filas_fig, ejes):
    for x, color, ancho, nombre in curvas:
        f, psd = welch(x[armado], fs=fs, window="hann", nperseg=1024, noverlap=512)
        izq.plot(f, 10 * np.log10(psd), color=color, lw=ancho, label=nombre)
        der.plot((t[ventana] - T_VENTANA_S) * 1000.0, x[ventana], color=color, lw=ancho)
    izq.set_title(titulo, loc="left", fontweight="bold")
    izq.text(0.99, 0.95, ref, transform=izq.transAxes, ha="right", va="top", fontsize=7)
    izq.set_ylabel("Densidad espectral (dB)")
    izq.set_xlim(0, 500)
    izq.legend(loc="lower left", frameon=False, fontsize=7)
    der.set_ylabel(f"Señal ({unidad})")
    der.set_xlim(0, DURACION_S * 1000.0)
ejes[1, 0].set_xlabel("Frecuencia (Hz)")
ejes[1, 1].set_xlabel(f"Tiempo desde {T_VENTANA_S:g} s tras el armado (ms)")
for eje in ejes.flat:
    eje.grid(color="#d9e3eb", lw=0.8)
    eje.spines[["top", "right"]].set_visible(False)
fig.tight_layout(h_pad=2.0)
fig.savefig(CARPETA / SALIDA, bbox_inches="tight")

for nombre, x in (("a_x (g)", ax), ("a_x filtrado (g)", ax_f), ("p (°/s)", p),
                  ("p notch (°/s)", p_notch), ("p notch + BW (°/s)", p_f)):
    print(f"desv. típica armado {nombre}: {x[armado].std():.4f}")

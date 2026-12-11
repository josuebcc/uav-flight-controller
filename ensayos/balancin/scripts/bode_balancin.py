"""Bode del balancín a partir de un barrido en frecuencia (botón BARRIDO de monitor_balancin.py).

La senoidal entra por la referencia. En cada frecuencia se sacan las amplitudes complejas
de θref, θ y τref proyectando sobre e^(−jωt) un número entero de periodos, y con ellas:

    T = θ/θref   lazo cerrado: lo que se ve en la gráfica de θ
    G = θ/τref   planta (motor + barra). Se ajusta G = 1 / ((τm·s + 1)(I·s² + b·s − mgd))
    L = C·G      lazo abierto con el controlador de control.c: ωc y phase margin

G se puede medir aunque el lazo esté cerrado porque la excitación (la referencia) viene de fuera.
Si K_u del mezclador no fuese exacta, el error se lo lleva I (G solo ve τref, no el par real).
"""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.optimize import least_squares

# ESCENARIO
ARCHIVO = None          # nombre del CSV en ensayos/balancin/datos; None = el _barrido.csv más reciente
DESCARTAR = 1           # periodos iniciales de cada frecuencia que se descartan (transitorio)
# Controlador de controller/control.c: I = 7,5e-3, mgd = 0,036, wn = 3,5, zeta = 1, alpha = 0,5
KP, KI, KD, BETA = 0.2198, 0.1608, 0.0656, 0.7
TF = 1 / (2 * np.pi * 15)                       # s, filtro de la D (15 Hz)
DISENO = [0.05, 7.5e-3, 0.0, 0.036]             # tm, I, b, mgd con los que se diseñó

ENSAYO = Path(__file__).resolve().parents[1]    # ensayos/balancin/
ruta = ENSAYO / "datos" / ARCHIVO if ARCHIVO else sorted((ENSAYO / "datos").glob("*_barrido.csv"))[-1]
d = pd.read_csv(ruta)
d = d[(d.linea == "CTL") & d.f_seno_hz.notna()]

# Amplitudes complejas en cada frecuencia
f, T, G = [], [], []
for fi, g in d.groupby("f_seno_hz"):
    t = g.t_placa_ms.to_numpy() / 1000
    t0 = t[0] + DESCARTAR / fi
    n = int((t[-1] - t0) * fi)                  # periodos enteros que quedan
    k = (t >= t0) & (t < t0 + n / fi)
    e = np.exp(-2j * np.pi * fi * t[k])
    ref, th, tau = (2 * np.mean(g[c].to_numpy()[k] * e) for c in ("ref_deg", "th_deg", "tau_mNm"))
    f.append(fi)
    T.append(th / ref)
    G.append(th * np.pi / 180 / (tau / 1000))   # rad / (N·m)
f, T, G = np.array(f), np.array(T), np.array(G)
s = 2j * np.pi * f

# Ajuste de la planta: error en log|G| y en fase a la vez
planta = lambda p, s: 1 / ((p[0] * s + 1) * (p[1] * s**2 + p[2] * s - p[3]))
error = lambda p: np.concatenate([np.log(planta(p, s) / G).real, np.log(planta(p, s) / G).imag])
p = least_squares(error, DISENO, bounds=([0.005, 1e-3, 0, -0.2], [0.3, 0.1, 0.1, 0.2])).x
tm, I, b, mgd = p

# Controlador, lazo abierto y lazo cerrado (la D va sobre θ̇ filtrada; la P pesa la referencia con BETA)
C = lambda s: KP + KI / s + KD * s / (TF * s + 1)
cerrado = lambda G, s: G * (BETA * KP + KI / s) / (1 + C(s) * G)
w = np.logspace(np.log10(2 * np.pi * f.min() / 2), np.log10(2 * np.pi * f.max() * 3), 2000)
sw = 1j * w
L_fit = C(sw) * planta(p, sw)
i = np.where(np.diff(np.sign(np.abs(L_fit) - 1)))[0][-1]
wc, pm = w[i], 180 + np.angle(L_fit[i], deg=True)
print(f"{ruta.name}: τm = {tm * 1000:.1f} ms, I = {I * 1e3:.2f}e-3 kg·m², b = {b * 1e3:.2f}e-3, "
      f"mgd = {mgd:.3f} N·m/rad, ωc = {wc:.1f} rad/s, PM = {pm:.0f}°")

# Figuras: filas T, G, L; columnas módulo y fase. Cada fase se dibuja en [alto − 360°, alto)
# para que no salte de +180° a −180°.
fase = lambda x, alto: (np.angle(x, deg=True) - alto) % 360 + alto - 360
fig, ax = plt.subplots(3, 2, figsize=(12, 10), sharex=True)
filas = [("T = θ/θref", 90, T, cerrado(planta(p, sw), sw), cerrado(planta(DISENO, sw), sw)),
         ("G = θ/τref (rad/N·m)", 0, G, planta(p, sw), planta(DISENO, sw)),
         ("L = C·G", 0, C(s) * G, L_fit, C(sw) * planta(DISENO, sw))]
for (nombre, alto, medido, ajuste, diseno), (a_mod, a_fase) in zip(filas, ax):
    a_mod.loglog(2 * np.pi * f, np.abs(medido), "o", label="medido")
    a_mod.loglog(w, np.abs(ajuste), label="modelo ajustado")
    a_mod.loglog(w, np.abs(diseno), "--", label="modelo de diseño")
    a_fase.semilogx(2 * np.pi * f, fase(medido, alto), "o")
    a_fase.semilogx(w, fase(ajuste, alto))
    a_fase.semilogx(w, fase(diseno, alto), "--")
    a_mod.set_ylabel(f"|{nombre}|")
    a_fase.set_ylabel(f"∠{nombre.split(' (')[0]} (°)")
ax[0, 0].legend()
ax[0, 0].set_title(f"τm = {tm * 1000:.0f} ms (banco: 48,7 ms)   I = {I * 1e3:.1f}e-3 kg·m²   mgd = {mgd:.3f} N·m/rad")
ax[2, 0].axhline(1, color="k", lw=0.8)
ax[2, 0].axvline(wc, color="k", lw=0.8)
ax[2, 1].axhline(-180, color="k", lw=0.8)
ax[2, 1].axvline(wc, color="k", lw=0.8)
ax[2, 1].set_title(f"ωc = {wc:.1f} rad/s   PM = {pm:.0f}°")
for a in ax[2]:
    a.set_xlabel("ω (rad/s)")
for a in ax.flat:
    a.grid(True, which="both", alpha=0.3)
fig.suptitle(ruta.name)
fig.tight_layout()
(ENSAYO / "figuras").mkdir(exist_ok=True)
fig.savefig(ENSAYO / "figuras" / ruta.with_suffix(".png").name, dpi=150)
plt.show()

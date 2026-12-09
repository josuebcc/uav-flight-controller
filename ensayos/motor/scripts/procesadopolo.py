"""Constante de tiempo del motor a partir de los ensayos de escalones (paso 20 y 40 DShot).

Para cada escalón (p. ej. 900 ↔ 940):
  1. Se promedian las 3 repeticiones de la subida y las 3 de la bajada.
  2. Cada respuesta media se normaliza: 0 = ω antes del cambio, 1 = ω final.
  3. Se hace la media de subida y bajada normalizadas y se le ajusta 1 − e^(−t/τ).
τ_m es la media de las τ de todos los escalones, y el polo del motor es −1/τ_m.

    constantes_tiempo_punto_trabajo.pdf  τ de cada escalón y polo final
    respuestas_normalizadas.pdf          respuesta normalizada de cada transición: paso × sentido
"""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import curve_fit

# ESCENARIO
PASOS = (20, 40)
ANTES, DESPUES = 0.2, 0.8        # s de señal antes y después de cada cambio de consigna
INICIO_FINAL = 0.4               # s; desde aquí la ω ya es la final (se promedia hasta DESPUES)
DT = 0.001                       # s, malla común para promediar las repeticiones
CARPETA = Path(__file__).resolve().parents[1]   # ensayos/motor/, con datos/ y figuras/
CARPETA_MEMORIA = CARPETA.parents[1] / "memoria_TFM/capitulos/anexos/figuras"

plt.rcParams.update({"font.size": 12, "pdf.fonttype": 42,
                     "axes.grid": True, "grid.alpha": 0.3})


def primer_orden(t, tau):
    """Respuesta normalizada de primer orden: 0 antes de t = 0 y 1 − e^(−t/τ) después."""
    return 1 - np.exp(-np.maximum(t, 0) / tau)


def guardar(figura, nombre):
    (CARPETA / "figuras").mkdir(exist_ok=True)
    figura.savefig(CARPETA / "figuras" / f"{nombre}.png", dpi=160)
    figura.savefig(CARPETA / "figuras" / f"{nombre}.pdf")
    figura.savefig(CARPETA_MEMORIA / f"{nombre}.pdf")


# 1. RESPUESTA MEDIA NORMALIZADA DE CADA TRANSICIÓN
t = np.arange(-ANTES, DESPUES, DT)   # tiempo relativo al cambio de consigna
# normalizada[paso][(u_ini, u_fin)] = media de las 3 repeticiones, normalizada, sobre t
normalizada = {}
for paso in PASOS:
    datos = np.genfromtxt(CARPETA / "datos" / f"escalones_paso{paso}.csv", delimiter=",",
                          names=True, usecols=("tiempo_s", "gas", "rpm"))
    tiempo, u, w = datos["tiempo_s"], datos["gas"], datos["rpm"] * 2 * np.pi / 60

    # Repeticiones de cada transición: ω alrededor del cambio, leída en los instantes t
    repeticiones = {}
    for i in np.flatnonzero(np.diff(u)) + 1:      # i = primera fila con la consigna nueva
        if u[i - 1] < 48 or u[i] < 48:            # fuera el arranque y la parada (DShot 0)
            continue
        transicion = (int(u[i - 1]), int(u[i]))
        repeticiones.setdefault(transicion, []).append(np.interp(tiempo[i] + t, tiempo, w))

    normalizada[paso] = {}
    for transicion, lista in repeticiones.items():
        w_media = np.mean(lista, axis=0)
        w_inicial = np.mean(w_media[t < 0])                 # velocidad antes del cambio
        w_final = np.mean(w_media[t >= INICIO_FINAL])       # velocidad ya estabilizada
        # En la bajada w_final < w_inicial: el cociente también va de 0 a 1
        normalizada[paso][transicion] = (w_media - w_inicial) / (w_final - w_inicial)

# 2. τ DE CADA ESCALÓN: AJUSTE A LA MEDIA DE SUBIDA Y BAJADA NORMALIZADAS
# Solo escalones de amplitud nominal (fuera los de 20 DShot en los extremos del ensayo de paso 40)
# respuesta[paso][(a, b)] y tau_escalon[paso][(a, b)], con a < b
respuesta = {}
tau_escalon = {}
print("Escalón         | τ (ms)")
for paso in PASOS:
    respuesta[paso] = {}
    tau_escalon[paso] = {}
    for (a, b) in normalizada[paso]:
        if b - a != paso:
            continue
        respuesta[paso][(a, b)] = (normalizada[paso][(a, b)] + normalizada[paso][(b, a)]) / 2
        (tau,), _ = curve_fit(primer_orden, t, respuesta[paso][(a, b)], p0=(0.05,))
        tau_escalon[paso][(a, b)] = tau
        print(f"{paso}: {a} ↔ {b:<4d} | {tau * 1000:6.1f}")
    print(f"Media del paso {paso}: {np.mean(list(tau_escalon[paso].values())) * 1000:.1f} ms")

# τ final = media de los τ de todos los escalones; el polo del motor es −1/τ
tau_m = np.mean([tau for paso in PASOS for tau in tau_escalon[paso].values()])
polo = -1 / tau_m
print(f"\nτ_m = {tau_m * 1000:.1f} ms  →  polo = {polo:.1f} rad/s")

# FIGURA 1: τ de cada escalón
# Cada escalón es una barra horizontal entre sus dos consignas (p. ej. de 900 a 940),
# dibujada como un punto central ± medio paso, con topes en los extremos.
fig, eje = plt.subplots(figsize=(9, 5), layout="constrained")
for paso, color in zip(PASOS, ("tab:blue", "tab:orange")):
    taus_ms = [tau * 1000 for tau in tau_escalon[paso].values()]
    centros = [(a + b) / 2 for (a, b) in tau_escalon[paso]]
    eje.errorbar(centros, taus_ms, xerr=paso / 2, fmt="none", color=color,
                 elinewidth=3, capsize=6, capthick=2, label=f"Escalones de {paso} DShot")
eje.axhline(tau_m * 1000, color="black", linestyle=":", linewidth=1.5,
            label=rf"$\tau_m$ = {tau_m * 1000:.1f} ms  →  polo = {polo:.1f} rad/s")
eje.set_xlabel("Consigna DShot")
eje.set_ylabel(r"$\tau_m$ (ms)")
eje.set_ylim(bottom=0)
eje.legend(fontsize=10, loc="lower left")
eje.set_title("Constante de tiempo del motor en cada escalón (media de subida y bajada)")
guardar(fig, "constantes_tiempo_punto_trabajo")

# FIGURA 2: respuesta normalizada de cada transición, subidas y bajadas por separado (2×2)
# Filas: paso 20 y paso 40. Columnas: subida y bajada. Cada transición se ajusta por separado
# para comprobar que subida y bajada tienen la misma τ (y que se pueden promediar).
# El color de cada curva indica la consigna media del escalón (barra de color a la derecha).
t_ms = t * 1000
fig, ejes = plt.subplots(2, 2, figsize=(11, 7.5), sharex=True, sharey=True, layout="constrained")
escala = plt.Normalize(790, 1030)          # consignas medias de 780 ↔ 800 a 1020 ↔ 1040
print("\nAjuste de cada transición por separado")
for fila, paso in enumerate(PASOS):
    for columna, sentido in enumerate(("subida", "bajada")):
        eje = ejes[fila, columna]
        taus = []
        for (a, b), curva in normalizada[paso].items():
            es_subida = b > a
            if abs(b - a) != paso or es_subida != (sentido == "subida"):
                continue
            (tau,), _ = curve_fit(primer_orden, t, curva, p0=(0.05,))
            taus.append(tau)
            eje.plot(t_ms, curva, color=plt.cm.viridis(escala((a + b) / 2)), linewidth=0.8)
        tau_medio = np.mean(taus)
        print(f"Paso {paso}, {sentido}: τ medio = {tau_medio * 1000:.1f} ms ({len(taus)} transiciones)")
        eje.plot(t_ms, primer_orden(t, tau_medio), "k--", linewidth=2,
                 label=f"Primer orden con τ medio = {tau_medio * 1000:.1f} ms")
        eje.axvline(0, color="gray", linestyle="--", linewidth=1)
        eje.set_xlim(t_ms[0], t_ms[-1])
        eje.set_title(f"Escalones de {paso} DShot · {sentido}")
        eje.legend(loc="lower right")
    ejes[fila, 0].set_ylabel("Respuesta normalizada")
for eje in ejes[1]:
    eje.set_xlabel(r"$t$ (ms)")
fig.colorbar(plt.cm.ScalarMappable(escala, "viridis"), ax=ejes, label="Consigna media (DShot)")
fig.suptitle("Respuesta normalizada de cada transición (media de 3 realizaciones)")
guardar(fig, "respuestas_normalizadas")

plt.show()

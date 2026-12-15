"""Identificación de la planta del balancín (I, b, mgd) a partir de la telemetría.

Usa los CSV que graba el monitor (línea T, 100 Hz por Bluetooth), mejor con el ensayo de
identificación (senoidal a varias frecuencias). Cuaderno: "Identificación de la planta".

Modelo (ángulo φ = roll, φ̇ = p del giróscopo, d > 0 con el CM bajo el eje):

    I·φ̈ = τ − b·φ̇ − mgd·sin φ − c   →   τ = I·φ̈ + b·φ̇ + mgd·sin φ + c

c es un par constante en cada tramo armado. Recoge dos cosas que no se pueden separar:
  - el desequilibrio de la barra (y de empuje entre motores), y
  - un offset φ₀ de la IMU (roll medido = real + φ₀): mgd·sin(φ − φ₀) ≈ mgd·sin φ − mgd·φ₀.
Sin c, ese par se cuela en I, b y mgd cuando la media de roll no es cero.

Pasos:
  1. Tramos armados del CSV en SI, interpolados a un paso uniforme para el filtrado.
  2. Par estimado: τ_ref retrasado d (retardo puro sin modelar) y pasado
     por el polo del motor, τ_m·τ̇ = τ_ref(t − d) − τ.
  3. Mismo filtro de fase cero (Butterworth, filtfilt) en τ, φ̇ y sin φ.
  4. φ̈ filtrada = derivada (diferencia central) de φ̇ filtrada.
  5. Mínimos cuadrados: F{τ} = [F{φ̈}  F{φ̇}  F{sin φ}  1_tramo…]·[I  b  mgd  c_tramo…]ᵀ.
     El retardo d se elige barriendo de 0 a 150 ms: el de menor residuo (o se fija con --retardo).
     Un retardo sin modelar hace que b salga negativa (el ajuste lo compensa con "anti-amortiguamiento").
  6. Validación: número de condición, R², residuos, polos y, con varios
     CSV, el ajuste de cada uno por separado (repetibilidad).

Uso (desde la raíz del repo, con el .venv activado):
    python proyectos/balancin/scripts/identificacion/identificar_planta.py datos1.csv [datos2.csv ...]
"""
import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import butter, filtfilt

# ---------------------------------------------------------------- Parámetros
TAU_M = 0.048        # constante de tiempo del motor [s] (medida)
F_CORTE = 5.0        # corte del filtro de fase cero [Hz]: por encima de la excitación (≤ 1,5 Hz)
RECORTE_S = 0.5      # se descarta al principio y al final de cada tramo (transitorio del filtro) [s]
PENDIENTES_EMPUJE = {920: 4.88e-3, 1200: 5.55e-3}  # [N/DShot]
TRAMO_MIN_S = 3.0    # tramos armados más cortos se ignoran [s]
HUECO_MAX_S = 0.1    # no interpolar a través de una pérdida prolongada de telemetría
RETARDOS_S = np.arange(0.0, 0.1501, 0.005)  # retardos puros que se prueban [s]
CARPETA_RESULTADOS = Path(__file__).resolve().parent / "resultados"

# ---------------------------------------------------------------- 1. Datos
def leer_tramos(ruta):
    """Lee un CSV del monitor y devuelve los tramos armados en unidades SI."""
    columnas = ("t_placa_ms", "arm", "roll_deg", "p_dps", "tau_Nm")
    datos = np.genfromtxt(ruta, delimiter=",", names=True, usecols=columnas, ndmin=1)
    if not len(datos):
        return []
    salto = np.diff(datos["t_placa_ms"]) / 1000.0
    cortes = np.flatnonzero((np.diff(datos["arm"]) != 0) | (salto < 0) | (salto > HUECO_MAX_S)) + 1
    tramos = []
    for grupo in np.split(datos, cortes):
        if grupo["arm"][0] != 1:
            continue
        t, primeras = np.unique(grupo["t_placa_ms"] / 1000.0, return_index=True)
        if t[-1] - t[0] >= TRAMO_MIN_S:
            paso = np.median(np.diff(t))
            uniforme = np.arange(t[0], t[-1], paso)
            g = grupo[primeras]
            tramos.append({
                "t": uniforme,
                "phi": np.deg2rad(np.interp(uniforme, t, g["roll_deg"])),
                "phi_dot": np.deg2rad(np.interp(uniforme, t, g["p_dps"])),
                "tau_Nm": np.interp(uniforme, t, g["tau_Nm"]),
            })
    return tramos


# ---------------------------------------------------------------- 2. Par real
def par_motor(t, tau_ref, tau_m=TAU_M, retardo=0.0):
    """τ_ref retrasado `retardo` s y pasado por el polo del motor (discretización exacta con ZOH).

    τ_{k+1} = a_k·τ_k + (1 − a_k)·τ_ref(t_k − d),   a_k = exp(−(t_{k+1} − t_k)/τ_m)
    """
    if retardo > 0:
        # τ_ref(t − d) por interpolación; al principio se repite el primer valor
        # (cae dentro del RECORTE_S que se descarta, siempre que d < RECORTE_S).
        tau_ref = np.interp(t - retardo, t, tau_ref)
    tau = np.empty_like(tau_ref)
    tau[0] = tau_ref[0]
    a = np.exp(-np.diff(t) / tau_m)
    for k in range(len(tau) - 1):
        tau[k + 1] = a[k] * tau[k] + (1 - a[k]) * tau_ref[k]
    return tau


# ---------------------------------------------------------------- 3 y 4. Filtrado y derivada
def regresion_tramo(g, retardo, tau_max):
    """Devuelve (H, y, t) de un tramo: filas de la regresión F{τ} = H·θ (sin la columna de c)."""
    t = g["t"]
    fs = 1.0 / np.median(np.diff(t))               # frecuencia de muestreo [Hz]
    b_f, a_f = butter(2, F_CORTE / (fs / 2))       # Butterworth de orden 2

    def F(x):                                      # el MISMO filtro para todas las señales
        return filtfilt(b_f, a_f, x)

    tau = par_motor(t, g["tau_Nm"], retardo=retardo)
    tau_f = F(tau)
    phi_dot_f = F(g["phi_dot"])
    sin_f = F(np.sin(g["phi"]))
    phi_ddot_f = np.gradient(phi_dot_f, t)         # diferencia central: F{φ̈} = d/dt F{φ̇}

    # Fuera los extremos (transitorio del filtro) y las muestras saturadas:
    valido = (t - t[0] > RECORTE_S) & (t[-1] - t > RECORTE_S)
    valido &= np.abs(g["tau_Nm"]) < 0.99 * tau_max

    H = np.column_stack([phi_ddot_f, phi_dot_f, sin_f])[valido]
    return H, tau_f[valido], t[valido]


# ---------------------------------------------------------------- 5. Mínimos cuadrados
def con_constantes(partes):
    """Une los tramos [(H, y, t), …] y añade una columna de unos por tramo (su par constante c)."""
    partes = [p for p in partes if len(p[1])]
    if not partes:
        raise ValueError("ningún tramo tiene muestras válidas fuera de saturación")
    H = np.vstack([p[0] for p in partes])
    unos = np.zeros((len(H), len(partes)))
    fila = 0
    for j, p in enumerate(partes):
        unos[fila:fila + len(p[0]), j] = 1.0
        fila += len(p[0])
    y = np.concatenate([p[1] for p in partes])
    t = np.concatenate([p[2] for p in partes])
    return np.hstack([H, unos]), y, t


def ajustar(H, y):
    """θ = [I, b, mgd, c_1…c_n] por mínimos cuadrados, con su número de condición y R²."""
    theta, *_ = np.linalg.lstsq(H, y, rcond=None)
    e = y - H @ theta                               # residuos
    energia = np.sum((y - y.mean())**2)
    if energia <= np.finfo(float).eps:
        raise ValueError("el par de excitación es constante")
    r2 = 1 - np.sum(e**2) / energia
    # Columnas normalizadas por su valor eficaz (no por σ: la de unos tiene σ = 0 con un solo tramo)
    rms = np.sqrt(np.mean(H**2, axis=0))
    kappa = np.linalg.cond(H / rms) if np.all(rms > 0) else np.inf
    return theta, r2, kappa


def barrer_retardo(tramos, tau_max):
    """Ajusta con cada retardo de RETARDOS_S y devuelve el de menor residuo (y la tabla del barrido)."""
    tabla = []
    for d in RETARDOS_S:
        H, y, _ = con_constantes([regresion_tramo(g, d, tau_max) for g in tramos])
        theta, r2, _ = ajustar(H, y)
        tabla.append((d, r2, theta))
    mejor = max(tabla, key=lambda fila: fila[1])  # mayor R² = menor residuo (mismos datos)
    return mejor[0], tabla


def resumen(nombre, theta, r2, kappa, n, retardo):
    I, b, mgd, c = theta[0], theta[1], theta[2], theta[3:]
    print(f"{nombre}\n  muestras {n},  retardo d = {1000 * retardo:.0f} ms,  κ = {kappa:.1f},  R² = {r2:.3f}")
    print(f"  I   = {I:.3e} kg·m²")
    print(f"  b   = {b:.4f} N·m·s/rad")
    print(f"  mgd = {mgd:.4f} N·m (positivo para gravedad restauradora)")
    cs = ", ".join(f"{1000 * x:+.1f}" for x in c)
    print(f"  c   = {cs} mN·m  (por tramo)")
    if mgd != 0:
        offsets = ", ".join(f"{np.degrees(-x / mgd):+.1f}°" for x in c)
        print(f"        si todo c fuese offset de la IMU: φ₀ = {offsets}")
    if I > 0:
        polos = np.roots([I, b, mgd])
        estabilidad = "estable" if np.all(polos.real < 0) else "sin estabilidad asintótica"
        print(f"  polos mecánicos = {', '.join(f'{p:.4g}' for p in polos)} s⁻¹ ({estabilidad})")
    else:
        print("  Inercia no positiva: revisa la excitación y el signo del par.")


# ---------------------------------------------------------------- 6. Validación (gráfica)
def dibujar(t, y, H, theta, ruta_png):
    """Par 'medido' F{τ} frente al que predice el modelo H·θ, y los residuos."""
    y_hat = H @ theta
    fig, ax = plt.subplots(2, 1, figsize=(7.2, 4.5), sharex=True)
    t0 = t - t[0]
    ax[0].plot(t0, 1000 * y, lw=0.8, label="F{τ} (motor)")
    ax[0].plot(t0, 1000 * y_hat, lw=0.8, ls="--", label="modelo H·θ")
    ax[0].set_ylabel("Par (mN·m)")
    ax[0].legend(loc="upper right", ncol=2, frameon=False)
    ax[1].plot(t0, 1000 * (y - y_hat), lw=0.6, color="0.3")
    ax[1].set_ylabel("Residuo (mN·m)")
    ax[1].set_xlabel("Tiempo (s, muestras válidas concatenadas)")
    fig.tight_layout()
    fig.savefig(ruta_png, dpi=200)
    plt.close(fig)


# ---------------------------------------------------------------- Programa
def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("csv", nargs="+", type=Path, help="CSV del monitor (línea T)")
    parser.add_argument("--u0", type=int, choices=PENDIENTES_EMPUJE, default=920,
                        help="punto de trabajo DShot (por defecto 920)")
    parser.add_argument("--retardo", type=float, metavar="MS",
                        help="retardo puro fijo en ms (por defecto se barre de 0 a 150 ms)")
    args = parser.parse_args()
    tau_max = 2 * 0.175 * PENDIENTES_EMPUJE[args.u0] * 120

    tramos_por_csv = {}
    for ruta in args.csv:
        tramos = leer_tramos(ruta)
        if not tramos:
            print(f"{ruta.name}: sin tramos armados de ≥ {TRAMO_MIN_S:g} s, se ignora")
            continue
        tramos_por_csv[ruta] = tramos
    if not tramos_por_csv:
        return
    todos = [g for tramos in tramos_por_csv.values() for g in tramos]

    # Retardo: fijo o el de menor residuo con todos los datos juntos.
    if args.retardo is not None:
        retardo = args.retardo / 1000.0
    else:
        retardo, tabla = barrer_retardo(todos, tau_max)
        print("Barrido del retardo (todos los CSV):")
        for d, r2_d, th in tabla[::2]:  # cada 10 ms
            print(f"  d = {1000 * d:3.0f} ms   R² = {r2_d:.4f}   I = {th[0]:.2e}   b = {th[1]:+.4f}   mgd = {th[2]:.4f}")
        print(f"  → menor residuo con d = {1000 * retardo:.0f} ms\n")

    if len(tramos_por_csv) > 1:                     # repetibilidad: cada CSV por separado
        for ruta, tramos in tramos_por_csv.items():
            H, y, _ = con_constantes([regresion_tramo(g, retardo, tau_max) for g in tramos])
            resumen(ruta.name, *ajustar(H, y), len(y), retardo)

    H, y, t = con_constantes([regresion_tramo(g, retardo, tau_max) for g in todos])
    theta, r2, kappa = ajustar(H, y)
    resumen("Ajuste con todos los CSV" if len(tramos_por_csv) > 1 else args.csv[0].name,
            theta, r2, kappa, len(y), retardo)
    if kappa > 30:
        print("  Aviso: κ alto → columnas casi proporcionales: hace falta más excitación (más frecuencias)")

    CARPETA_RESULTADOS.mkdir(exist_ok=True)
    ruta_png = CARPETA_RESULTADOS / f"{args.csv[0].stem}_ajuste.png"
    dibujar(t, y, H, theta, ruta_png)
    print(f"Gráfica: {ruta_png}")


if __name__ == "__main__":
    main()

"""Figuras del banco de empuje para la memoria: una figura por gráfica, cada una en su PDF.

    empuje_omega.pdf          T frente a ω con la parábola T = c_T·ω²
    empuje_omega_residuo.pdf  residuo del ajuste anterior
    empuje_dshot.pdf          T frente a la consigna DShot u con el ajuste polinómico T(u)
    empuje_lineal.pdf         T en el rango de los escalones con la recta tangente en u0
"""

import locale
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

# ESCENARIO
ARCHIVO = "barrido_dshot_w_T.csv"
GRADO = 4                   # grado del polinomio T(u) · 3
U0 = 920                    # consigna de trabajo para el polo · 1000
RANGO = (780, 1040)         # consignas de los escalones · (860, 980): ±12 % de empuje
ENSAYO = Path(__file__).resolve().parents[1]   # ensayos/motor/
ruta = ENSAYO / "datos" / ARCHIVO
CARPETA_FIGURAS = ENSAYO.parents[1] / "memoria_TFM/capitulos/anexos/figuras"
TAMANO = (6, 4)             # pulgadas: a 0,8\textwidth queda con letra legible

plt.rcParams.update({"font.size": 11, "font.family": "serif", "mathtext.fontset": "cm",
                     "axes.grid": True, "grid.alpha": 0.3,
                     "axes.formatter.use_locale": True})   # ejes con la coma decimal del locale
locale.setlocale(locale.LC_NUMERIC, "es_ES.UTF-8")
locale._override_localeconv["thousands_sep"] = ""      # sin punto de miles: 1000, no 1.000
coma = lambda x, d: f"{x:.{d}f}".replace(".", "{,}")   # número con d decimales y coma, para $...$

# Datos: una fila por escalón (medias de la segunda mitad de cada escalón)
datos = np.genfromtxt(ruta, delimiter=",", names=True, dtype=None, encoding="utf-8",
                      usecols=("dshot", "sentido", "rpm_media", "empuje_medio_N"))
datos = datos[datos["dshot"] >= 48]            # fuera la parada final (DShot 0)
dshot = datos["dshot"]
w = datos["rpm_media"] * 2 * np.pi / 60        # rad/s
T = datos["empuje_medio_N"]                    # N
subida = datos["sentido"] == "subida"
bajada = datos["sentido"] == "bajada"

# Ajuste T = c_T·ω² (mínimos cuadrados sin término independiente)
c_T = np.sum(T * w**2) / np.sum(w**4)
residuo = T - c_T * w**2
r2 = 1 - np.sum(residuo**2) / np.sum((T - T.mean()) ** 2)
rmse = np.sqrt(np.mean(residuo**2))
error_c_T = np.sqrt(np.sum(residuo**2) / (len(T) - 1) / np.sum(w**4))   # error típico de c_T
print(f"T = c_T·ω²:  c_T = {c_T:.4e} ± {error_c_T:.1e} N/(rad/s)²,  R² = {r2:.5f},  "
      f"RMSE = {rmse:.3f} N")

# Ajuste polinómico T(u) y su derivada K_u = dT/du
coef = np.polyfit(dshot, T, GRADO)
coef_K = np.polyder(coef)                      # coeficientes de la derivada del polinomio
T_0 = np.polyval(coef, U0)
K_u = np.polyval(coef_K, U0)
print(f"u0 = {U0}:  T = {T_0:.3f} N,  K_u = {K_u * 1e3:.2f} mN/DShot")

# Medidas en el rango de los escalones: un punto por consigna, media de subida y bajada
en_rango = (dshot >= RANGO[0]) & (dshot <= RANGO[1])
u_med = np.sort(dshot[en_rango & subida])
T_sub = T[en_rango & subida][np.argsort(dshot[en_rango & subida])]
T_baj = T[en_rango & bajada][np.argsort(dshot[en_rango & bajada])]   # la bajada va de mayor a menor
T_med = (T_sub + T_baj) / 2

# Recta tangente en u0: T ≈ T_0 + K_u·(u − u0); error frente a las medidas del rango
error = T_0 + K_u * (u_med - U0) - T_med
print(f"Rango {RANGO[0]}-{RANGO[1]}:  T = {T_med[0]:.2f} a {T_med[-1]:.2f} N "
      f"({(T_med[0] - T_0) / T_0 * 100:+.0f} % / {(T_med[-1] - T_0) / T_0 * 100:+.0f} % de T_0)")
print(f"Error de la recta frente a las medidas: máx {abs(error).max():.3f} N,  "
      f"diferencia subida-bajada: media {abs(T_sub - T_baj).mean():.3f} N, "
      f"máx {abs(T_sub - T_baj).max():.3f} N")

# FIGURA 1: T frente a ω
fig, ax = plt.subplots(figsize=TAMANO)
ax.plot(w[subida], T[subida], ".", label="subida")
ax.plot(w[bajada], T[bajada], ".", label="bajada")
w_curva = np.linspace(0, w.max(), 200)
ax.plot(w_curva, c_T * w_curva**2, "k-", label=r"$T = c_T\,\omega^2$")
ax.set_xlabel(r"$\omega$ (rad/s)")
ax.set_ylabel(r"$T$ (N)")
ax.legend(loc="lower right")
texto = (r"$T = c_T\,\omega^2$" "\n"
         rf"$c_T = ({coma(c_T * 1e6, 3)} \pm {coma(error_c_T * 1e6, 3)})\times10^{{-6}}$ N/(rad/s)$^2$" "\n"
         rf"$R^2 = {coma(r2, 4)}$")
ax.text(0.04, 0.96, texto, transform=ax.transAxes, va="top",
        bbox={"boxstyle": "round", "facecolor": "white", "alpha": 0.9})   # esquina superior izquierda
fig.savefig(CARPETA_FIGURAS / "empuje_omega.pdf", bbox_inches="tight")


# FIGURA 2: T frente a la consigna DShot con el ajuste polinómico
fig, ax = plt.subplots(figsize=TAMANO)
ax.plot(dshot[subida], T[subida], ".", label="subida")
ax.plot(dshot[bajada], T[bajada], ".", label="bajada")
u_curva = np.linspace(dshot.min(), dshot.max(), 200)
ax.plot(u_curva, np.polyval(coef, u_curva), "k-", label=f"polinomio de grado {GRADO}")
ax.axvline(U0, color="gray", linestyle="--", label=rf"$u_0 = {U0}$")
ax.set_xlabel(r"Consigna DShot $u$")
ax.set_ylabel(r"$T$ (N)")
ax.legend()
fig.savefig(CARPETA_FIGURAS / "empuje_dshot.pdf", bbox_inches="tight")

# FIGURA 3: T en el rango de los escalones con la recta tangente en u0
# (la barra va de la medida de subida a la de bajada)
fig, ax = plt.subplots(figsize=TAMANO)
ax.errorbar(u_med, T_med, yerr=abs(T_sub - T_baj) / 2, fmt="o", markersize=3,
            capsize=2, label="media de subida y bajada")
u_rango = np.linspace(RANGO[0], RANGO[1], 100)
ax.plot(u_rango, np.polyval(coef, u_rango), "k-", label=f"polinomio de grado {GRADO}")
ax.plot(u_rango, T_0 + K_u * (u_rango - U0), "r--", label=rf"recta tangente en $u_0 = {U0}$")
ax.plot(U0, T_0, "ko")
ax.set_xlabel(r"Consigna DShot $u$")
ax.set_ylabel(r"$T$ (N)")
ax.legend(loc="lower right")
texto = (rf"$T(u_0) = {coma(T_0, 2)}$ N" "\n"
         rf"$K_u(u_0) = {coma(K_u * 1e3, 2)}$ mN/DShot")
ax.text(0.04, 0.96, texto, transform=ax.transAxes, va="top",
        bbox={"boxstyle": "round", "facecolor": "white", "alpha": 0.9})   # esquina superior izquierda
fig.savefig(CARPETA_FIGURAS / "empuje_lineal.pdf", bbox_inches="tight")

plt.show()

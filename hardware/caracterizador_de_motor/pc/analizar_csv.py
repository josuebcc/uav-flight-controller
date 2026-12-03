import argparse
import csv
import tkinter as tk
from tkinter import filedialog
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from archivos_ensayo import CARPETA_DATOS


def seleccionar_csv():
    """Abre el selector en la carpeta de ensayos del banco."""
    root = tk.Tk()
    root.withdraw()
    ruta = filedialog.askopenfilename(
        title="Selecciona el CSV de lecturas del ensayo",
        filetypes=[("Archivos CSV", "*.csv"), ("Todos los archivos", "*.*")],
        initialdir=str(CARPETA_DATOS),
    )
    root.destroy()
    return ruta


def cargar_lecturas(ruta_csv):
    """Carga lecturas con csv y NumPy; rechaza resúmenes y filas no numéricas."""
    columnas = {nombre: [] for nombre in ('tiempo_s', 'gas', 'rpm', 'voltaje_V', 'fuerza_N', 'ensayo_fase')}
    with Path(ruta_csv).open(newline='', encoding='utf-8-sig') as archivo:
        lector = csv.DictReader(archivo)
        necesarias = {'tiempo_s', 'gas', 'rpm'}
        if not necesarias.issubset(lector.fieldnames or []):
            raise ValueError("Selecciona un CSV de lecturas, terminado en _lecturas.csv; un resumen no contiene los transitorios.")
        for fila in lector:
            try:
                t, gas, rpm = (float(fila[c]) for c in ('tiempo_s', 'gas', 'rpm'))
            except (TypeError, ValueError):
                continue
            if not np.all(np.isfinite([t, gas, rpm])):
                continue
            for campo, valor in [('tiempo_s', t), ('gas', int(gas)), ('rpm', rpm)]:
                columnas[campo].append(valor)
            for campo in ('voltaje_V', 'fuerza_N'):
                try:
                    valor = float(fila.get(campo, ''))
                except (TypeError, ValueError):
                    valor = np.nan
                columnas[campo].append(valor)
            columnas['ensayo_fase'].append(fila.get('ensayo_fase') or '')
    if not columnas['tiempo_s']:
        raise ValueError("El CSV no contiene lecturas válidas.")
    datos = {campo: np.asarray(valores) for campo, valores in columnas.items()}
    if np.any(np.diff(datos['tiempo_s']) < 0):
        raise ValueError("El tiempo retrocede en el CSV; revisa la sesión antes de ajustar el modelo.")
    return datos


def ajustar_primer_orden(t, y):
    """
    Ajusta y(t) = K * (1 - exp(-(t - L) / tau)) mediante búsqueda rápida en rejilla
    sobre tau y retardo L + regresión lineal exacta para K (sin depender de scipy).
    """
    k_est = float(np.mean(y[-max(10, len(y) // 5):]))
    if k_est <= 0:
        return k_est, np.nan, np.nan

    # Estimación rápida al 63.2% como referencia
    idx_63 = np.where(y >= 0.632 * k_est)[0]
    tau_63 = float(t[idx_63[0]]) if len(idx_63) > 0 else 0.060

    taus = np.geomspace(0.005, 0.800, 160)   # 5 ms a 800 ms
    retardos = np.linspace(0.0, 0.040, 41)  # 0 ms a 40 ms en pasos de 1 ms

    mejor_err = np.inf
    mejor_params = (k_est, tau_63, 0.0)

    # Limitar el ajuste a los primeros 600 ms donde está la dinámica transitoria
    mask = t <= min(0.600, t[-1])
    t_fit = t[mask]
    y_fit = y[mask]

    for L in retardos:
        dt = np.maximum(0.0, t_fit - L)
        # Matriz (N_taus, N_puntos): f = 1 - exp(-dt / tau)
        F = 1.0 - np.exp(-dt[None, :] / taus[:, None])
        denom = np.sum(F * F, axis=1)
        valid = denom > 1e-12
        K_vec = np.zeros_like(taus)
        K_vec[valid] = (F[valid] @ y_fit) / denom[valid]
        pred = K_vec[:, None] * F
        err = np.mean((y_fit[None, :] - pred) ** 2, axis=1)
        idx = int(np.argmin(err))
        if err[idx] < mejor_err:
            mejor_err = float(err[idx])
            mejor_params = (float(K_vec[idx]), float(taus[idx]), float(L))

    return mejor_params  # (K, tau_s, L_s)


def analizar_csv(ruta_csv, centro_dshot=920, radio_local=50, mostrar=True):
    df = cargar_lecturas(ruta_csv)

    # Detectar los mismos bloques de consigna sin depender de pandas.
    limites = np.r_[0, np.flatnonzero(np.diff(df['gas'])) + 1, len(df['gas'])]
    bloques = [{campo: valores[inicio:fin] for campo, valores in df.items()}
               for inicio, fin in zip(limites[:-1], limites[1:])]

    if len(bloques) < 3:
        raise ValueError("El CSV tiene muy pocos escalones para identificar el polo.")

    t_grid = np.arange(0.0, 0.750, 0.001)  # Ventana de 750 ms a 1 ms de resolución
    curvas = {
        "subida_global": [],
        "bajada_global": [],
        "subida_local": [],
        "bajada_local": [],
    }
    ganancias_empuje = []

    # Recorrer pares de bloques consecutivos (anterior -> actual), saltando el 1º (preparación)
    for i in range(1, len(bloques)):
        prev = bloques[i - 1]
        curr = bloques[i]

        u_prev = int(prev["gas"][0])
        u_curr = int(curr["gas"][0])
        du = u_curr - u_prev

        # Ignorar paradas a 0 o arranque desde parado (no lineal)
        if du == 0 or u_prev < 48 or u_curr < 48:
            continue

        # Si existe columna ensayo_fase y es 'preparacion', saltar
        if curr["ensayo_fase"][0] == "preparacion":
            continue

        # Valor estacionario previo (últimos 200 ms del escalón anterior)
        t_cambio = float(curr["tiempo_s"][0])
        mascara_previa = prev["tiempo_s"] >= (t_cambio - 0.200)
        if np.count_nonzero(mascara_previa) < 15:
            continue

        rpm_0 = float(np.mean(prev["rpm"][mascara_previa]))
        t_rel = curr["tiempo_s"] - t_cambio
        if t_rel[-1] < 0.300:  # Escalón demasiado corto (< 300 ms)
            continue

        # Respuesta normalizada por unidad de ΔDShot
        y_norm = (curr["rpm"] - rpm_0) / du
        t_max_interp = min(t_grid[-1], t_rel[-1])
        mask_g = t_grid <= t_max_interp
        y_interp = np.full_like(t_grid, np.nan)
        y_interp[mask_g] = np.interp(t_grid[mask_g], t_rel, y_norm)

        es_local = (abs(u_prev - centro_dshot) <= radio_local) and (abs(u_curr - centro_dshot) <= radio_local)

        if du > 0:
            curvas["subida_global"].append(y_interp)
            if es_local:
                curvas["subida_local"].append(y_interp)
        else:
            curvas["bajada_global"].append(y_interp)
            if es_local:
                curvas["bajada_local"].append(y_interp)

        # Ganancia estática de empuje en la segunda mitad del escalón
        f_prev = prev["fuerza_N"][mascara_previa]
        f_curr = curr["fuerza_N"][t_rel >= (t_rel[-1] * 0.5)]
        f_prev = f_prev[np.isfinite(f_prev)]
        f_curr = f_curr[np.isfinite(f_curr)]
        if len(f_prev) > 0 and len(f_curr) > 0:
            ganancias_empuje.append((float(f_curr.mean()) - float(f_prev.mean())) / du)

    print("=" * 72)
    print(f"ARCHIVO: {Path(ruta_csv).name}")
    tension = df['voltaje_V'][np.isfinite(df['voltaje_V'])]
    texto_tension = f"{np.mean(tension):.2f} V" if len(tension) else "sin datos"
    gas_activo = df['gas'][df['gas'] >= 48]
    minimo = int(gas_activo.min()) if len(gas_activo) else 0
    print(f"Tensión media: {texto_tension} | Rango DShot: {minimo} - {df['gas'].max()}")
    print("=" * 72)

    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2), sharey=True)
    pares_plot = [
        ("subida_local", "subida_global", axes[0], "Aceleración (Escalones de Subida)"),
        ("bajada_local", "bajada_global", axes[1], "Deceleración (Escalones de Bajada)"),
    ]

    for key_loc, key_glob, ax, titulo in pares_plot:
        # Priorizar escalones cercanos a 920 si hay al menos 2; si no, usar todos
        usar_local = len(curvas[key_loc]) >= 2
        lista = curvas[key_loc] if usar_local else curvas[key_glob]
        ambito = f"entorno {centro_dshot}±{radio_local}" if usar_local else "rango completo"

        if not lista:
            print(f"[{titulo}] Sin escalones suficientes.\n")
            continue

        matriz = np.array(lista)
        media = np.nanmean(matriz, axis=0)
        std = np.nanstd(matriz, axis=0)
        valido = np.isfinite(media)
        t_v = t_grid[valido]
        m_v = media[valido]
        s_v = std[valido]

        K_fit, tau_fit, L_fit = ajustar_primer_orden(t_v, m_v)
        polo_s = -1.0 / tau_fit
        polo_z_1k = np.exp(-0.001 / tau_fit)
        polo_z_100 = np.exp(-0.010 / tau_fit)

        print(f"--- {titulo.upper()} ({len(matriz)} escalones · {ambito}) ---")
        print(f"  Ganancia local K_rpm  : {K_fit:.3f} RPM / DShot")
        print(f"  Constante de tiempo τ : {tau_fit * 1000:.2f} ms")
        print(f"  Retardo puro L        : {L_fit * 1000:.2f} ms")
        print(f"  Polo continuo (s)     : {polo_s:.2f} rad/s   [G(s) = {K_fit:.2f} / ({tau_fit:.4f}s + 1)]")
        print(f"  Polo discreto z (1kHz): {polo_z_1k:.5f}  |  z (100Hz): {polo_z_100:.5f}\n")

        ax.fill_between(t_v * 1000, m_v - s_v, m_v + s_v, alpha=0.2, label="±1 desviación típ.")
        ax.plot(t_v * 1000, m_v, linewidth=2, label=f"Media ({len(matriz)} escalones)")
        y_mod = np.where(t_v > L_fit, K_fit * (1.0 - np.exp(-(t_v - L_fit) / tau_fit)), 0.0)
        ax.plot(t_v * 1000, y_mod, "--", linewidth=2,
                label=f"1er orden: τ={tau_fit*1000:.1f} ms, L={L_fit*1000:.1f} ms")
        ax.set_title(f"{titulo}\n({ambito})")
        ax.set_xlabel("Tiempo desde cambio de DShot (ms)")
        ax.grid(True, alpha=0.3)
        ax.legend()

    if ganancias_empuje:
        kf = float(np.mean(ganancias_empuje))
        print(f"Ganancia estática de empuje K_F media: {kf:.5f} N / DShot ({kf * 101.97:.3f} gf / DShot)")

    axes[0].set_ylabel("Respuesta normalizada ΔRPM / ΔDShot")
    plt.tight_layout()
    if mostrar:
        plt.show()
    return fig


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Analiza la respuesta del motor a partir de un CSV de lecturas.")
    parser.add_argument('csv', nargs='?', help="CSV de lecturas; sin ruta abre un selector de archivos.")
    parser.add_argument('--centro', type=int, default=920, help="Centro DShot del ajuste local (920).")
    parser.add_argument('--radio', type=int, default=50, help="Radio DShot del ajuste local (50).")
    parser.add_argument('--sin-ventana', action='store_true', help="Muestra el análisis numérico sin abrir la gráfica.")
    args = parser.parse_args()
    if args.radio < 0:
        parser.error("--radio debe ser mayor o igual que cero")
    if args.sin_ventana and not args.csv:
        parser.error("indica un CSV al usar --sin-ventana")
    ruta = args.csv or seleccionar_csv()
    if ruta:
        try:
            analizar_csv(ruta, args.centro, args.radio, mostrar=not args.sin_ventana)
        except (OSError, ValueError) as exc:
            parser.exit(1, f"No se pudo analizar el CSV: {exc}\n")
    else:
        print("No se seleccionó ningún archivo.")

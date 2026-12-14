"""Métricas de una prueba de afinado a partir del CSV del monitor.

El CSV de una prueba tiene tres tramos, que se separan con la columna ref_deg:
  hover        ref = 0° (20 s)
  escalón ↑    ref = +5° (5 s)
  escalón ↓    ref = 0° otra vez (10 s)

Hover: media, σ y pico a pico de roll; frecuencia dominante (Welch); σ de τ; ruido de u
y de p (lo que queda por encima de 5 Hz); % del tiempo con |p| < 3 °/s, con p filtrado
a 15 Hz como la D del firmware (p crudo tiene ruido de ±15 °/s muestra a muestra).
Escalones: overshoot, settling time (banda del 2 %) y error en régimen (último segundo).

Uso: python3 analisis.py <csv> [segundos a descartar al principio, 3 por defecto]
"""
import math
import sys
from pathlib import Path

import numpy as np
import pandas as pd
from scipy import signal

UMBRAL_ESCALON = 2.5   # °, ref por encima = tramo del escalón (la referencia del escalón es 5°)
BANDA = 0.02           # banda del settling time, sobre el tamaño del escalón
F_RUIDO = 5.0          # Hz, por encima de esto se considera ruido (el lazo cruza a ~0,5 Hz)
F_P = 15.0             # Hz, filtro de p para "barra quieta" (igual que la D del firmware)
P_QUIETA = 3.0         # °/s
F_MIN_WELCH = 0.1      # Hz, por debajo es deriva, no oscilación


def cargar(ruta):
    d = pd.read_csv(ruta)
    d = d[d["arm"] == 1].reset_index(drop=True)  # solo con el control encendido
    d["t"] = (d["t_placa_ms"] - d["t_placa_ms"].iloc[0]) / 1000.0
    return d


def paso_bajo(x, fc, fs):
    b, a = signal.butter(2, fc / (fs / 2))
    return signal.filtfilt(b, a, x)  # sin desfase: solo para analizar


def metricas_hover(h, fs):
    if len(h) < 2 * 0.5 * fs:  # menos de 1 s de hover (abortada al soltar): no hay nada que medir
        return {}
    roll, p, tau, u1 = (h[c].to_numpy() for c in ("roll_deg", "p_dps", "tau_Nm", "u_m1"))
    f, pxx = signal.welch(roll - roll.mean(), fs=fs, nperseg=min(len(roll), 2048))
    validas = f >= F_MIN_WELCH
    f_dom = f[validas][np.argmax(pxx[validas])]
    p_filt = paso_bajo(p, F_P, fs)
    return {
        "roll_media": roll.mean(),
        "roll_std": roll.std(),
        "roll_pp": np.ptp(roll),
        "f_dom_hz": f_dom,
        "tau_std_mNm": 1000 * tau.std(),
        "ruido_u": (u1 - paso_bajo(u1, F_RUIDO, fs)).std(),
        "ruido_p_dps": (p - paso_bajo(p, F_RUIDO, fs)).std(),
        "p_quieta_pct": 100 * np.mean(np.abs(p_filt) < P_QUIETA),
    }


def metricas_escalon(tramo, r0, r1):
    """Overshoot (%), settling time 2 % (s, NaN si no asienta) y error en régimen (°)."""
    t = tramo["t"].to_numpy() - tramo["t"].iloc[0]
    y = tramo["roll_deg"].to_numpy()
    delta = r1 - r0
    sobrepasa = np.sign(delta) * (y - r1)  # > 0 si se pasa de la referencia
    overshoot = max(0.0, sobrepasa.max()) / abs(delta) * 100
    fuera = np.abs(y - r1) > BANDA * abs(delta)
    if fuera[-1]:
        ts = math.nan                       # al final sigue fuera de la banda
    elif fuera.any():
        ts = t[np.nonzero(fuera)[0][-1] + 1]  # primera muestra tras la última salida
    else:
        ts = 0.0
    ess = r1 - y[t >= t[-1] - 1.0].mean()
    return overshoot, ts, ess


def analizar(ruta, descarte_s=0.0):
    """descarte_s: segundos del principio que no cuentan para el hover (el usuario suelta la barra)."""
    d = cargar(ruta)
    if d.empty:
        raise ValueError("no hay ninguna muestra con el control encendido")
    fs = 1.0 / d["t"].diff().median()
    en_escalon = d["ref_deg"] >= UMBRAL_ESCALON
    m = {"csv": Path(ruta).name, "duracion_s": d["t"].iloc[-1]}
    for col in ("kp", "ki", "kd", "beta"):
        m[col] = d[col].iloc[-1] if col in d else math.nan
    en_hover = d["t"] >= descarte_s
    if not en_escalon.any():
        m.update(metricas_hover(d[en_hover], fs))  # solo hover (p. ej. prueba abortada antes del escalón)
        return m
    i_sube = en_escalon.idxmax()
    i_baja = (~en_escalon & (d.index > i_sube)).idxmax() if (~en_escalon[i_sube:]).any() else len(d)
    m.update(metricas_hover(d.iloc[:i_sube][en_hover.iloc[:i_sube]], fs))
    r_alto = d["ref_deg"].iloc[i_sube]
    m["os_sube"], m["ts_sube"], m["ess_sube"] = metricas_escalon(d.iloc[i_sube:i_baja], 0.0, r_alto)
    if i_baja < len(d):
        m["os_baja"], m["ts_baja"], m["ess_baja"] = metricas_escalon(d.iloc[i_baja:], r_alto, 0.0)
    return m


def texto(m):
    """Resumen legible de las métricas."""
    def v(clave, fmt):
        x = m.get(clave, math.nan)
        return "—" if x is None or (isinstance(x, float) and math.isnan(x)) else format(x, fmt)
    return "\n".join([
        f"{m['csv']}  ({m['duracion_s']:.1f} s armado)",
        f"  Kp={v('kp', '.4f')} Ki={v('ki', '.4f')} Kd={v('kd', '.4f')} β={v('beta', '.3f')}",
        f"  hover: roll media {v('roll_media', '+.2f')}°  σ {v('roll_std', '.2f')}°  pp {v('roll_pp', '.2f')}°  "
        f"f dom {v('f_dom_hz', '.2f')} Hz",
        f"         σ τ {v('tau_std_mNm', '.1f')} mN·m  ruido u {v('ruido_u', '.2f')}  "
        f"ruido p {v('ruido_p_dps', '.1f')} °/s  |p|<3 °/s {v('p_quieta_pct', '.0f')} %",
        f"  escalón ↑: OS {v('os_sube', '.0f')} %  ts {v('ts_sube', '.2f')} s  ess {v('ess_sube', '+.2f')}°",
        f"  escalón ↓: OS {v('os_baja', '.0f')} %  ts {v('ts_baja', '.2f')} s  ess {v('ess_baja', '+.2f')}°",
    ])


if __name__ == "__main__":
    if len(sys.argv) not in (2, 3):
        sys.exit(__doc__)
    print(texto(analizar(sys.argv[1], float(sys.argv[2]) if len(sys.argv) == 3 else 3.0)))

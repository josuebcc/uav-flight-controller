"""Una prueba de afinado completa, con el monitor abierto y conectado a la placa.

  1. (opcional) aplica las ganancias nuevas, con las reglas de cliente_monitor;
  2. espera a que la barra esté sujeta horizontal y enciende ("1") y deja 3 s para que el usuario suelte la barra;
  3. graba (desde antes de encender): 20 s de hover (ref 0°), escalón a +5° durante 5 s y vuelta a 0° durante 10 s;
  4. apaga ("0") siempre, pase lo que pase, y para de grabar;
  5. si se ha abortado, vuelve a las ganancias anteriores;
  6. analiza el CSV y añade una fila a resultados.md.

Solo se lanza después del "ok" del usuario (por eso exige --confirmado):
    python3 prueba.py <nombre> --confirmado [--k Kp Ki Kd β] [--nota "texto"]
"""
import argparse
import math
import sys
import time
from datetime import datetime
from pathlib import Path

import analisis
from cliente_monitor import Abortado, ClienteMonitor

HORIZONTAL_DEG = 3.0         # ° de |roll| para considerar la barra sujeta horizontal
ESPERA_HORIZONTAL_S = 60.0   # s que se espera a que lo esté antes de rendirse
SOLTAR_S = 3.0      # s entre encender y empezar a grabar (el usuario suelta la barra)
HOVER_S = 20.0
ESCALON_DEG = 5.0
ESCALON_S = 5.0
VUELTA_S = 10.0     # tras volver a 0°, para medir también el escalón de bajada
RESULTADOS = Path(__file__).resolve().parent / "resultados.md"

CABECERA = """# Afinado experimental del PID de roll (balancín)

Protocolo de cada prueba (`prueba.py`): encender, 3 s para soltar la barra, 20 s de hover
(ref 0°), escalón 0° → +5° durante 5 s, vuelta a 0° durante 10 s, apagar.
Métricas (`analisis.py`):
- hover: media, σ y pico a pico de φ; f dom = pico de Welch de φ (> 0,1 Hz);
  σ τ; ruido u y ruido p = σ de lo que queda por encima de 5 Hz; quieta = % del tiempo
  con |p| < 3 °/s (p filtrado a 15 Hz, como la D);
- escalones ↑ (0 → 5°) y ↓ (5 → 0°): OS = overshoot, ts = settling time al 2 %
  (— si no entra en la banda de ±0,1°), ess = error en régimen (último segundo).

| # | Hora | Prueba | Kp | Ki | Kd | β | φ media (°) | φ σ (°) | φ pp (°) | f dom (Hz) | σ τ (mN·m) | ruido u | ruido p (°/s) | quieta (%) | OS ↑ (%) | ts ↑ (s) | ess ↑ (°) | OS ↓ (%) | ts ↓ (s) | ess ↓ (°) | Notas |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
"""


def celda(m, clave, fmt):
    x = m.get(clave, math.nan)
    return "—" if isinstance(x, float) and math.isnan(x) else format(x, fmt)


def anotar(m, nombre, nota):
    """Añade la fila de la prueba al final de la tabla de resultados.md."""
    if not RESULTADOS.exists():
        RESULTADOS.write_text(CABECERA, encoding="utf-8")
    filas = [l for l in RESULTADOS.read_text(encoding="utf-8").splitlines() if l.startswith("| ")]
    numero = len(filas)  # la primera es la cabecera: la prueba n.º 1 la encuentra sola
    columnas = [
        str(numero), f"{datetime.now():%d/%m %H:%M}", f"{nombre} ([csv](../monitor_en_directo/datos/{m['csv']}))",
        celda(m, "kp", ".4f"), celda(m, "ki", ".4f"), celda(m, "kd", ".4f"), celda(m, "beta", ".3f"),
        celda(m, "roll_media", "+.2f"), celda(m, "roll_std", ".2f"), celda(m, "roll_pp", ".1f"),
        celda(m, "f_dom_hz", ".2f"), celda(m, "tau_std_mNm", ".1f"), celda(m, "ruido_u", ".2f"),
        celda(m, "ruido_p_dps", ".1f"), celda(m, "p_quieta_pct", ".0f"),
        celda(m, "os_sube", ".0f"), celda(m, "ts_sube", ".2f"), celda(m, "ess_sube", "+.2f"),
        celda(m, "os_baja", ".0f"), celda(m, "ts_baja", ".2f"), celda(m, "ess_baja", "+.2f"),
        nota.replace("|", "\\|"),  # un "|" suelto partiría la fila de la tabla
    ]
    with RESULTADOS.open("a", encoding="utf-8") as f:
        f.write("| " + " | ".join(columnas) + " |\n")
    return numero


def main(argv=None):
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("nombre")
    a.add_argument("--confirmado", action="store_true", help="el usuario ha dado su ok y sujeta la barra")
    a.add_argument("--k", nargs=4, type=float, metavar=("KP", "KI", "KD", "BETA"))
    a.add_argument("--nota", default="")
    args = a.parse_args(argv)
    if not args.confirmado:
        sys.exit("Falta --confirmado: no se enciende sin el ok del usuario.")

    m = ClienteMonitor()
    e = m.estado()
    if e["arm"]:
        sys.exit("El control ya está encendido: apágalo antes de empezar una prueba.")
    anteriores = e["k"]
    if args.k:
        print("Ganancias:", m.ganancias(*args.k))  # lanza ValueError si rompe alguna regla

    # No se enciende hasta que la barra esté sujeta horizontal (|roll| < 3° durante 1 s).
    print(f"Esperando la barra horizontal (|roll| < {HORIZONTAL_DEG:g}° durante 1 s)…")
    limite, desde = time.monotonic() + ESPERA_HORIZONTAL_S, None
    while True:
        ahora, roll = time.monotonic(), m.estado()["roll"]
        if abs(roll) >= HORIZONTAL_DEG:
            desde = None
        elif desde is None:
            desde = ahora
        if desde is not None and ahora - desde >= 1.0:
            break
        if ahora > limite:
            m.cerrar()
            sys.exit(f"La barra no está horizontal (roll = {roll:+.1f}°): no se enciende.")
        time.sleep(0.02)

    ruta, motivo = None, None
    try:
        m.referencia(0.0)
        # Se graba desde antes de encender: si aborta al soltar la barra, también quedan datos.
        ruta = m.grabar(args.nombre)
        print(f"Grabando en {ruta.name}")
        m.encender(confirmado=True)
        print(f"Encendido. Suelta la barra ({SOLTAR_S:g} s)…")
        m.esperar(SOLTAR_S)
        print(f"Hover {HOVER_S:g} s…")
        m.esperar(HOVER_S)
        print(f"Escalón a +{ESCALON_DEG:g}° ({ESCALON_S:g} s)…")
        m.referencia(ESCALON_DEG)
        m.esperar(ESCALON_S)
        print(f"Vuelta a 0° ({VUELTA_S:g} s)…")
        m.referencia(0.0)
        m.esperar(VUELTA_S)
    except Abortado as error:
        motivo = str(error)
        print(f"ABORTADA ('0' ya mandado): {motivo}")
    except BaseException as error:  # Ctrl+C, conexión perdida…: apagar igualmente
        motivo = f"{type(error).__name__}: {error}"
        print(f"ERROR: {motivo}")
    finally:
        m.apagar()
        if ruta is not None:
            m.parar_grabacion()
    if motivo and args.k:
        print("Vuelvo a las ganancias anteriores:", m.ganancias(*anteriores, deshacer=True))

    m.cerrar()
    if ruta is None:
        return 1
    try:
        metricas = analisis.analizar(ruta, descarte_s=SOLTAR_S)
    except Exception as error:  # p. ej. abortada en el primer segundo: casi sin datos
        print(f"No se pudo analizar {ruta.name}: {error}")
        return 2
    nota = (f"ABORTADA: {motivo}. " if motivo else "") + args.nota
    numero = anotar(metricas, args.nombre, nota.strip())
    print(f"\nPrueba #{numero}\n" + analisis.texto(metricas))
    return 2 if motivo else 0


if __name__ == "__main__":
    sys.exit(main())

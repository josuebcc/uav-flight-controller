"""Paso de afinado con el control YA encendido (no manda "1" ni apaga al acabar).

Aplica una ganancia nueva (reglas de cliente_monitor), deja 3 s para asentarse, graba
HOVER s de hover (ref 0°) y, con --escalon, el escalón 0 → +5° (5 s) → 0° (10 s).
Si algo va mal, esperar() manda "0" y se vuelve a las ganancias anteriores.
    python3 en_marcha.py <nombre> [--k Kp Ki Kd β] [--hover 15] [--escalon] [--nota "…"]
"""
import argparse
import sys

import analisis
import prueba
from cliente_monitor import Abortado, ClienteMonitor

ASENTAR_S = 3.0


def main(argv=None):
    a = argparse.ArgumentParser()
    a.add_argument("nombre")
    a.add_argument("--k", nargs=4, type=float)
    a.add_argument("--hover", type=float, default=15.0)
    a.add_argument("--escalon", action="store_true")
    a.add_argument("--nota", default="")
    args = a.parse_args(argv)

    m = ClienteMonitor()
    e = m.estado()
    if not e["arm"]:
        sys.exit("El control está apagado: este script solo trabaja con el control ya encendido.")
    anteriores = e["k"]
    if args.k:
        print("Ganancias:", m.ganancias(*args.k))
    ruta, motivo = None, None
    try:
        m.referencia(0.0)
        m.esperar(ASENTAR_S)
        ruta = m.grabar(args.nombre)
        m.esperar(args.hover)
        if args.escalon:
            m.referencia(prueba.ESCALON_DEG)
            m.esperar(prueba.ESCALON_S)
            m.referencia(0.0)
            m.esperar(prueba.VUELTA_S)
    except Abortado as error:
        motivo = str(error)
    except BaseException as error:  # Ctrl+C, conexión…: apagar
        motivo = f"{type(error).__name__}: {error}"
        m.apagar()
    finally:
        if ruta is not None:
            m.parar_grabacion()
    if motivo:
        print(f"ABORTADA ('0' mandado): {motivo}")
        if args.k:
            print("Vuelvo a las anteriores:", m.ganancias(*anteriores, deshacer=True))
    m.cerrar()
    if ruta is None:
        return 2
    metricas = analisis.analizar(ruta)
    nota = ("en marcha. " + (f"ABORTADA: {motivo}. " if motivo else "") + args.nota).strip()
    print(f"Prueba #{prueba.anotar(metricas, args.nombre, nota)}\n" + analisis.texto(metricas))
    return 2 if motivo else 0


if __name__ == "__main__":
    sys.exit(main())

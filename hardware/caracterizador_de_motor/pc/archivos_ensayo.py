"""Ubicación y nombres de los archivos del banco, independientes del directorio actual."""

from datetime import datetime
from pathlib import Path

CARPETA_PC = Path(__file__).resolve().parent
CARPETA_DATOS = CARPETA_PC / "datos"


def rutas_ensayo(descripcion, carpeta=None, instante=None):
    """Devuelve un par lecturas/resumen con fecha local e identificador común."""
    carpeta = Path(carpeta) if carpeta is not None else CARPETA_DATOS
    carpeta.mkdir(parents=True, exist_ok=True)
    instante = instante or datetime.now().astimezone()
    identificador = f"{instante:%Y-%m-%d_%H-%M-%S-%f}_{descripcion}"
    return (carpeta / f"{identificador}_lecturas.csv",
            carpeta / f"{identificador}_resumen.csv")


def nombre_resumen(lecturas):
    ruta = Path(lecturas)
    base = ruta.stem.removesuffix("_lecturas")
    return ruta.with_name(f"{base}_resumen.csv")


def renombrar_ensayo(lecturas, destino, resumen=None):
    """Renombra el par sin sobrescribir otros ensayos; revierte si falla el resumen."""
    origen = Path(lecturas).resolve()
    destino = Path(destino).resolve().with_suffix(".csv")
    origen_resumen = Path(resumen).resolve() if resumen else None
    destino_resumen = nombre_resumen(destino) if origen_resumen else None
    pares = [(origen, destino)]
    if origen_resumen:
        pares.append((origen_resumen, destino_resumen))
    if len({p[1] for p in pares}) != len(pares):
        raise ValueError("El nombre de lecturas coincide con el del resumen.")
    for inicial, final in pares:
        if not inicial.is_file():
            raise FileNotFoundError(inicial)
        if inicial != final and final.exists():
            raise FileExistsError(f"Ya existe otro archivo: {final.name}")
    movidos = []
    try:
        for inicial, final in pares:
            if inicial != final:
                inicial.rename(final)
                movidos.append((inicial, final))
    except OSError:
        for inicial, final in reversed(movidos):
            final.rename(inicial)
        raise
    return destino, destino_resumen

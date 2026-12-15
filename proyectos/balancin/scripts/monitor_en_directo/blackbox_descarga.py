"""Descarga validada del registro binario de la Blackbox y conversión a CSV."""

import base64
import csv
import struct
import tempfile
import time
import zlib
from pathlib import Path

MUESTRA = struct.Struct("<IhhhhHH")
BIT_ARMADO = 1 << 31
BLOQUE_BLUETOOTH = 768
BLOQUE_USB = 1440
MAX_MUESTRAS = 80_000
INTENTOS_USB = 3
COLUMNAS = ("t_placa_ms", "arm", "roll_deg", "p_dps", "ref_deg", "tau_Nm", "rpm_m1", "rpm_m3")


class DescargaBlackbox:
    def __init__(self, muestras, crc, bloque=BLOQUE_BLUETOOTH):
        if not 0 < muestras <= MAX_MUESTRAS:
            raise ValueError("número de muestras fuera del rango")
        self.total = muestras * MUESTRA.size
        self.crc = crc
        self.bloque = bloque
        self.datos = bytearray()

    @property
    def offset(self):
        return len(self.datos)

    def aceptar(self, offset, crc, texto):
        """Ignora respuestas repetidas y verifica el bloque antes de avanzar."""
        if offset != self.offset:
            return False
        datos = base64.b64decode(texto, validate=True)
        if len(datos) != min(self.bloque, self.total - offset) or not datos:
            raise ValueError("longitud de bloque incorrecta")
        if zlib.crc32(datos) != crc:
            raise ValueError("CRC de bloque incorrecto")
        self.datos.extend(datos)
        return True

    def guardar_csv(self, destino):
        if self.offset != self.total or zlib.crc32(self.datos) != self.crc:
            raise ValueError("el CRC de la captura completa no coincide")

        destino = Path(destino)
        destino.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", newline="", dir=destino.parent, delete=False,
        ) as archivo:
            temporal = Path(archivo.name)
            try:
                csv_salida = csv.writer(archivo)
                csv_salida.writerow(COLUMNAS)
                for tiempo, roll, p, ref, par, rpm1, rpm3 in MUESTRA.iter_unpack(self.datos):
                    csv_salida.writerow((
                        f"{(tiempo & ~BIT_ARMADO) / 1000:.3f}", int(bool(tiempo & BIT_ARMADO)),
                        f"{roll / 100:.2f}", f"{p / 10:.1f}", f"{ref / 100:.2f}",
                        f"{par / 10000:.4f}", rpm1, rpm3,
                    ))
                archivo.close()
                temporal.replace(destino)
            finally:
                temporal.unlink(missing_ok=True)


def volcar_por_usb(enlace, progreso, cancelado, esperado=None):
    """Descarga por CDC con el mismo formato y CRC que el enlace Bluetooth."""
    buffer = bytearray()

    def respuestas(orden):
        if cancelado():
            raise InterruptedError("Descarga USB cancelada")
        enlace.write(orden)
        limite = time.monotonic() + 1.0
        while time.monotonic() < limite:
            if cancelado():
                raise InterruptedError("Descarga USB cancelada")
            fin = buffer.find(b"\n")
            if fin < 0:
                if len(buffer) > 4096:
                    buffer.clear()
                buffer.extend(enlace.read(min(enlace.in_waiting or 1, 4096)))
                continue
            campos = buffer[:fin].split()
            del buffer[:fin + 1]
            if campos == [b"B", b"ERROR", b"motores_activos"]:
                raise ValueError("Apaga el PID y para los motores para descargar por USB")
            yield campos

    def estado_usb():
        for _ in range(INTENTOS_USB):
            for campos in respuestas(b"\nbb status\n"):
                if len(campos) == 6 and campos[:2] == [b"B", b"STATUS"]:
                    return campos[2:]
        raise TimeoutError("La placa no responde a la descarga USB. Comprueba el firmware y el cable")

    estado, muestras, perdidas, crc = estado_usb()
    muestras, crc = int(muestras), int(crc, 16)
    if estado != b"guardada" or muestras == 0:
        raise ValueError("La Blackbox todavía no tiene una captura guardada")
    if esperado is not None and esperado != (muestras, crc):
        raise ValueError("La captura del puerto USB es distinta de la anunciada por Bluetooth")
    descarga = DescargaBlackbox(muestras, crc, bloque=BLOQUE_USB)
    ultimo_avance = 0
    while descarga.offset < descarga.total:
        offset = descarga.offset
        for _ in range(INTENTOS_USB):
            for campos in respuestas(f"bb read {offset}\n".encode()):
                if len(campos) != 5 or campos[:2] != [b"B", b"DATA"]:
                    continue
                try:
                    if descarga.aceptar(int(campos[2]), int(campos[3], 16), campos[4]):
                        break
                except ValueError:
                    break  # Pide de nuevo el mismo bloque si el CRC o el formato fallan.
            if descarga.offset > offset:
                break
        else:
            raise TimeoutError(f"No se pudo validar el bloque USB en el byte {offset}")
        avance = 100 * descarga.offset // descarga.total
        if avance != ultimo_avance:
            progreso(avance)
            ultimo_avance = avance
    return descarga, int(perdidas)

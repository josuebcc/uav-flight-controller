"""Descarga validada del registro binario de la Blackbox y conversión a CSV."""

import base64
import csv
import struct
import tempfile
import time
import zlib
from pathlib import Path

MUESTRA_V1 = struct.Struct("<IhhhhHH")
MUESTRA_V2 = struct.Struct("<IhhhhHHhhHH")
MUESTRA_IMU = struct.Struct("<I7h3H")
FORMATOS = {
    (MUESTRA_V1.size, None): MUESTRA_V1,
    (MUESTRA_V2.size, None): MUESTRA_V2,
    (MUESTRA_IMU.size, b"imu"): MUESTRA_IMU,
}
BIT_ARMADO = 1 << 31
BLOQUE_USB = 1440
MAX_MUESTRAS = 80_000
INTENTOS_USB = 3
COLUMNAS = ("t_placa_ms", "arm", "roll_deg", "p_dps", "ref_deg", "tau_Nm", "rpm_m1", "rpm_m3")
COLUMNAS_V2 = ("p_notch_dps", "p_filtrada_dps", "rpm_m1_suave", "rpm_m3_suave")
COLUMNAS_IMU = (
    "t_placa_ms", "arm", "roll_deg", "gx_dps", "gy_dps", "gz_dps", "ax_g", "ay_g", "az_g",
    "rpm_m1", "rpm_m3", "acc_err_deg", "fusion_arranque", "acc_ignorado", "acc_recuperacion",
    "giro_recuperacion",
)


def _inicio_fila(tiempo, roll):
    return f"{(tiempo & ~BIT_ARMADO) / 1000:.3f}", int(bool(tiempo & BIT_ARMADO)), f"{roll / 100:.2f}"


class DescargaBlackbox:
    def __init__(self, muestras, crc, tam_muestra=MUESTRA_V1.size, perfil=None):
        if not 0 < muestras <= MAX_MUESTRAS:
            raise ValueError("número de muestras fuera del rango")
        formato, separador, corte = (perfil or b"").partition(b"-")
        self.formato = FORMATOS.get((tam_muestra, formato or None))
        if self.formato is None or (separador and self.formato is not MUESTRA_IMU):
            raise ValueError(f"formato Blackbox desconocido ({tam_muestra} bytes por muestra, {perfil!r})")
        self.etiqueta = ""
        if self.formato is MUESTRA_IMU:
            if separador and (not corte.isdigit() or not 1 <= int(corte) <= 500):
                raise ValueError(f"frecuencia de corte de la IMU inválida ({perfil!r})")
            self.etiqueta = f"imu_acc_lp{int(corte)}hz" if separador else "imu_bruta"
        self.total = muestras * self.formato.size
        self.crc = crc
        self.datos = bytearray()

    @property
    def offset(self):
        return len(self.datos)

    def aceptar(self, offset, crc, texto):
        """Ignora respuestas repetidas y verifica el bloque antes de avanzar."""
        if offset != self.offset:
            return False
        datos = base64.b64decode(texto, validate=True)
        if len(datos) != min(BLOQUE_USB, self.total - offset) or not datos:
            raise ValueError("longitud de bloque incorrecta")
        if zlib.crc32(datos) != crc:
            raise ValueError("CRC de bloque incorrecto")
        self.datos.extend(datos)
        return True

    def _filas_csv(self):
        muestras = self.formato.iter_unpack(self.datos)
        if self.formato is MUESTRA_IMU:
            yield COLUMNAS_IMU
            for tiempo, roll, gx, gy, gz, ax, ay, az, rpm1, rpm3, fusion in muestras:
                yield _inicio_fila(tiempo, roll) + (
                    f"{gx / 10:.1f}", f"{gy / 10:.1f}", f"{gz / 10:.1f}",
                    f"{ax / 1000:.3f}", f"{ay / 1000:.3f}", f"{az / 1000:.3f}",
                    rpm1, rpm3, f"{(fusion & 0x0FFF) / 10:.1f}",
                    (fusion >> 12) & 1, (fusion >> 13) & 1, (fusion >> 14) & 1, (fusion >> 15) & 1,
                )
            return

        yield COLUMNAS + COLUMNAS_V2 if self.formato is MUESTRA_V2 else COLUMNAS
        for tiempo, roll, p, ref, par, rpm1, rpm3, *filtradas in muestras:
            fila = _inicio_fila(tiempo, roll) + (
                f"{p / 10:.1f}", f"{ref / 100:.2f}", f"{par / 10000:.4f}", rpm1, rpm3,
            )
            if filtradas:
                p_notch, p_filtrada, rpm1_suave, rpm3_suave = filtradas
                fila += (f"{p_notch / 10:.1f}", f"{p_filtrada / 10:.1f}", rpm1_suave, rpm3_suave)
            yield fila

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
                csv.writer(archivo).writerows(self._filas_csv())
                archivo.close()
                temporal.replace(destino)
            finally:
                temporal.unlink(missing_ok=True)


def volcar_por_usb(enlace, progreso, cancelado, esperado=None):
    """Descarga por USB CDC y valida los bloques y la captura completa."""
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
                if len(campos) in (6, 7, 8) and campos[:2] == [b"B", b"STATUS"]:
                    return campos[2:]
        raise TimeoutError("La placa no responde a la descarga USB. Comprueba el firmware y el cable")

    estado, muestras, perdidas, crc, *metadatos = estado_usb()
    muestras, crc = int(muestras), int(crc, 16)
    if estado != b"guardada" or muestras == 0:
        raise ValueError("La Blackbox todavía no tiene una captura guardada")
    if esperado is not None and esperado != (muestras, crc):
        raise ValueError("La captura del puerto USB es distinta de la anunciada por Bluetooth")
    tam_muestra = int(metadatos[0]) if metadatos else MUESTRA_V1.size
    perfil = bytes(metadatos[1]) if len(metadatos) == 2 else None
    descarga = DescargaBlackbox(muestras, crc, tam_muestra, perfil)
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

"""Conexión SPP del balancín en Linux para el monitor."""

import re
import socket
import struct
import subprocess

MAC = r"(?:[0-9A-F]{2}:){5}[0-9A-F]{2}"


def bluetoothctl(*args):
    try:
        return subprocess.run(["bluetoothctl", *args], capture_output=True, text=True,
                              check=True, timeout=3).stdout
    except (OSError, subprocess.SubprocessError) as error:
        raise OSError("No se pudo consultar el Bluetooth de Ubuntu") from error


def dispositivos_balancin():
    return [(mac, nombre) for mac, nombre in re.findall(
        rf"^Device ({MAC}) (.+)$", bluetoothctl("devices", "Paired"), re.M | re.I)
        if nombre.upper() in ("HC-05", "BALANCIN", "BALANCÍN")]


def puertos_rfcomm():
    try:
        salida = subprocess.run(["rfcomm", "-a"], capture_output=True, text=True,
                                check=True, timeout=2).stdout
    except (OSError, subprocess.SubprocessError):
        return {}
    return {f"/dev/{puerto}": direccion.upper() for puerto, direccion in re.findall(
        rf"^(rfcomm\d+): ({MAC}) channel 1(?: |$)", salida, re.M | re.I)}


class ConexionBluetooth:
    def __init__(self, direccion):
        direccion = direccion.upper()
        if not re.fullmatch(MAC, direccion):
            raise OSError(f"Dirección Bluetooth no válida: {direccion}")
        adaptador = re.search(rf"^Controller ({MAC})\b", bluetoothctl("show"), re.M)
        if not adaptador:
            raise OSError("Ubuntu no tiene un adaptador Bluetooth activo")
        self.bloqueo = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.socket = None
        try:
            try:
                self.bloqueo.bind(f"\0balancin-rfcomm-{direccion}")
            except OSError as error:
                raise OSError("El enlace Bluetooth está ocupado por otro monitor.") from error
            self.socket = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_SNDTIMEO, struct.pack("@ll", 8, 0))
            self.socket.bind((adaptador[1], 0))
            self.socket.connect((direccion, 1))
        except OSError:
            self.close()
            raise

    def read(self, size):
        try:
            datos = self.socket.recv(size)
        except BlockingIOError:
            return b""
        if not datos:
            raise OSError("El HC-05 cerró la conexión")
        return datos

    def write(self, datos):
        self.socket.sendall(datos)

    def close(self):
        try:
            if self.socket is not None:
                self.socket.close()
        finally:
            self.bloqueo.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

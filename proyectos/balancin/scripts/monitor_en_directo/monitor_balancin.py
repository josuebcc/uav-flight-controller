"""Monitor del balancín: gráficas y órdenes por USB o Bluetooth.

Lee la telemetría Bluetooth, con el control armado o no:
  "R <t ms> <arm> <roll> <p> <ref>" cada 6 ms.
Ángulos reales del firmware (cuerpo FRD, como Quan Quan): φ = roll y p, sin cambiar
el signo. φ > 0 = lado derecho abajo.
Órdenes: "1" arma el control, "0" lo apaga y para los motores y "r <grados>"
fija una referencia constante o generada a partir de una función de t a 50 Hz.

El puerto se elige en la ventana. USB se usa para descargar la Blackbox.
Botón ON/OFF para encender y apagar el control. Teclas: Espacio o Esc = OFF.
Al cerrar la ventana también se manda "0".
"""
import csv
import logging
import re
import sys
import time
from collections import deque
from contextlib import suppress
from datetime import datetime
from pathlib import Path

import serial
import serial.tools.list_ports

# Cargar PyQt5 primero para que pyqtgraph utilice la misma versión de Qt.
from PyQt5 import QtCore, QtGui, QtWidgets

# isort: split
import pyqtgraph as pg
from blackbox_descarga import volcar_por_usb
from referencia_funcion import compilar_referencia

CARPETA_DATOS = Path(__file__).resolve().parent / "datos"
VENTANA_S = 20.0                  # segundos visibles en las gráficas
MAX_PUNTOS = int(167 * VENTANA_S)
VIGENCIA_TEL_S = 0.3
MAX_LINEA = 512
USB_STM32 = (0x0483, 0x5740)
TOPE = 30.0                       # grados, topes mecánicos
REF_MAX = 20.0                    # grados, límite de referencia del firmware con PID
REFERENCIA_PERIODO_MS = 20       # genera una referencia a 50 Hz
LOG = logging.getLogger(__name__)

N = r"(-?\d{1,10}(?:\.\d{1,9})?)"
TEL = re.compile(r"R (\d{1,10}) ([01]) " + " ".join([N] * 3))
TEL_ANTIGUA = re.compile(r"T (\d{1,10}) ([01]) " + " ".join([N] * 8))
# Las columnas exclusivas del formato anterior quedan vacías con la línea R.
COLUMNAS = ["t_pc_s", "t_placa_ms", "arm", "roll_deg", "pitch_deg", "yaw_deg", "p_dps",
            "ref_deg", "tau_Nm", "rpm_m1", "rpm_m3"]
ESTADOS_BLACKBOX = {
    "sin_flash": "flash no detectada", "vacia": "sin captura",
    "comprobando": "comprobando memoria", "borrando": "preparando memoria",
    "marcando": "preparando memoria", "lista": "lista para grabar",
    "grabando": "grabando a 1 kHz", "cerrando": "cerrando captura",
    "confirmando": "cerrando captura", "guardada": "captura guardada en la placa",
    "ocupada": "la zona reservada contiene datos de otro formato", "error_flash": "error de la flash",
}
ESTADOS_TRANSITORIOS = {"comprobando", "borrando", "marcando", "cerrando", "confirmando"}


def fecha_captura():
    return f"{datetime.now().astimezone():%Y-%m-%d_%H-%M-%S-%f}"


def abrir_serie(puerto, *, lectura=0, escritura=0.05):
    return serial.Serial(puerto, baudrate=115200, timeout=lectura, write_timeout=escritura, exclusive=True)


class Trabajo(QtCore.QThread):
    progreso = QtCore.pyqtSignal(int)

    def __init__(self, funcion, parent):
        super().__init__(parent)
        self.funcion = funcion
        self.resultado = None
        self.error = None

    def run(self):
        try:
            self.resultado = self.funcion(self)
        except (OSError, ValueError) as error:
            self.error = error


def descargar_blackbox(puerto, esperado, trabajo):
    fecha = fecha_captura()
    with abrir_serie(puerto, lectura=0.1, escritura=1.0) as enlace:
        enlace.reset_input_buffer()
        descarga, perdidas = volcar_por_usb(enlace, trabajo.progreso.emit, trabajo.isInterruptionRequested, esperado)
    if trabajo.isInterruptionRequested():
        raise InterruptedError("Descarga USB cancelada")
    etiqueta = f"_{descarga.etiqueta}" if descarga.etiqueta else ""
    ruta = CARPETA_DATOS / f"{fecha}{etiqueta}_balancin_blackbox.csv"
    descarga.guardar_csv(ruta)
    return ruta, perdidas


class Monitor(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Balancín")
        self.ser = None  # sin conectar hasta que se elija el puerto
        self.es_bluetooth = False
        self.cerrando = False
        self.buffer = b""
        self.t0 = time.monotonic()
        self.ultimo_tel = -1.0  # instante de recepción en el PC (s)
        self.ultimo_t_placa_ms = None
        self.origen_t_placa = 0.0
        self.armado = False
        self.funcion_referencia = None
        self.funcion_inicio = 0.0
        self.bb_estado = None
        self.bb_muestras = self.bb_crc = 0
        self.bb_trabajo_usb = None
        self.bb_puerto_usb = None
        self.archivo = None
        self.escritor = None
        self.ultimo = {"th": 0.0, "ref": 0.0, "thd": 0.0}
        self.tiempos = deque(maxlen=MAX_PUNTOS)
        self.series = {clave: deque(maxlen=MAX_PUNTOS) for clave in self.ultimo}
        self.curvas_pendientes = False

        # Gráficas -----------------------------------------------------------
        pg.setConfigOptions(antialias=False, background="w", foreground="k")
        lienzo = pg.GraphicsLayoutWidget()
        g_th = lienzo.addPlot(row=0, col=0, labels={"left": "φ (°)"})
        g_thd = lienzo.addPlot(row=1, col=0, labels={"left": "p (°/s)", "bottom": "t (s)"})
        self.graficas = [g_th, g_thd]
        for g in self.graficas:
            g.showGrid(x=True, y=True, alpha=0.3)
            g.addLegend(offset=(5, 5))
            if g is not g_th:
                g.setXLink(g_th)
        for y in (-TOPE, TOPE):
            g_th.addLine(y=y, pen=pg.mkPen("#999", style=QtCore.Qt.DashLine))
        self.curvas = {
            "th": g_th.plot(name="φ", pen=pg.mkPen("#1f77b4", width=2)),
            "ref": g_th.plot(name="φref", pen=pg.mkPen("#ff7f0e", width=2, style=QtCore.Qt.DashLine)),
            "thd": g_thd.plot(name="p (giróscopo)", pen=pg.mkPen("#2ca02c")),
        }

        # Panel lateral -------------------------------------------------------
        cabecera = QtWidgets.QVBoxLayout()
        panel = QtWidgets.QVBoxLayout()
        fila = QtWidgets.QHBoxLayout()
        self.puertos = QtWidgets.QComboBox()
        self.puertos.setFocusPolicy(QtCore.Qt.NoFocus)
        self.puertos.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        fila.addWidget(self.puertos, stretch=1)
        fila.addWidget(self.boton("↻", self.listar_puertos))
        cabecera.addLayout(fila)
        self.conectar = self.boton("Conectar", self.alternar_conexion)
        self.conectar.setCheckable(True)
        cabecera.addWidget(self.conectar)
        self.estado = QtWidgets.QLabel()
        self.estado.setAlignment(QtCore.Qt.AlignCenter)
        self.estado.setFont(QtGui.QFont("Sans", 18, QtGui.QFont.Bold))
        cabecera.addWidget(self.estado)

        # El interruptor del PID queda visible aunque se desplace el panel.
        self.onoff = self.boton("OFF", self.alternar_onoff)
        self.onoff.setMinimumHeight(52)
        self.pintar_onoff()
        cabecera.addWidget(self.onoff)

        self.numeros = {}
        rejilla = QtWidgets.QGridLayout()
        for i, (k, texto) in enumerate([("th", "φ (°)"), ("ref", "φref (°)"), ("thd", "p (°/s)")]):
            rejilla.addWidget(QtWidgets.QLabel(texto), i, 0)
            self.numeros[k] = QtWidgets.QLabel("-")
            self.numeros[k].setFont(QtGui.QFont("Monospace", 14))
            self.numeros[k].setAlignment(QtCore.Qt.AlignRight)
            rejilla.addWidget(self.numeros[k], i, 1)
        panel.addLayout(rejilla)
        panel.addSpacing(15)

        panel.addWidget(QtWidgets.QLabel("Función de roll (°), t en segundos"))
        self.expresion = QtWidgets.QLineEdit("5*sin(2*pi*0.5*t)")
        self.expresion.setMaxLength(256)
        self.expresion.setToolTip("Ejemplos: 5, 5*sin(pi*t), 8 if t < 2 else -8")
        self.expresion.returnPressed.connect(self.alternar_funcion)
        panel.addWidget(self.expresion)
        self.boton_funcion = self.boton("Generar referencia", self.alternar_funcion)
        panel.addWidget(self.boton_funcion)
        panel.addSpacing(15)

        self.grabar = self.boton("", self.alternar_grabacion)
        self.grabar.setCheckable(True)
        self.grabar.setMinimumHeight(50)
        self.pintar_grabar()
        panel.addWidget(self.grabar)
        self.fichero = QtWidgets.QLabel("")
        self.fichero.setWordWrap(True)
        panel.addWidget(self.fichero)
        panel.addSpacing(15)

        self.bb_etiqueta = QtWidgets.QLabel("Blackbox · 1 kHz")
        self.bb_etiqueta.setWordWrap(True)
        panel.addWidget(self.bb_etiqueta)
        fila_blackbox = QtWidgets.QHBoxLayout()
        self.bb_preparar = self.boton("Preparar", self.preparar_blackbox)
        self.bb_grabar = self.boton("Grabar", self.grabar_blackbox)
        for boton in (self.bb_preparar, self.bb_grabar):
            boton.setEnabled(False)
            fila_blackbox.addWidget(boton)
        panel.addLayout(fila_blackbox)
        self.bb_bajar_usb = self.boton("Descargar USB", self.descargar_blackbox_usb)
        panel.addWidget(self.bb_bajar_usb)
        panel.addStretch()

        central = QtWidgets.QWidget()
        cuerpo = QtWidgets.QHBoxLayout(central)
        cuerpo.addWidget(lienzo, stretch=1)
        contenido = QtWidgets.QWidget()
        contenido.setLayout(panel)
        desplazamiento = QtWidgets.QScrollArea()
        desplazamiento.setWidgetResizable(True)
        desplazamiento.setFrameShape(QtWidgets.QFrame.NoFrame)
        desplazamiento.setWidget(contenido)
        cabecera.addWidget(desplazamiento, stretch=1)
        lateral = QtWidgets.QWidget()
        lateral.setLayout(cabecera)
        lateral.setFixedWidth(320)
        cuerpo.addWidget(lateral)
        self.setCentralWidget(central)

        pantalla = QtWidgets.QApplication.screenAt(QtGui.QCursor.pos()) or self.screen()
        disponible = pantalla.availableGeometry()
        self.resize(min(1350, disponible.width() - 24), min(880, disponible.height() - 64))
        self.move(disponible.center() - self.rect().center())

        for tecla in (QtCore.Qt.Key_Space, QtCore.Qt.Key_Escape):
            atajo = QtWidgets.QShortcut(QtGui.QKeySequence(tecla), self)
            atajo.setContext(QtCore.Qt.ApplicationShortcut)
            atajo.activated.connect(self.parar)

        self.listar_puertos()
        self.temporizador(5, self.leer)
        self.temporizador(33, self.dibujar)
        self.temporizador(REFERENCIA_PERIODO_MS, self.paso_funcion)
        self.temporizador(100, self.latido_bluetooth)
        self.temporizador(1000, self.paso_blackbox)

    # Utilidades ---------------------------------------------------------------
    def boton(self, texto, accion, color=None):
        b = QtWidgets.QPushButton(texto)
        b.setFocusPolicy(QtCore.Qt.NoFocus)  # que Espacio no pulse el botón que tenga el foco
        if color:
            b.setStyleSheet(f"background:{color}; color:white; font-weight:bold; font-size:14px; padding:8px;")
        b.clicked.connect(accion)
        return b

    def temporizador(self, ms, funcion):
        t = QtCore.QTimer(self)
        if ms <= REFERENCIA_PERIODO_MS:
            t.setTimerType(QtCore.Qt.PreciseTimer)
        t.timeout.connect(funcion)
        t.start(ms)

    def listar_puertos(self):
        try:
            puertos = sorted(serial.tools.list_ports.comports(), key=lambda puerto: puerto.device)
        except OSError as error:
            self.statusBar().showMessage(f"No se pudieron consultar los puertos: {error}", 6000)
            return
        actual = self.puertos.currentData()
        self.puertos.clear()
        for puerto in puertos:
            dispositivo = puerto.device
            if dispositivo.startswith("/dev/rfcomm"):
                etiqueta = f"BALANCIN-BT · {dispositivo}" if dispositivo == "/dev/rfcomm0" else dispositivo
            elif puerto.description != "n/a":
                etiqueta = f"{dispositivo}  {puerto.description}"
            elif (puerto.vid, puerto.pid) == USB_STM32:
                etiqueta = f"{dispositivo}  STM32"
            else:
                continue
            self.puertos.addItem(etiqueta, dispositivo)
            if dispositivo == actual:
                self.puertos.setCurrentIndex(self.puertos.count() - 1)

    def alternar_conexion(self):
        if self.conectar.isChecked():
            puerto = self.puertos.currentData()
            if not puerto:
                self.desconectar("Selecciona un puerto serie. Para usar el HC-05, crea BALANCIN-BT y actualiza la lista")
                return
            if self.bb_trabajo_usb is not None and puerto == self.bb_puerto_usb:
                self.conectar.setChecked(False)
                self.statusBar().showMessage("El puerto USB se está usando para descargar la Blackbox", 6000)
                return
            try:
                self.ser = abrir_serie(puerto)
            except OSError as error:
                self.desconectar(f"No se pudo abrir {puerto}: {error}")
                return
            self.conexion_lista(puerto)
        else:
            self.parar()
            self.desconectar()

    def conexion_lista(self, puerto):
        self.es_bluetooth = puerto.startswith("/dev/rfcomm")
        self.buffer = b""
        self.ultimo_tel = -1.0
        self.ultimo_t_placa_ms = None
        self.armado = False
        self.tiempos.clear()
        for clave, serie in self.series.items():
            serie.clear()
            self.ultimo[clave] = 0.0
        self.curvas_pendientes = True
        self.pintar_onoff()
        self.setWindowTitle(f"Balancín ({puerto})")
        self.conectar.setText("Desconectar")
        self.puertos.setEnabled(False)
        if self.es_bluetooth:
            self.bb_etiqueta.setText("Blackbox · consultando la placa")
            self.enviar("bb status")

    def latido_bluetooth(self):
        if self.telemetria_activa():
            self.enviar("hb", informar=False)

    def telemetria_activa(self, ahora=None):
        ahora = time.monotonic() if ahora is None else ahora
        return (self.es_bluetooth and self.ultimo_tel >= 0
                and ahora - self.t0 - self.ultimo_tel < VIGENCIA_TEL_S)

    def desconectar(self, motivo=""):
        if self.ser:
            try:
                self.ser.close()
            except OSError:
                pass
        self.ser = None
        self.es_bluetooth = False
        self.armado = False
        self.ultimo_tel = -1.0
        self.detener_funcion()
        self.bb_estado = None
        self.bb_muestras = self.bb_crc = 0
        if self.bb_trabajo_usb is None:
            self.bb_etiqueta.setText("Blackbox · 1 kHz")
        self.conectar.setChecked(False)
        self.conectar.setText("Conectar")
        self.puertos.setEnabled(True)
        self.setWindowTitle("Balancín")
        if motivo:
            self.statusBar().showMessage(motivo, 10000)
            self.listar_puertos()

    def enviar(self, *ordenes, informar=True):
        if self.ser is None:
            self.statusBar().showMessage("Sin conexión: elige el puerto y pulsa Conectar", 5000)
            return False
        # El NUL invalida una orden anterior que haya quedado a medias.
        prefijo = b"\x00\n" if self.es_bluetooth else b""
        datos = b"".join(prefijo + orden.encode() + b"\n" for orden in ordenes)
        try:
            if self.ser.write(datos) != len(datos):
                raise TimeoutError("Escritura incompleta")
        except (BlockingIOError, TimeoutError, serial.SerialTimeoutException) as error:
            if informar:
                self.statusBar().showMessage(f"No se pudo enviar «{ordenes[-1]}»: {error}", 8000)
            return False
        except OSError as error:
            self.error_enlace("enviar", error)
            return False
        return True

    def error_enlace(self, operacion, error):
        enlace = "Bluetooth" if self.es_bluetooth else "USB"
        motivo = f"Se perdió la conexión {enlace} al {operacion}: {error}"
        LOG.warning("%s", motivo)
        self.desconectar(motivo)

    def alternar_onoff(self):
        """Apaga si el firmware dice que está armado; si no, enciende."""
        if self.armado:
            self.parar()
        else:
            self.armar()

    def armar(self):
        if self.bb_trabajo_usb is not None or not self.telemetria_activa():
            self.statusBar().showMessage("Para armar, espera la telemetría Bluetooth y termina la descarga USB", 6000)
            return False
        return self.enviar("hb", "1")

    def pintar_onoff(self):
        """ON (verde) con el control armado; OFF (gris) si no."""
        texto, color = ("ON  (Espacio / Esc = OFF)", "#2e7d32") if self.armado else ("OFF", "#757575")
        self.onoff.setText(texto)
        self.onoff.setStyleSheet(f"background:{color}; color:white; font-weight:bold; font-size:14px; padding:8px;")

    def parar(self):
        self.detener_funcion()
        return self.enviar("0")

    def referencia(self, grados):
        self.detener_funcion()
        return self.enviar(f"r {grados:.1f}")

    def alternar_funcion(self):
        if self.funcion_referencia is not None:
            self.referencia(0.0)
            return
        if not (self.telemetria_activa() and self.armado):
            self.statusBar().showMessage("Arma el PID por Bluetooth para generar una referencia", 6000)
            return
        try:
            referencia = compilar_referencia(self.expresion.text())
            referencia(0.0)
        except (ArithmeticError, TypeError, ValueError) as error:
            self.statusBar().showMessage(f"Función: {error}", 8000)
            return
        self.funcion_referencia = referencia
        self.funcion_inicio = time.monotonic()
        self.expresion.setReadOnly(True)
        self.boton_funcion.setText("Parar función")
        self.setFocus()
        self.paso_funcion()

    def detener_funcion(self):
        if self.funcion_referencia is not None:
            self.funcion_referencia = None
            self.expresion.setReadOnly(False)
            self.boton_funcion.setText("Generar referencia")

    def paso_funcion(self):
        if self.funcion_referencia is None:
            return
        ahora = time.monotonic()
        if not self.armado or not self.telemetria_activa(ahora):
            self.detener_funcion()
            return
        try:
            grados = self.funcion_referencia(ahora - self.funcion_inicio)
        except (ArithmeticError, TypeError, ValueError) as error:
            self.referencia(0.0)
            self.statusBar().showMessage(f"Función detenida: {error}", 8000)
            return
        grados = max(-REF_MAX, min(REF_MAX, grados))
        self.enviar(f"r {grados:.1f}", informar=False)

    # Grabación del monitor ----------------------------------------------------
    def alternar_grabacion(self):
        try:
            if self.archivo is None:
                self.iniciar_csv()
            else:
                self.cerrar_csv()
        except OSError as error:
            self.statusBar().showMessage(f"Error de grabación: {error}", 8000)
        finally:
            self.pintar_grabar()

    def iniciar_csv(self):
        CARPETA_DATOS.mkdir(parents=True, exist_ok=True)
        ruta = CARPETA_DATOS / f"{fecha_captura()}_balancin.csv"
        archivo = ruta.open("x", encoding="utf-8", newline="", buffering=1)
        escritor = csv.writer(archivo)
        try:
            escritor.writerow(COLUMNAS)
        except OSError:
            archivo.close()
            raise
        self.archivo, self.escritor = archivo, escritor
        self.fichero.setText(f"Grabando en {ruta.name}")

    def cerrar_csv(self):
        if self.archivo is None:
            return
        archivo = self.archivo
        self.archivo = self.escritor = None
        ruta = Path(archivo.name)
        self.pintar_grabar()
        try:
            archivo.close()
        except OSError:
            self.fichero.setText(f"Error al cerrar {ruta.name}")
            raise
        self.fichero.setText(f"Guardado: {ruta.name}")

    def pintar_grabar(self):
        self.grabar.setChecked(self.archivo is not None)
        if self.archivo is not None:
            texto, color = "■  TERMINAR GRABACIÓN", "#c62828"
        else:
            texto, color = "●  EMPEZAR A GRABAR CSV", "#1565c0"
        self.grabar.setText(texto)
        self.grabar.setStyleSheet(f"background:{color}; color:white; font-weight:bold; font-size:14px; padding:8px;")

    # Blackbox ----------------------------------------------------------------
    def preparar_blackbox(self):
        if self.bb_estado == "guardada" and self.bb_muestras:
            respuesta = QtWidgets.QMessageBox.question(
                self, "Preparar Blackbox",
                "La nueva captura sustituirá la grabación guardada en la placa. ¿Preparar?",
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
                QtWidgets.QMessageBox.No,
            )
            if respuesta != QtWidgets.QMessageBox.Yes:
                return
        if self.telemetria_activa() and not self.armado and self.bb_trabajo_usb is None:
            self.enviar("bb prepare")

    def grabar_blackbox(self):
        self.enviar("bb stop" if self.bb_estado == "grabando" else "bb start")

    def puerto_para_blackbox_usb(self):
        puertos = [p.device for p in serial.tools.list_ports.comports()
                   if (p.vid, p.pid) == USB_STM32]
        actual = self.puertos.currentData()
        if actual in puertos:
            return actual
        return puertos[0] if len(puertos) == 1 else None

    def descargar_blackbox_usb(self):
        if self.bb_trabajo_usb is not None:
            return
        if self.es_bluetooth and self.armado:
            self.statusBar().showMessage("Apaga el PID antes de descargar por USB", 6000)
            return
        puerto = self.puerto_para_blackbox_usb()
        if puerto is None:
            self.statusBar().showMessage(
                "Conecta el USB de la placa y, si hay varias placas, selecciona su puerto", 8000,
            )
            return
        self.iniciar_descarga_usb(puerto)

    def iniciar_descarga_usb(self, puerto):
        if self.bb_trabajo_usb is not None:
            return
        esperado = (self.bb_muestras, self.bb_crc) if self.bb_estado == "guardada" else None
        if getattr(self.ser, "port", None) == puerto:
            self.desconectar()  # El hilo de descarga usa el puerto en exclusiva.
        self.bb_puerto_usb = puerto
        self.bb_trabajo_usb = Trabajo(lambda trabajo: descargar_blackbox(puerto, esperado, trabajo), self)
        self.bb_trabajo_usb.progreso.connect(self.mostrar_avance_usb)
        self.bb_trabajo_usb.finished.connect(self.finalizar_descarga_usb)
        self.mostrar_avance_usb(0)
        self.bb_trabajo_usb.start()

    def mostrar_avance_usb(self, avance):
        self.bb_etiqueta.setText(f"Blackbox · descargando por USB {avance} %")

    def finalizar_descarga_usb(self):
        trabajo = self.bb_trabajo_usb
        self.bb_trabajo_usb = None
        self.bb_puerto_usb = None
        if self.cerrando:
            self.close()
        elif trabajo.error is not None:
            self.bb_etiqueta.setText(f"Blackbox · {trabajo.error}")
        else:
            self.mostrar_captura_guardada(*trabajo.resultado)
        trabajo.deleteLater()

    def mostrar_captura_guardada(self, ruta, perdidas):
        detalle = f" ({perdidas} muestras perdidas)" if perdidas else ""
        self.bb_etiqueta.setText(f"Guardado en {ruta.name}{detalle}")

    def paso_blackbox(self):
        if self.es_bluetooth and self.bb_estado in ESTADOS_TRANSITORIOS:
            self.enviar("bb status")

    def leer_blackbox(self, linea):
        campos = linea.split()
        if len(campos) in (6, 7, 8) and campos[1] == "STATUS":
            _, _, estado, muestras, _, crc = campos[:6]
            if estado not in ESTADOS_BLACKBOX:
                return
            try:
                self.bb_muestras, self.bb_crc = int(muestras), int(crc, 16)
            except ValueError:
                return
            cambio = estado != self.bb_estado
            self.bb_estado = estado
            if cambio and self.bb_trabajo_usb is None:
                self.bb_etiqueta.setText(f"Blackbox · {ESTADOS_BLACKBOX[estado]}")

    def pintar_blackbox(self):
        sin_descarga = self.telemetria_activa() and self.bb_trabajo_usb is None
        self.bb_preparar.setEnabled(sin_descarga and not self.armado and
                                   self.bb_estado in ("vacia", "guardada", "error_flash"))
        self.bb_grabar.setEnabled(sin_descarga and self.bb_estado in ("lista", "grabando"))
        self.bb_grabar.setText("Parar" if self.bb_estado == "grabando" else "Grabar")
        self.bb_bajar_usb.setEnabled(self.bb_trabajo_usb is None and
                                     (not self.es_bluetooth or not self.armado))

    # Lectura y dibujo -----------------------------------------------------------
    def leer(self):
        if self.ser is None:
            return
        try:
            disponibles = min(self.ser.in_waiting, 4096)
            datos = self.ser.read(disponibles) if disponibles else b""
        except OSError as error:
            self.error_enlace("leer", error)
            return
        if not datos:
            return
        *lineas, self.buffer = (self.buffer + datos).split(b"\n")
        if len(self.buffer) > MAX_LINEA:
            self.buffer = b"\x00"  # invalida la línea hasta el siguiente salto
        t = time.monotonic() - self.t0
        for linea in lineas:
            if len(linea) > MAX_LINEA:
                continue
            s = linea.decode(errors="replace").strip()
            if s.startswith("B "):
                self.leer_blackbox(s)
                continue
            m = TEL.fullmatch(s)
            if m:
                t_placa, arm, roll, p, ref = m.groups()
                campos_csv = (t_placa, arm, roll, "", "", p, ref, "", "", "")
            else:
                m = TEL_ANTIGUA.fullmatch(s)
                if not m:
                    continue
                g = m.groups()
                t_placa, arm, roll, p, ref = g[0], g[1], g[2], g[5], g[6]
                campos_csv = (*g[:8], *("" if campo == "-1" else campo for campo in g[8:]))
            self.armado = arm == "1"
            self.ultimo_tel = t
            t_placa_ms = int(t_placa)
            if self.ultimo_t_placa_ms is None or t_placa_ms < self.ultimo_t_placa_ms:
                self.origen_t_placa = t - t_placa_ms / 1000
            self.ultimo_t_placa_ms = t_placa_ms
            self.tiempos.append(self.origen_t_placa + t_placa_ms / 1000)
            valores = {"th": float(roll), "thd": float(p), "ref": float(ref)}
            for k, v in valores.items():
                self.series[k].append(v)
            self.ultimo.update(valores)
            self.curvas_pendientes = True
            if self.escritor is not None:
                try:
                    self.escritor.writerow([f"{t:.4f}", *campos_csv])
                except OSError as error:
                    with suppress(OSError):
                        self.cerrar_csv()
                    self.fichero.setText("Grabación interrumpida")
                    self.statusBar().showMessage(f"Error al escribir el CSV: {error}", 8000)

    def dibujar(self):
        t = time.monotonic() - self.t0
        if self.curvas_pendientes:
            tiempos = list(self.tiempos)
            for k, curva in self.curvas.items():
                curva.setData(tiempos, list(self.series[k]))
            self.curvas_pendientes = False
        self.graficas[0].setXRange(t - VENTANA_S, t, padding=0)
        for k, etiqueta in self.numeros.items():
            decimales = 2 if k == "ref" else 3
            etiqueta.setText(f"{self.ultimo[k]:8.{decimales}f}")
        self.pintar_onoff()
        self.pintar_blackbox()
        if self.ser is None:
            self.estado.setText("SIN CONEXIÓN")
            self.estado.setStyleSheet("color:#c62828;")
        elif not self.es_bluetooth:
            self.estado.setText("USB")
            self.estado.setStyleSheet("color:#555;")
        elif not self.telemetria_activa():
            self.estado.setText("SIN DATOS")
            self.estado.setStyleSheet("color:#c62828;")
        else:
            self.estado.setText("ARMADO" if self.armado else "DESARMADO")
            self.estado.setStyleSheet(f"color:{'#2e7d32' if self.armado else '#555'};")

    def closeEvent(self, evento):
        if not self.cerrando:
            self.cerrando = True
            if self.ser is not None:
                self.parar()
                self.desconectar()
            with suppress(OSError):
                self.cerrar_csv()
            if self.bb_trabajo_usb is not None:
                self.bb_trabajo_usb.requestInterruption()
        if self.bb_trabajo_usb is not None:
            evento.ignore()
        else:
            evento.accept()


def main():
    app = QtWidgets.QApplication(sys.argv)
    ventana = Monitor()
    ventana.show()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())

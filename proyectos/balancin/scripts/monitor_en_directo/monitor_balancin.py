"""Monitor del balancín: gráficas y órdenes por USB o Bluetooth.

Lee la telemetría que manda el firmware de balancin/balancin por Bluetooth (armado o no):
  "T <t ms> <arm> <roll> <pitch> <yaw> <p> <ref> <tau> <rpm M1> <rpm M3>"  a 100 Hz
Ángulos reales del firmware (cuerpo FRD, como Quan Quan): φ = roll y p, sin cambiar
el signo. φ > 0 = lado derecho abajo.
Órdenes: "1" arma el control, "0" lo apaga y para los motores y "r <grados>"
fija una referencia constante o generada a partir de una función de t a 50 Hz.

El puerto se elige en la ventana. USB se usa para descargar la Blackbox.
Botón ON/OFF para encender y apagar el control. Teclas: Espacio o Esc = OFF.
Al cerrar la ventana también se manda "0".

Puente TCP en 127.0.0.1:5005 para controlar el monitor desde un script.
Cada orden recibe una línea de respuesta que empieza por "ok" o "error":
  "1", "0", "r <°>"   se mandan a la placa igual que los botones
  "grabar <nombre>"   empieza un CSV ..._balancin_<nombre>.csv y devuelve su ruta
  "parar_grabacion"   lo cierra y devuelve su ruta
  "estado"            devuelve la última línea TEL y su antigüedad
El puente no bloquea nada de la ventana: Espacio/Esc y ON/OFF siguen mandando.
"""
import csv
import math
import re
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import serial
import serial.tools.list_ports
# Cargar PyQt5 primero para que pyqtgraph utilice la misma versión de Qt.
from PyQt5 import QtCore, QtGui, QtNetwork, QtWidgets
import pyqtgraph as pg

from blackbox_descarga import volcar_por_usb
from bluetooth_balancin import ConexionBluetooth, dispositivos_balancin, puertos_rfcomm
from referencia_funcion import compilar_referencia

CARPETA_DATOS = Path(__file__).resolve().parent / "datos"
VENTANA_S = 20.0                  # segundos visibles en las gráficas
MAX_PUNTOS = int(100 * VENTANA_S)  # la línea T llega a 100 Hz
TAU_MAX = 1000 * 2 * 0.175 * 4.88e-3 * 120  # mN·m, saturación a 920 DShot
TOPE = 30.0                       # grados, topes mecánicos
REF_MAX = 20.0                    # grados, límite de referencia del firmware con PID
REFERENCIA_PERIODO_MS = 20       # genera una referencia a 50 Hz
PUENTE_HOST = "127.0.0.1"  # solo local: nadie de fuera del PC puede mandar órdenes
PUENTE_PUERTO = 5005

N = r"([-\d.]+)"  # un número
TEL = re.compile(rf"T (\d+) ([01]) {N} {N} {N} {N} {N} {N} {N} {N}$")
# Columnas del CSV: t del PC y los campos de la línea T.
COLUMNAS = ["t_pc_s", "t_placa_ms", "arm", "roll_deg", "pitch_deg", "yaw_deg", "p_dps",
            "ref_deg", "tau_Nm", "rpm_m1", "rpm_m3"]


class AbrirBluetooth(QtCore.QThread):
    def __init__(self, direccion, parent):
        super().__init__(parent)
        self.direccion = direccion
        self.enlace = None
        self.error = None

    def run(self):
        try:
            self.enlace = ConexionBluetooth(self.direccion)
            self.enlace.socket.setblocking(False)
        except OSError as error:
            self.error = error
            if self.enlace is not None:
                self.enlace.close()
                self.enlace = None


class DescargarBlackboxUSB(QtCore.QThread):
    progreso = QtCore.pyqtSignal(int)

    def __init__(self, puerto, ruta, esperado, parent):
        super().__init__(parent)
        self.puerto = puerto
        self.ruta = ruta
        self.esperado = esperado
        self.error = None
        self.perdidas = 0

    def run(self):
        try:
            with serial.Serial(self.puerto, baudrate=115200, timeout=0.1,
                               write_timeout=1.0, exclusive=True) as enlace:
                enlace.reset_input_buffer()
                descarga, self.perdidas = volcar_por_usb(
                    enlace, self.progreso.emit, self.isInterruptionRequested, self.esperado,
                )
            if not self.isInterruptionRequested():
                if descarga.etiqueta:
                    base = self.ruta.stem.removesuffix("_balancin_blackbox")
                    self.ruta = self.ruta.with_name(f"{base}_{descarga.etiqueta}_balancin_blackbox.csv")
                descarga.guardar_csv(self.ruta)
        except (OSError, ValueError) as error:
            self.error = error


class Monitor(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Balancín")
        self.ser = None  # sin conectar hasta que se elija el puerto
        self.es_bluetooth = False
        self.abriendo_bt = None
        self.cerrar_al_conectar = False
        self.buffer = b""
        self.t0 = time.monotonic()
        self.ultimo_tel = -1.0  # instante de la última línea TEL (s)
        self.armado = False
        self.ultima_linea_tel = ""   # texto de la última línea T (orden "estado" del puente)
        self.ruta_csv = None         # CSV abierto o último cerrado
        self.funcion_referencia = None
        self.funcion_inicio = 0.0
        self.bb_estado = None
        self.bb_muestras = self.bb_crc = 0
        self.bb_trabajo_usb = None
        self.cerrar_tras_usb = False
        self.sufijo_csv = ""
        self.archivo = None
        self.escritor = None
        # Cada variable: (tiempos, valores)
        self.series = {k: (deque(maxlen=MAX_PUNTOS), deque(maxlen=MAX_PUNTOS))
                       for k in ("th", "ref", "thd", "tau", "m1", "m3")}
        self.ultimo = dict(th=0.0, ref=0.0, thd=0.0, tau=0.0, m1=0.0, m3=0.0)

        # Gráficas -----------------------------------------------------------
        pg.setConfigOptions(antialias=False, background="w", foreground="k")
        lienzo = pg.GraphicsLayoutWidget()
        g_th = lienzo.addPlot(row=0, col=0, labels={"left": "φ (°)"})
        g_thd = lienzo.addPlot(row=1, col=0, labels={"left": "p (°/s)"})
        g_tau = lienzo.addPlot(row=2, col=0, labels={"left": "τref (mN·m)"})
        g_rpm = lienzo.addPlot(row=3, col=0, labels={"left": "rpm", "bottom": "t (s)"})
        self.graficas = [g_th, g_thd, g_tau, g_rpm]
        for g in self.graficas:
            g.showGrid(x=True, y=True, alpha=0.3)
            g.addLegend(offset=(5, 5))
            if g is not g_th:
                g.setXLink(g_th)
        for y in (-TOPE, TOPE):
            g_th.addLine(y=y, pen=pg.mkPen("#999", style=QtCore.Qt.DashLine))
        for y in (-TAU_MAX, TAU_MAX):
            g_tau.addLine(y=y, pen=pg.mkPen("#999", style=QtCore.Qt.DashLine))
        self.curvas = {
            "th": g_th.plot(name="φ", pen=pg.mkPen("#1f77b4", width=2)),
            "ref": g_th.plot(name="φref", pen=pg.mkPen("#ff7f0e", width=2, style=QtCore.Qt.DashLine)),
            "thd": g_thd.plot(name="p (giróscopo)", pen=pg.mkPen("#2ca02c")),
            "tau": g_tau.plot(name="τref", pen=pg.mkPen("#9467bd")),
            "m1": g_rpm.plot(name="M1", pen=pg.mkPen("#1f77b4"), connect="finite"),
            "m3": g_rpm.plot(name="M3", pen=pg.mkPen("#d62728"), connect="finite"),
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
        for i, (k, texto) in enumerate([("th", "φ (°)"), ("ref", "φref (°)"), ("thd", "p (°/s)"),
                                        ("tau", "τref (mN·m)"), ("m1", "rpm M1"), ("m3", "rpm M3")]):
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
        panel.addSpacing(15)

        self.puente_etiqueta = QtWidgets.QLabel("")
        self.puente_etiqueta.setWordWrap(True)
        panel.addWidget(self.puente_etiqueta)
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
        self.iniciar_puente()
        self.temporizador(10, self.leer)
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
        t.timeout.connect(funcion)
        t.start(ms)

    def listar_puertos(self):
        """Rellena la lista y deja elegida la placa (STM32 0483:5740) si está."""
        actual = self.puertos.currentData()
        self.puertos.clear()
        try:
            dispositivos = dict(dispositivos_balancin())
        except OSError:
            dispositivos = {}  # la lista USB sigue disponible
        serie_bluetooth = {puerto: direccion for puerto, direccion in puertos_rfcomm().items()
                           if direccion in dispositivos}
        for p in sorted(serial.tools.list_ports.comports(), key=lambda p: p.device):
            if p.device in serie_bluetooth:
                etiqueta = f"BALANCIN-BT · {p.device}"
            elif p.description == "n/a":  # /dev/ttyS* sin hardware detrás
                continue
            else:
                etiqueta = f"{p.device}  {p.description}"
            self.puertos.addItem(etiqueta, p.device)
            if (p.device == actual or (actual is None and p.vid == 0x0483 and p.pid == 0x5740) or
                    (actual is not None and serie_bluetooth.get(p.device) == actual)):
                self.puertos.setCurrentIndex(self.puertos.count() - 1)
        for direccion, nombre in dispositivos.items():
            if direccion in serie_bluetooth.values():
                continue
            self.puertos.addItem(f"Bluetooth · {nombre} ({direccion})", direccion)
            if direccion == actual:
                self.puertos.setCurrentIndex(self.puertos.count() - 1)

    def alternar_conexion(self):
        if self.conectar.isChecked():
            puerto = self.puertos.currentData()
            if not puerto:
                self.desconectar("Selecciona un puerto USB o un HC-05 emparejado")
                return
            if not puerto.startswith("/dev/"):
                self.abriendo_bt = AbrirBluetooth(puerto, self)
                self.abriendo_bt.finished.connect(self.finalizar_conexion_bluetooth)
                self.conectar.setEnabled(False)
                self.conectar.setText("Conectando…")
                self.puertos.setEnabled(False)
                self.abriendo_bt.start()
                return
            try:
                self.ser = serial.Serial(puerto, timeout=0, exclusive=True)  # que nadie más lea el puerto a la vez
            except (OSError, serial.SerialException) as error:
                self.desconectar(f"No se pudo abrir {puerto}: {error}")
                return
            self.conexion_lista(puerto, puerto.startswith("/dev/rfcomm"))
        else:
            self.parar()
            self.desconectar()

    def finalizar_conexion_bluetooth(self):
        trabajo = self.abriendo_bt
        self.abriendo_bt = None
        self.conectar.setEnabled(True)
        self.ser = trabajo.enlace
        if self.cerrar_al_conectar:
            self.desconectar()
            self.close()
        elif trabajo.error is not None:
            self.desconectar(f"No se pudo abrir Bluetooth: {trabajo.error}")
        else:
            self.conexion_lista(f"Bluetooth {trabajo.direccion}", True)
        trabajo.deleteLater()

    def conexion_lista(self, puerto, es_bluetooth):
        self.es_bluetooth = es_bluetooth
        self.buffer = b""
        self.ultimo_tel = -1.0
        self.ultima_linea_tel = ""
        self.armado = False
        self.pintar_onoff()
        self.setWindowTitle(f"Balancín ({puerto})")
        self.conectar.setText("Desconectar")
        self.puertos.setEnabled(False)
        if self.es_bluetooth:
            self.bb_etiqueta.setText("Blackbox · consultando la placa")
            self.enviar("bb status")

    def latido_bluetooth(self):
        if self.es_bluetooth and self.ultimo_tel >= 0:
            if time.monotonic() - self.t0 - self.ultimo_tel < 0.3:
                self.enviar("hb")

    def desconectar(self, motivo=""):
        if self.ser:
            try:
                self.ser.close()
            except (OSError, serial.SerialException):
                pass
        self.ser = None
        self.es_bluetooth = False
        self.armado = False
        self.detener_funcion()
        self.bb_estado = None
        if self.bb_trabajo_usb is None:
            self.bb_etiqueta.setText("Blackbox · 1 kHz")
        self.conectar.setChecked(False)
        self.conectar.setText("Conectar")
        self.puertos.setEnabled(True)
        self.setWindowTitle("Balancín")
        if motivo:
            self.statusBar().showMessage(motivo, 10000)
            self.listar_puertos()

    def enviar(self, orden):
        if self.ser is None:
            self.statusBar().showMessage("Sin conexión: elige el puerto y pulsa Conectar", 5000)
            return
        try:
            datos = (orden + "\n").encode()
            if self.es_bluetooth:
                # Sincroniza el inicio aunque la orden anterior se haya cortado.
                datos = b"\x00\n" + datos
            self.ser.write(datos)
        except (OSError, serial.SerialException):
            self.desconectar("Se perdió la conexión con la placa")

    def alternar_onoff(self):
        """Apaga si el firmware dice que está armado; si no, enciende."""
        if self.armado:
            self.parar()
        else:
            self.enviar("1")

    def pintar_onoff(self):
        """ON (verde) con el control armado; OFF (gris) si no."""
        texto, color = ("ON  (Espacio / Esc = OFF)", "#2e7d32") if self.armado else ("OFF", "#757575")
        self.onoff.setText(texto)
        self.onoff.setStyleSheet(f"background:{color}; color:white; font-weight:bold; font-size:14px; padding:8px;")

    def parar(self):
        self.detener_funcion()
        self.enviar("0")

    def referencia(self, grados):
        self.detener_funcion()
        self.enviar(f"r {grados:.1f}")

    def alternar_funcion(self):
        if self.funcion_referencia is not None:
            self.referencia(0.0)
            return
        if not (self.es_bluetooth and self.armado):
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
        if not self.armado or ahora - self.t0 - self.ultimo_tel >= 0.3:
            self.detener_funcion()
            return
        try:
            grados = self.funcion_referencia(ahora - self.funcion_inicio)
        except (ArithmeticError, TypeError, ValueError) as error:
            self.referencia(0.0)
            self.statusBar().showMessage(f"Función detenida: {error}", 8000)
            return
        grados = max(-REF_MAX, min(REF_MAX, grados))
        self.enviar(f"r {grados:.1f}")

    # Grabación del monitor ----------------------------------------------------
    def alternar_grabacion(self):
        if self.grabar.isChecked():
            CARPETA_DATOS.mkdir(parents=True, exist_ok=True)
            ruta = CARPETA_DATOS / f"{datetime.now():%Y-%m-%d_%H-%M-%S}_balancin{self.sufijo_csv}.csv"
            self.archivo = open(ruta, "w", newline="", buffering=1)  # por líneas: no se pierde nada si se cierra de golpe
            self.escritor = csv.writer(self.archivo)
            self.escritor.writerow(COLUMNAS)
            self.ruta_csv = ruta
            self.fichero.setText(f"Grabando en {ruta.name}")
        else:
            self.archivo.close()
            self.fichero.setText(f"Guardado: {Path(self.archivo.name).name}")
            self.archivo = self.escritor = None
        self.pintar_grabar()

    def pintar_grabar(self):
        if self.grabar.isChecked():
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
        self.enviar("bb prepare")

    def grabar_blackbox(self):
        self.enviar("bb stop" if self.bb_estado == "grabando" else "bb start")

    def puerto_para_blackbox_usb(self):
        puertos = [p.device for p in serial.tools.list_ports.comports()
                   if (p.vid, p.pid) == (0x0483, 0x5740)]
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
        self.bb_trabajo_usb = DescargarBlackboxUSB(puerto, self.ruta_blackbox(), esperado, self)
        self.bb_trabajo_usb.progreso.connect(self.mostrar_avance_usb)
        self.bb_trabajo_usb.finished.connect(self.finalizar_descarga_usb)
        self.mostrar_avance_usb(0)
        self.bb_trabajo_usb.start()

    def mostrar_avance_usb(self, avance):
        self.bb_etiqueta.setText(f"Blackbox · descargando por USB {avance} %")

    def finalizar_descarga_usb(self):
        trabajo = self.bb_trabajo_usb
        self.bb_trabajo_usb = None
        if self.cerrar_tras_usb:
            self.close()
        elif trabajo.error is not None:
            self.bb_etiqueta.setText(f"Blackbox · {trabajo.error}")
        else:
            self.mostrar_captura_guardada(trabajo.ruta, trabajo.perdidas)
        trabajo.deleteLater()

    def ruta_blackbox(self):
        return CARPETA_DATOS / f"{datetime.now():%Y-%m-%d_%H-%M-%S-%f}_balancin_blackbox.csv"

    def mostrar_captura_guardada(self, ruta, perdidas):
        detalle = f" ({perdidas} muestras perdidas)" if perdidas else ""
        self.bb_etiqueta.setText(f"Guardado en {ruta.name}{detalle}")

    def paso_blackbox(self):
        if self.es_bluetooth and self.bb_estado in ("comprobando", "borrando", "marcando",
                                                     "cerrando", "confirmando"):
            self.enviar("bb status")

    def leer_blackbox(self, linea):
        campos = linea.split()
        if len(campos) in (6, 7, 8) and campos[1] == "STATUS":
            _, _, estado, muestras, _, crc = campos[:6]
            datos = {
                "sin_flash": "flash no detectada", "vacia": "sin captura",
                "comprobando": "comprobando memoria", "borrando": "preparando memoria",
                "marcando": "preparando memoria", "lista": "lista para grabar",
                "grabando": "grabando a 1 kHz", "cerrando": "cerrando captura",
                "confirmando": "cerrando captura", "guardada": "captura guardada en la placa",
                "ocupada": "la zona reservada contiene datos de otro formato",
                "error_flash": "error de la flash",
            }
            if estado not in datos:
                return
            try:
                self.bb_muestras, self.bb_crc = int(muestras), int(crc, 16)
            except ValueError:
                return
            cambio = estado != self.bb_estado
            self.bb_estado = estado
            if cambio and self.bb_trabajo_usb is None:
                self.bb_etiqueta.setText(f"Blackbox · {datos[estado]}")

    def pintar_blackbox(self):
        sin_descarga = self.es_bluetooth and self.bb_trabajo_usb is None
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
            if isinstance(self.ser, ConexionBluetooth):
                self.buffer += self.ser.read(4096)
            else:
                self.buffer += self.ser.read(self.ser.in_waiting or 1)
        except (OSError, serial.SerialException):
            self.desconectar("Se perdió la conexión con la placa (¿desenchufada o en modo BOOT?)")
            return
        *lineas, self.buffer = self.buffer.split(b"\n")
        t = time.monotonic() - self.t0
        for linea in lineas:
            s = linea.decode(errors="replace").strip()
            if s.startswith("B "):
                self.leer_blackbox(s)
                continue
            m = TEL.match(s)
            if not m:
                continue
            g = m.groups()  # t, arm, roll, pitch, yaw, p, ref, tau, rpm1, rpm3
            self.armado = g[1] == "1"
            self.ultimo_tel = t
            self.ultima_linea_tel = s
            rpm_csv = ["" if campo == "-1" else campo for campo in g[8:]]
            rpm_m1, rpm_m3 = (float(campo) if campo else math.nan for campo in rpm_csv)
            valores = dict(th=float(g[2]), thd=float(g[5]), ref=float(g[6]),
                           tau=float(g[7]) * 1000.0, m1=rpm_m1, m3=rpm_m3)
            for k, v in valores.items():
                self.series[k][0].append(t)
                self.series[k][1].append(v)
            self.ultimo.update(valores)
            if self.escritor:
                self.escritor.writerow([f"{t:.4f}", *g[:8], *rpm_csv])

    def dibujar(self):
        t = time.monotonic() - self.t0
        for k, curva in self.curvas.items():
            curva.setData(list(self.series[k][0]), list(self.series[k][1]))
        self.graficas[0].setXRange(t - VENTANA_S, t, padding=0)
        for k, etiqueta in self.numeros.items():
            valor = self.ultimo[k]
            if math.isnan(valor):
                etiqueta.setText("—")
            else:
                decimales = 1 if k in ("tau", "m1", "m3") else 2
                etiqueta.setText(f"{valor:8.{decimales}f}")
        self.pintar_onoff()
        self.pintar_blackbox()
        if self.ser is None:
            self.estado.setText("SIN CONEXIÓN")
            self.estado.setStyleSheet("color:#c62828;")
        elif not self.es_bluetooth:
            self.estado.setText("USB")
            self.estado.setStyleSheet("color:#555;")
        elif t - self.ultimo_tel > 0.3:  # la línea T llega a 100 Hz
            self.estado.setText("SIN DATOS")
            self.estado.setStyleSheet("color:#c62828;")
        else:
            self.estado.setText("ARMADO" if self.armado else "DESARMADO")
            self.estado.setStyleSheet(f"color:{'#2e7d32' if self.armado else '#555'};")

    # Puente TCP ----------------------------------------------------------------
    # Todo corre en el bucle de eventos de Qt (sin hilos): una orden del puente se
    # atiende entre dos eventos de la ventana, igual que un clic. Por eso Espacio,
    # Esc y ON/OFF responden siempre, haya o no un script conectado.
    def iniciar_puente(self):
        self.puente = QtNetwork.QTcpServer(self)
        self.puente.newConnection.connect(self.puente_nueva_conexion)
        self.puente_clientes = []
        if self.puente.listen(QtNetwork.QHostAddress(PUENTE_HOST), PUENTE_PUERTO):
            self.pintar_puente()
        else:
            self.puente_etiqueta.setText(f"Puente TCP: no se pudo abrir el puerto {PUENTE_PUERTO} "
                                         f"({self.puente.errorString()})")

    def pintar_puente(self):
        n = len(self.puente_clientes)
        self.puente_etiqueta.setText(f"Puente TCP {PUENTE_HOST}:{PUENTE_PUERTO}: "
                                     + (f"{n} cliente(s) conectado(s)" if n else "a la espera"))

    def puente_nueva_conexion(self):
        while self.puente.hasPendingConnections():
            sock = self.puente.nextPendingConnection()
            self.puente_clientes.append(sock)
            sock.readyRead.connect(lambda s=sock: self.puente_leer(s))
            sock.disconnected.connect(lambda s=sock: self.puente_cerrar(s))
        self.pintar_puente()

    def puente_cerrar(self, sock):
        if sock in self.puente_clientes:
            self.puente_clientes.remove(sock)
        sock.deleteLater()
        self.pintar_puente()

    def puente_leer(self, sock):
        """Atiende cada línea completa que haya llegado y contesta con otra línea."""
        while sock.canReadLine():
            orden = bytes(sock.readLine()).decode(errors="replace").strip()
            if not orden:
                continue
            try:
                respuesta = self.puente_orden(orden)
            except Exception as error:  # que un fallo del puente no tumbe la ventana
                respuesta = f"error {type(error).__name__}: {error}"
            sock.write((respuesta + "\n").encode())

    def puente_orden(self, orden):
        """Ejecuta una orden del puente y devuelve la línea de respuesta."""
        partes = orden.split()
        nombre, args = partes[0], partes[1:]
        if nombre in ("1", "0", "r"):
            # Se avisa en la barra de estado para que se vea en la ventana qué ha mandado el script.
            self.statusBar().showMessage(f"Puente: {orden}", 5000)
            if self.ser is None:
                return "error sin conexión con la placa"

        if nombre == "0" and not args:
            self.parar()
            return "ok 0"

        if nombre == "1" and not args:
            self.enviar("1")
            return "ok 1"

        if nombre == "r" and len(args) == 1:
            grados = float(args[0])
            if not math.isfinite(grados) or abs(grados) > REF_MAX:
                return f"error referencia fuera de ±{REF_MAX:g}°"
            self.referencia(grados)
            return f"ok r {grados:.1f}"

        if nombre == "grabar" and args:
            sufijo = re.sub(r"[^\w-]", "_", "_".join(args))  # solo letras, números, _ y - en el nombre
            if self.grabar.isChecked():  # si ya grababa, cierra ese CSV antes
                self.grabar.setChecked(False)
                self.alternar_grabacion()
            self.sufijo_csv = f"_{sufijo}"
            self.grabar.setChecked(True)
            self.alternar_grabacion()
            self.sufijo_csv = ""
            return f"ok {self.ruta_csv}"

        if nombre == "parar_grabacion" and not args:
            if not self.grabar.isChecked():
                return "error no se está grabando"
            self.grabar.setChecked(False)
            self.alternar_grabacion()
            return f"ok {self.ruta_csv}"

        if nombre == "estado" and not args:
            if self.ser is None:
                return "error sin conexión con la placa"
            if not self.ultima_linea_tel:
                return "error aún no ha llegado la línea T"
            edad = time.monotonic() - self.t0 - self.ultimo_tel
            return f"ok edad={edad:.3f} {self.ultima_linea_tel}"

        return f"error orden no reconocida: {orden}"

    def closeEvent(self, evento):
        if self.bb_trabajo_usb is not None:
            self.cerrar_tras_usb = True
            self.bb_trabajo_usb.requestInterruption()
            evento.ignore()
            return
        if self.abriendo_bt is not None:
            self.cerrar_al_conectar = True
            evento.ignore()
            return
        self.puente.close()  # deja de aceptar clientes y suelta los que haya
        for sock in self.puente_clientes:
            sock.disconnected.disconnect()  # que no repinte la etiqueta con la ventana ya cerrándose
            sock.abort()
        self.puente_clientes.clear()
        if self.ser:
            self.parar()
            self.desconectar()
        if self.archivo:
            self.archivo.close()
        evento.accept()


if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    ventana = Monitor()
    ventana.show()
    sys.exit(app.exec_())

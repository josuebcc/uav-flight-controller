"""Monitor del balancín: gráficas en tiempo real y órdenes por USB.

Lee lo que manda el firmware de balancin/balancin por el puerto serie:
  - CTL (200 Hz, con el control armado): theta, theta_dot, theta_ref, tau_ref y rpm de M1 y M3.
  - EST y MOT (10 Hz cada una, desarmado): ángulo, velocidad y rpm.
y manda las órdenes "a" (armar), "0" (parar) y "r <grados>" (referencia), también
como senoidal: centro + A·sin(2π·f·t), enviada a 50 Hz. El barrido en frecuencia recorre
BARRIDO con PERIODOS periodos en cada frecuencia y lo graba en un CSV (_barrido.csv), que
analiza bode_balancin.py.

El puerto se elige en la ventana (por defecto, la placa: STM32 0483:5740).
Teclas: Espacio o Esc = PARAR. Al cerrar la ventana también se manda "0".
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
from PyQt5 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg

CARPETA_DATOS = Path(__file__).resolve().parents[1] / "datos"
VENTANA_S = 20.0                  # segundos visibles en las gráficas
MAX_PUNTOS = int(200 * VENTANA_S)  # CTL llega a 200 Hz
TAU_MAX = 205.0                   # mN·m, saturación del par en control.c
TOPE = 30.0                       # grados, topes mecánicos
REF_MAX = 20.0                    # grados, el firmware satura la referencia a ±20°
SENO_PERIODO_MS = 20              # la senoidal se manda a 50 Hz
# Barrido en frecuencia: (f en Hz, amplitud en grados). Desde 1,5 Hz se baja la amplitud
# para que el par no sature (±205 mN·m). Unos 3 min y cuarto en total.
BARRIDO = [(0.1, 5.0), (0.2, 5.0), (0.3, 5.0), (0.5, 5.0), (0.7, 5.0), (1.0, 5.0),
           (1.5, 3.0), (2.0, 3.0), (3.0, 2.0)]
PERIODOS = 8                      # periodos por frecuencia; el análisis descarta el primero

CTL = re.compile(r"CTL t=(\d+) th=([-\d.]+) thd=([-\d.]+) ref=([-\d.]+) tau=([-\d.]+) rpm=\(([\d.]+),([\d.]+)\)")
EST = re.compile(r"EST ang_deg=\(([-\d.]+),[-\d.]+,[-\d.]+\) vel_dps=\(([-\d.]+)")
MOT = re.compile(r"MOT rpm=\(([\d.]+),[\d.]+,([\d.]+)")
COLUMNAS = ["t_pc_s", "linea", "t_placa_ms", "th_deg", "thd_dps", "ref_deg", "tau_mNm", "rpm_m1", "rpm_m3",
            "f_seno_hz"]  # frecuencia de la senoidal en marcha (vacío si no hay)


class Monitor(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Balancín")
        self.resize(1350, 880)
        self.ser = None  # sin conectar hasta que se elija el puerto
        self.buffer = b""
        self.t0 = time.monotonic()
        self.ultimo_ctl = -1.0
        self.archivo = None
        self.escritor = None
        # Cada variable: (tiempos, valores)
        self.series = {k: (deque(maxlen=MAX_PUNTOS), deque(maxlen=MAX_PUNTOS))
                       for k in ("th", "ref", "thd", "tau", "m1", "m3")}
        self.ultimo = dict(th=0.0, ref=0.0, thd=0.0, tau=0.0, m1=0.0, m3=0.0)

        # Gráficas -----------------------------------------------------------
        pg.setConfigOptions(antialias=False, background="w", foreground="k")
        lienzo = pg.GraphicsLayoutWidget()
        g_th = lienzo.addPlot(row=0, col=0, labels={"left": "θ (°)"})
        g_thd = lienzo.addPlot(row=1, col=0, labels={"left": "θ̇ (°/s)"})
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
            "th": g_th.plot(name="θ", pen=pg.mkPen("#1f77b4", width=2)),
            "ref": g_th.plot(name="θref", pen=pg.mkPen("#ff7f0e", width=2, style=QtCore.Qt.DashLine)),
            "thd": g_thd.plot(name="θ̇ (giróscopo)", pen=pg.mkPen("#2ca02c")),
            "tau": g_tau.plot(name="τref", pen=pg.mkPen("#9467bd")),
            "m1": g_rpm.plot(name="M1", pen=pg.mkPen("#1f77b4")),
            "m3": g_rpm.plot(name="M3", pen=pg.mkPen("#d62728")),
        }

        # Panel lateral -------------------------------------------------------
        panel = QtWidgets.QVBoxLayout()
        fila = QtWidgets.QHBoxLayout()
        self.puertos = QtWidgets.QComboBox()
        self.puertos.setFocusPolicy(QtCore.Qt.NoFocus)
        fila.addWidget(self.puertos, stretch=1)
        fila.addWidget(self.boton("↻", self.listar_puertos))
        panel.addLayout(fila)
        self.conectar = self.boton("Conectar", self.alternar_conexion)
        self.conectar.setCheckable(True)
        panel.addWidget(self.conectar)
        panel.addSpacing(10)
        self.estado = QtWidgets.QLabel()
        self.estado.setAlignment(QtCore.Qt.AlignCenter)
        self.estado.setFont(QtGui.QFont("Sans", 18, QtGui.QFont.Bold))
        panel.addWidget(self.estado)

        self.numeros = {}
        rejilla = QtWidgets.QGridLayout()
        for i, (k, texto) in enumerate([("th", "θ (°)"), ("ref", "θref (°)"), ("thd", "θ̇ (°/s)"),
                                        ("tau", "τref (mN·m)"), ("m1", "rpm M1"), ("m3", "rpm M3")]):
            rejilla.addWidget(QtWidgets.QLabel(texto), i, 0)
            self.numeros[k] = QtWidgets.QLabel("-")
            self.numeros[k].setFont(QtGui.QFont("Monospace", 14))
            self.numeros[k].setAlignment(QtCore.Qt.AlignRight)
            rejilla.addWidget(self.numeros[k], i, 1)
        panel.addLayout(rejilla)
        panel.addSpacing(15)

        armar = self.boton("ARMAR", lambda: self.enviar("a"), "#2e7d32")
        parar = self.boton("PARAR  (Espacio / Esc)", self.parar, "#c62828")
        parar.setMinimumHeight(70)
        panel.addWidget(armar)
        panel.addWidget(parar)
        panel.addSpacing(15)

        panel.addWidget(QtWidgets.QLabel("Referencia (°), con el control armado:"))
        fila = QtWidgets.QHBoxLayout()
        for grados in (-10, 0, 10):
            fila.addWidget(self.boton(f"{grados:+d}°" if grados else "0°", lambda _=0, g=grados: self.referencia(g)))
        panel.addLayout(fila)
        fila = QtWidgets.QHBoxLayout()
        self.ref_caja = self.caja(-REF_MAX, REF_MAX, 0.0, 1.0, 1)
        fila.addWidget(self.ref_caja)
        fila.addWidget(self.boton("Enviar", lambda: self.referencia(self.ref_caja.value())))
        panel.addLayout(fila)
        panel.addSpacing(15)

        panel.addWidget(QtWidgets.QLabel("Senoidal: θref = centro + A·sin(2π·f·t)"))
        rejilla = QtWidgets.QGridLayout()
        self.seno_a = self.caja(0.0, REF_MAX, 5.0, 1.0, 1)
        self.seno_f = self.caja(0.02, 5.0, 0.5, 0.1, 2)
        self.seno_c = self.caja(-REF_MAX, REF_MAX, 0.0, 1.0, 1)
        for i, (texto, caja) in enumerate([("Amplitud A (°)", self.seno_a), ("Frecuencia f (Hz)", self.seno_f),
                                           ("Centro (°)", self.seno_c)]):
            rejilla.addWidget(QtWidgets.QLabel(texto), i, 0)
            rejilla.addWidget(caja, i, 1)
        panel.addLayout(rejilla)
        self.seno = self.boton("", self.alternar_seno)
        self.seno.setCheckable(True)
        self.pintar_seno()
        panel.addWidget(self.seno)
        self.barrido = self.boton("", self.alternar_barrido)
        self.barrido.setCheckable(True)
        self.pintar_barrido()
        panel.addWidget(self.barrido)
        self.barrido_info = QtWidgets.QLabel("")
        panel.addWidget(self.barrido_info)
        self.barrido_i = None  # índice de BARRIDO en marcha; None = sin barrido
        self.barrido_graba = False
        self.fase = 0.0
        self.t_seno = 0.0
        panel.addSpacing(15)

        self.grabar = self.boton("", self.alternar_grabacion)
        self.grabar.setCheckable(True)
        self.grabar.setMinimumHeight(50)
        self.pintar_grabar()
        panel.addWidget(self.grabar)
        self.fichero = QtWidgets.QLabel("")
        self.fichero.setWordWrap(True)
        panel.addWidget(self.fichero)
        panel.addStretch()

        central = QtWidgets.QWidget()
        cuerpo = QtWidgets.QHBoxLayout(central)
        cuerpo.addWidget(lienzo, stretch=1)
        lateral = QtWidgets.QWidget()
        lateral.setLayout(panel)
        lateral.setFixedWidth(280)
        cuerpo.addWidget(lateral)
        self.setCentralWidget(central)

        for tecla in (QtCore.Qt.Key_Space, QtCore.Qt.Key_Escape):
            atajo = QtWidgets.QShortcut(QtGui.QKeySequence(tecla), self)
            atajo.setContext(QtCore.Qt.ApplicationShortcut)
            atajo.activated.connect(self.parar)

        self.listar_puertos()
        self.temporizador(10, self.leer)
        self.temporizador(33, self.dibujar)
        self.temporizador(SENO_PERIODO_MS, self.paso_seno)

    # Utilidades ---------------------------------------------------------------
    def boton(self, texto, accion, color=None):
        b = QtWidgets.QPushButton(texto)
        b.setFocusPolicy(QtCore.Qt.NoFocus)  # que Espacio no pulse el botón que tenga el foco
        if color:
            b.setStyleSheet(f"background:{color}; color:white; font-weight:bold; font-size:14px; padding:8px;")
        b.clicked.connect(accion)
        return b

    def caja(self, minimo, maximo, valor, paso, decimales):
        c = QtWidgets.QDoubleSpinBox()
        c.setRange(minimo, maximo)
        c.setSingleStep(paso)
        c.setDecimals(decimales)
        c.setValue(valor)
        return c

    def temporizador(self, ms, funcion):
        t = QtCore.QTimer(self)
        t.timeout.connect(funcion)
        t.start(ms)

    def listar_puertos(self):
        """Rellena la lista y deja elegida la placa (STM32 0483:5740) si está."""
        actual = self.puertos.currentData()
        self.puertos.clear()
        for p in sorted(serial.tools.list_ports.comports(), key=lambda p: p.device):
            if p.description == "n/a":  # /dev/ttyS* sin hardware detrás
                continue
            self.puertos.addItem(f"{p.device}  {p.description}", p.device)
            if p.device == actual or (actual is None and p.vid == 0x0483 and p.pid == 0x5740):
                self.puertos.setCurrentIndex(self.puertos.count() - 1)

    def alternar_conexion(self):
        if self.conectar.isChecked():
            puerto = self.puertos.currentData()
            try:
                self.ser = serial.Serial(puerto, timeout=0, exclusive=True)  # que nadie más lea el puerto a la vez
            except (OSError, serial.SerialException) as error:
                self.desconectar(f"No se pudo abrir {puerto}: {error}")
                return
            self.buffer = b""
            self.setWindowTitle(f"Balancín ({puerto})")
            self.conectar.setText("Desconectar")
            self.puertos.setEnabled(False)
        else:
            self.parar()
            self.desconectar()

    def desconectar(self, motivo=""):
        if self.ser:
            try:
                self.ser.close()
            except (OSError, serial.SerialException):
                pass
        self.ser = None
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
            self.ser.write((orden + "\n").encode())
        except (OSError, serial.SerialException):
            self.desconectar("Se perdió la conexión con la placa")

    def parar(self):
        if self.barrido_i is not None:
            self.fin_barrido()
        self.seno.setChecked(False)  # también para la senoidal
        self.pintar_seno()
        self.enviar("0")

    def referencia(self, grados):
        self.enviar(f"r {grados:.1f}")
        self.setFocus()  # quita el foco de la caja para que Espacio vuelva a parar

    def alternar_seno(self):
        if self.seno.isChecked():
            self.fase = 0.0
            self.t_seno = time.monotonic()
        else:
            self.referencia(self.seno_c.value())  # al acabar, vuelve al centro
            if self.barrido_i is not None:
                self.fin_barrido()
        self.setFocus()
        self.pintar_seno()

    def alternar_barrido(self):
        if not self.barrido.isChecked():
            self.fin_barrido()
            return
        if time.monotonic() - self.t0 - self.ultimo_ctl > 0.3:
            self.barrido.setChecked(False)
            self.statusBar().showMessage("Arma el control antes de empezar el barrido", 5000)
            return
        self.barrido_i = 0
        self.seno_f.setValue(BARRIDO[0][0])
        self.seno_a.setValue(BARRIDO[0][1])
        self.seno_f.setEnabled(False)
        self.seno_a.setEnabled(False)
        if not self.grabar.isChecked():  # el barrido se graba en su propio CSV
            self.grabar.setChecked(True)
            self.alternar_grabacion()
            self.barrido_graba = True
        self.seno.setChecked(True)
        self.alternar_seno()
        self.pintar_barrido()

    def fin_barrido(self):
        self.barrido_i = None
        self.seno_f.setEnabled(True)
        self.seno_a.setEnabled(True)
        if self.seno.isChecked():
            self.seno.setChecked(False)
            self.alternar_seno()
        if self.barrido_graba:
            self.grabar.setChecked(False)
            self.alternar_grabacion()
            self.barrido_graba = False
        self.barrido.setChecked(False)
        self.barrido_info.setText("")
        self.pintar_barrido()

    def pintar_barrido(self):
        if self.barrido.isChecked():
            texto, color = "■  PARAR BARRIDO", "#c62828"
        else:
            texto, color = "▶  BARRIDO EN FRECUENCIA", "#ef6c00"
        self.barrido.setText(texto)
        self.barrido.setStyleSheet(f"background:{color}; color:white; font-weight:bold; font-size:14px; padding:8px;")

    def pintar_seno(self):
        if self.seno.isChecked():
            texto, color = "■  PARAR SENOIDAL", "#c62828"
        else:
            texto, color = "▶  EMPEZAR SENOIDAL", "#6a1b9a"
        self.seno.setText(texto)
        self.seno.setStyleSheet(f"background:{color}; color:white; font-weight:bold; font-size:14px; padding:8px;")

    def paso_seno(self):
        if not self.seno.isChecked():
            return
        # La fase se acumula paso a paso: cambiar f en marcha no da saltos en la referencia.
        ahora = time.monotonic()
        self.fase += 2.0 * math.pi * self.seno_f.value() * (ahora - self.t_seno)
        self.t_seno = ahora
        if self.barrido_i is not None:
            # Cada frecuencia acaba en un número entero de periodos (sin = 0): el cambio no da saltos.
            if self.fase >= 2.0 * math.pi * PERIODOS:
                self.fase -= 2.0 * math.pi * PERIODOS
                self.barrido_i += 1
                if self.barrido_i == len(BARRIDO):
                    self.fin_barrido()
                    return
                self.seno_f.setValue(BARRIDO[self.barrido_i][0])
                self.seno_a.setValue(BARRIDO[self.barrido_i][1])
            f = BARRIDO[self.barrido_i][0]
            periodo = int(self.fase / (2.0 * math.pi)) + 1
            quedan = (PERIODOS - self.fase / (2.0 * math.pi)) / f + sum(PERIODOS / g for g, _ in BARRIDO[self.barrido_i + 1:])
            self.barrido_info.setText(f"{f:g} Hz ({self.barrido_i + 1}/{len(BARRIDO)}), periodo {periodo}/{PERIODOS}"
                                      f"\nquedan {quedan:.0f} s")
        ref = self.seno_c.value() + self.seno_a.value() * math.sin(self.fase)
        self.enviar(f"r {max(-REF_MAX, min(REF_MAX, ref)):.2f}")

    def alternar_grabacion(self):
        if self.grabar.isChecked():
            CARPETA_DATOS.mkdir(parents=True, exist_ok=True)
            nombre = "barrido" if self.barrido_i is not None else "balancin"
            ruta = CARPETA_DATOS / f"{datetime.now():%Y-%m-%d_%H-%M-%S}_{nombre}.csv"
            self.archivo = open(ruta, "w", newline="", buffering=1)  # por líneas: no se pierde nada si se cierra de golpe
            self.escritor = csv.writer(self.archivo)
            self.escritor.writerow(COLUMNAS)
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

    # Lectura y dibujo -----------------------------------------------------------
    def leer(self):
        if self.ser is None:
            return
        try:
            self.buffer += self.ser.read(self.ser.in_waiting or 1)
        except (OSError, serial.SerialException):
            self.desconectar("Se perdió la conexión con la placa (¿desenchufada o en modo BOOT?)")
            return
        *lineas, self.buffer = self.buffer.split(b"\n")
        t = time.monotonic() - self.t0
        for linea in lineas:
            s = linea.decode(errors="replace").strip()
            t_placa = ""
            if m := CTL.match(s):
                t_placa, th, thd, ref, tau, m1, m3 = m.groups()
                valores = dict(th=float(th), thd=float(thd), ref=float(ref),
                               tau=float(tau) * 1000.0, m1=float(m1), m3=float(m3))
                self.ultimo_ctl = t
            elif m := EST.match(s):
                # theta = -roll y theta_dot = -p, como en controller/control.c
                valores = dict(th=-float(m[1]), thd=-float(m[2]))
            elif m := MOT.match(s):
                valores = dict(m1=float(m[1]), m3=float(m[2]))
            else:
                continue
            for k, v in valores.items():
                self.series[k][0].append(t)
                self.series[k][1].append(v)
            self.ultimo.update(valores)
            if self.escritor:
                self.escritor.writerow([f"{t:.4f}", s.split()[0], t_placa]
                                       + [valores.get(k, "") for k in ("th", "thd", "ref", "tau", "m1", "m3")]
                                       + [self.seno_f.value() if self.seno.isChecked() else ""])

    def dibujar(self):
        t = time.monotonic() - self.t0
        for k, curva in self.curvas.items():
            curva.setData(list(self.series[k][0]), list(self.series[k][1]))
        self.graficas[0].setXRange(t - VENTANA_S, t, padding=0)
        for k, etiqueta in self.numeros.items():
            etiqueta.setText(f"{self.ultimo[k]:8.1f}" if k in ("tau", "m1", "m3") else f"{self.ultimo[k]:8.2f}")
        if self.ser is None:
            self.estado.setText("SIN CONEXIÓN")
            self.estado.setStyleSheet("color:#c62828;")
        else:
            armado = t - self.ultimo_ctl < 0.3  # CTL solo llega con el control armado
            if self.barrido_i is not None and not armado:
                self.fin_barrido()  # se desarmó (p. ej. por el corte de 40°): no seguir mandando referencias
                self.statusBar().showMessage("Barrido interrumpido: el control se desarmó", 10000)
            self.estado.setText("ARMADO" if armado else "DESARMADO")
            self.estado.setStyleSheet(f"color:{'#2e7d32' if armado else '#555'};")

    def closeEvent(self, evento):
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

import sys
import csv
import time
from collections import deque
import serial
import serial.tools.list_ports
import numpy as np
import pyqtgraph as pg
from PyQt5 import QtWidgets, QtCore

# ==============================================================================
# PARÁMETROS DE CALIBRACIÓN DEL HARDWARE (GEPRCF405 - PC0 Corriente / PC1 Voltaje)
# ==============================================================================
V_REF = 3.3
ADC_MAX = 4095.0
ESCALA_VOLTAJE = 11.41          # Calibrado en PC1 (ADC1_IN11) -> ~12.00 V
ESCALA_CORRIENTE = 184.4        # Escala oficial GEPRC (current_scale = 179 -> 17.9 mV/A) en PC0
OFFSET_CORRIENTE_V = 0.0        # Offset inicial en PC0 (se ajusta exacto al pulsar Tarar)
CORRIENTE_REPOSO_FUENTE = 0.041 # Consumo base de la controladora + ESC (41 mA)

VENTANA_FILTRO = 30             # Media móvil de 30 muestras (~30 ms) para eliminar rizado PWM
MAX_PUNTOS_MEMORIA = 60000      # Guarda los últimos 60 segundos a 1 kHz


class BancoMotorApp(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Banco de Caracterización de Motores - Telemetría 1 kHz")
        self.resize(1350, 880)

        self.ser = None
        self.pausado = False
        self.grabando = False
        self.csv_file = None
        self.csv_writer = None
        self.t0_us = None
        self.offset_curr_v = OFFSET_CORRIENTE_V

        # Búferes cortos para filtrado en tiempo real (elimina rizado PWM)
        self.filtro_v_curr = deque(maxlen=VENTANA_FILTRO)
        self.filtro_volt = deque(maxlen=VENTANA_FILTRO)

        # Búferes circulares en RAM para gráficas
        self.buf_t = deque(maxlen=MAX_PUNTOS_MEMORIA)
        self.buf_rpm = deque(maxlen=MAX_PUNTOS_MEMORIA)
        self.buf_curr = deque(maxlen=MAX_PUNTOS_MEMORIA)
        self.buf_volt = deque(maxlen=MAX_PUNTOS_MEMORIA)
        self.buf_pow = deque(maxlen=MAX_PUNTOS_MEMORIA)

        self._init_ui()

        # Refresco de gráficas a ~30 FPS
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.actualizar_datos)
        self.timer.start(33)

    def _init_ui(self):
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        layout = QtWidgets.QVBoxLayout(central)

        # --- BARRA SUPERIOR 1: CONEXIÓN, GAS Y GRABACIÓN ---
        top_bar = QtWidgets.QHBoxLayout()

        self.combo_puertos = QtWidgets.QComboBox()
        self.refrescar_puertos()
        top_bar.addWidget(QtWidgets.QLabel("Puerto:"))
        top_bar.addWidget(self.combo_puertos)

        btn_refresh = QtWidgets.QPushButton("↻")
        btn_refresh.setFixedWidth(30)
        btn_refresh.clicked.connect(self.refrescar_puertos)
        top_bar.addWidget(btn_refresh)

        self.btn_conectar = QtWidgets.QPushButton("Conectar")
        self.btn_conectar.setStyleSheet("background-color: #2e7d32; color: white; font-weight: bold;")
        self.btn_conectar.clicked.connect(self.toggle_conexion)
        top_bar.addWidget(self.btn_conectar)

        top_bar.addSpacing(15)

        # Control de Gas (DShot 0 - 2047)
        top_bar.addWidget(QtWidgets.QLabel("Gas (0-2047):"))
        self.input_gas = QtWidgets.QSpinBox()
        self.input_gas.setRange(0, 2047)
        self.input_gas.setSingleStep(25)
        self.input_gas.setFixedWidth(80)
        top_bar.addWidget(self.input_gas)

        btn_enviar_gas = QtWidgets.QPushButton("Enviar Gas")
        btn_enviar_gas.clicked.connect(lambda: self.enviar_gas(self.input_gas.value()))
        top_bar.addWidget(btn_enviar_gas)

        for val in [0, 100, 250, 500, 1000]:
            b = QtWidgets.QPushButton(str(val))
            b.setFixedWidth(45)
            if val == 0:
                b.setStyleSheet("background-color: #c62828; color: white; font-weight: bold;")
            b.clicked.connect(lambda _, v=val: self.enviar_gas(v))
            top_bar.addWidget(b)

        top_bar.addSpacing(15)

        # Botón para tarar la corriente en reposo a 41 mA con promedio limpio
        btn_tarar = QtWidgets.QPushButton("Tarar I (41 mA)")
        btn_tarar.clicked.connect(self.tarar_corriente)
        top_bar.addWidget(btn_tarar)

        # Botón Grabar CSV
        self.btn_grabar = QtWidgets.QPushButton("⏺ Grabar CSV")
        self.btn_grabar.setCheckable(True)
        self.btn_grabar.clicked.connect(self.toggle_grabacion)
        top_bar.addWidget(self.btn_grabar)

        layout.addLayout(top_bar)

        # --- BARRA SUPERIOR 2: HERRAMIENTAS DE ZOOM INDEPENDIENTE X / Y ---
        zoom_bar = QtWidgets.QHBoxLayout()

        self.btn_pausa = QtWidgets.QPushButton("⏸ Pausar Vista")
        self.btn_pausa.setCheckable(True)
        self.btn_pausa.clicked.connect(self.toggle_pausa)
        zoom_bar.addWidget(self.btn_pausa)

        zoom_bar.addSpacing(10)
        zoom_bar.addWidget(QtWidgets.QLabel("Modo Ratón:"))

        self.radio_pan = QtWidgets.QRadioButton("Mover (Pan)")
        self.radio_pan.setChecked(True)
        self.radio_pan.toggled.connect(self.cambiar_modo_raton)
        zoom_bar.addWidget(self.radio_pan)

        self.radio_rect = QtWidgets.QRadioButton("Caja de Zoom (Seleccionar área)")
        self.radio_rect.toggled.connect(self.cambiar_modo_raton)
        zoom_bar.addWidget(self.radio_rect)

        zoom_bar.addSpacing(15)
        zoom_bar.addWidget(QtWidgets.QLabel("Rueda del ratón amplía:"))

        self.chk_zoom_x = QtWidgets.QCheckBox("Eje X (Tiempo)")
        self.chk_zoom_x.setChecked(True)
        self.chk_zoom_x.toggled.connect(self.actualizar_ejes_raton)
        zoom_bar.addWidget(self.chk_zoom_x)

        self.chk_zoom_y = QtWidgets.QCheckBox("Eje Y (Magnitud)")
        self.chk_zoom_y.setChecked(True)
        self.chk_zoom_y.toggled.connect(self.actualizar_ejes_raton)
        zoom_bar.addWidget(self.chk_zoom_y)

        zoom_bar.addSpacing(15)

        btn_auto_xy = QtWidgets.QPushButton("Reencuadrar Todo (X e Y)")
        btn_auto_xy.clicked.connect(self.reencuadrar_todo)
        zoom_bar.addWidget(btn_auto_xy)

        zoom_bar.addStretch()
        layout.addLayout(zoom_bar)

        # --- BARRA DE INDICADORES NUMÉRICOS EN VIVO ---
        kpi_bar = QtWidgets.QHBoxLayout()
        self.lbl_rpm = self._crear_kpi("RPM: 0", "#4fc3f7")
        self.lbl_curr = self._crear_kpi("Corriente: 0.041 A", "#ffb74d")
        self.lbl_volt = self._crear_kpi("Voltaje: 12.00 V", "#81c784")
        self.lbl_pow = self._crear_kpi("Potencia: 0.50 W", "#e57373")
        self.lbl_rate = self._crear_kpi("Frecuencia: 0 Hz", "#b0bec5")

        for lbl in [self.lbl_rpm, self.lbl_curr, self.lbl_volt, self.lbl_pow, self.lbl_rate]:
            kpi_bar.addWidget(lbl)
        layout.addLayout(kpi_bar)

        # --- GRÁFICAS INTERACTIVAS ENLAZADAS ---
        pg.setConfigOptions(antialias=False)
        self.win_plots = pg.GraphicsLayoutWidget()
        layout.addWidget(self.win_plots)

        self.p_rpm = self.win_plots.addPlot(row=0, col=0, title="Velocidad (RPM)")
        self.p_rpm.setLabel('left', 'RPM')
        self.p_rpm.showGrid(x=True, y=True, alpha=0.3)
        self.curva_rpm = self.p_rpm.plot(pen=pg.mkPen('#4fc3f7', width=1.5))

        self.p_curr = self.win_plots.addPlot(row=1, col=0, title="Intensidad (A)")
        self.p_curr.setLabel('left', 'Amperios', units='A')
        self.p_curr.showGrid(x=True, y=True, alpha=0.3)
        self.curva_curr = self.p_curr.plot(pen=pg.mkPen('#ffb74d', width=1.5))

        self.p_volt = self.win_plots.addPlot(row=2, col=0, title="Tensión Batería (V)")
        self.p_volt.setLabel('left', 'Voltios', units='V')
        self.p_volt.showGrid(x=True, y=True, alpha=0.3)
        self.curva_volt = self.p_volt.plot(pen=pg.mkPen('#81c784', width=1.5))

        self.p_pow = self.win_plots.addPlot(row=3, col=0, title="Potencia Eléctrica (W)")
        self.p_pow.setLabel('left', 'Vatios', units='W')
        self.p_pow.setLabel('bottom', 'Tiempo', units='s')
        self.p_pow.showGrid(x=True, y=True, alpha=0.3)
        self.curva_pow = self.p_pow.plot(pen=pg.mkPen('#e57373', width=1.5))

        self.plots = [self.p_rpm, self.p_curr, self.p_volt, self.p_pow]

        # Enlazar el eje X de las 4 gráficas
        self.p_curr.setXLink(self.p_rpm)
        self.p_volt.setXLink(self.p_rpm)
        self.p_pow.setXLink(self.p_rpm)

        self.statusBar().showMessage(
            "Zoom independiente: Gira la rueda encima de los números del Eje Y o Eje X para ampliar SOLO ese eje. | "
            "ESPACIO: Parada de emergencia (Gas 0)"
        )

    def _crear_kpi(self, texto, color):
        lbl = QtWidgets.QLabel(texto)
        lbl.setAlignment(QtCore.Qt.AlignCenter)
        lbl.setStyleSheet(
            f"font-size: 16px; font-weight: bold; color: {color}; "
            "background-color: #1e1e1e; padding: 6px; border-radius: 4px;"
        )
        return lbl

    def tarar_corriente(self):
        if len(self.filtro_v_curr) > 0:
            v_medio = float(np.mean(self.filtro_v_curr))
            self.offset_curr_v = v_medio - (CORRIENTE_REPOSO_FUENTE / ESCALA_CORRIENTE)

    def cambiar_modo_raton(self):
        modo = pg.ViewBox.RectMode if self.radio_rect.isChecked() else pg.ViewBox.PanMode
        for p in self.plots:
            p.getViewBox().setMouseMode(modo)

    def actualizar_ejes_raton(self):
        zx = self.chk_zoom_x.isChecked()
        zy = self.chk_zoom_y.isChecked()
        for p in self.plots:
            p.setMouseEnabled(x=zx, y=zy)

    def reencuadrar_todo(self):
        for p in self.plots:
            p.enableAutoRange(axis='x', enable=True)
            p.enableAutoRange(axis='y', enable=True)

    def keyPressEvent(self, event):
        if event.key() == QtCore.Qt.Key_Space:
            self.enviar_gas(0)

    def refrescar_puertos(self):
        self.combo_puertos.clear()
        puertos = serial.tools.list_ports.comports()
        for p in puertos:
            self.combo_puertos.addItem(p.device)
        idx = self.combo_puertos.findText("/dev/ttyACM0")
        if idx >= 0:
            self.combo_puertos.setCurrentIndex(idx)

    def toggle_conexion(self):
        if self.ser and self.ser.is_open:
            self.enviar_gas(0)
            self.ser.close()
            self.ser = None
            self.btn_conectar.setText("Conectar")
            self.btn_conectar.setStyleSheet("background-color: #2e7d32; color: white; font-weight: bold;")
        else:
            puerto = self.combo_puertos.currentText()
            if not puerto:
                return
            try:
                self.ser = serial.Serial(puerto, 115200, timeout=0)
                self.ser.reset_input_buffer()
                self.t0_us = None
                self.filtro_v_curr.clear()
                self.filtro_volt.clear()
                self.buf_t.clear()
                self.buf_rpm.clear()
                self.buf_curr.clear()
                self.buf_volt.clear()
                self.buf_pow.clear()
                self.btn_conectar.setText("Desconectar")
                self.btn_conectar.setStyleSheet("background-color: #c62828; color: white; font-weight: bold;")
            except Exception as e:
                QtWidgets.QMessageBox.critical(self, "Error de conexión", str(e))

    def enviar_gas(self, valor):
        self.input_gas.setValue(valor)
        if self.ser and self.ser.is_open:
            self.ser.write(f"{valor}\n".encode('ascii'))

    def toggle_pausa(self, checked):
        self.pausado = checked
        if checked:
            self.btn_pausa.setText("▶ Reanudar Vista")
            self.btn_pausa.setStyleSheet("background-color: #f57c00; color: white; font-weight: bold;")
        else:
            self.btn_pausa.setText("⏸ Pausar Vista")
            self.btn_pausa.setStyleSheet("")
            self.reencuadrar_todo()

    def toggle_grabacion(self, checked):
        if checked:
            nombre = f"ensayo_motor_{time.strftime('%Y%m%d_%H%M%S')}.csv"
            self.csv_file = open(nombre, mode='w', newline='')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(["tiempo_s", "gas", "rpm", "corriente_A", "voltaje_V", "potencia_W", "raw_I", "raw_V"])
            self.grabando = True
            self.btn_grabar.setText(f"⏹ Grabando ({nombre})")
            self.btn_grabar.setStyleSheet("background-color: #c62828; color: white; font-weight: bold;")
        else:
            self.grabando = False
            if self.csv_file:
                self.csv_file.close()
                self.csv_file = None
            self.btn_grabar.setText("⏺ Grabar CSV")
            self.btn_grabar.setStyleSheet("")

    def actualizar_datos(self):
        if not self.ser or not self.ser.is_open:
            return

        bytes_disp = self.ser.in_waiting
        if bytes_disp == 0:
            return

        datos_crudos = self.ser.read(bytes_disp).decode('ascii', errors='ignore')
        lineas = datos_crudos.splitlines()

        # Descartar el primer bloque al conectar para evitar líneas cortadas a mitad
        if self.t0_us is None:
            for linea in lineas[1:-1]:
                partes = linea.split(',')
                if len(partes) == 5:
                    try:
                        self.t0_us = int(partes[0])
                        break
                    except ValueError:
                        continue
            return

        muestras_leidas = 0
        for linea in lineas:
            partes = linea.split(',')
            if len(partes) != 5:
                continue
            try:
                t_us = int(partes[0])
                gas = int(partes[1])
                rpm = int(partes[2])
                raw_i = int(partes[3])   # PC0 (ADC1_IN10) -> Corriente
                raw_v = int(partes[4])   # PC1 (ADC1_IN11) -> Voltaje
            except ValueError:
                continue

            dt_us = (t_us - self.t0_us) & 0xFFFFFFFF
            t_s = dt_us / 1_000_000.0

            # Filtrar líneas partidas con saltos de tiempo irreales (> 2 segundos)
            if self.buf_t and abs(t_s - self.buf_t[-1]) > 2.0:
                continue

            v_volt_inst = (raw_v * V_REF / ADC_MAX) * ESCALA_VOLTAJE
            v_curr_inst = (raw_i * V_REF / ADC_MAX)

            self.filtro_volt.append(v_volt_inst)
            self.filtro_v_curr.append(v_curr_inst)

            volt = float(np.mean(self.filtro_volt))
            v_curr_media = float(np.mean(self.filtro_v_curr))
            curr = max(0.0, (v_curr_media - self.offset_curr_v) * ESCALA_CORRIENTE)
            pot = volt * curr

            self.buf_t.append(t_s)
            self.buf_rpm.append(rpm)
            self.buf_curr.append(curr)
            self.buf_volt.append(volt)
            self.buf_pow.append(pot)
            muestras_leidas += 1

            if self.grabando and self.csv_writer:
                self.csv_writer.writerow([f"{t_s:.6f}", gas, rpm, f"{curr:.3f}", f"{volt:.3f}", f"{pot:.2f}", raw_i, raw_v])

        if muestras_leidas == 0:
            return

        self.lbl_rpm.setText(f"RPM: {self.buf_rpm[-1]}")
        self.lbl_curr.setText(f"Corriente: {self.buf_curr[-1]:.3f} A")
        self.lbl_volt.setText(f"Voltaje: {self.buf_volt[-1]:.2f} V")
        self.lbl_pow.setText(f"Potencia: {self.buf_pow[-1]:.2f} W")
        self.lbl_rate.setText(f"Frecuencia: ~{muestras_leidas * 30} Hz")

        if not self.pausado:
            t_arr = np.array(self.buf_t)
            self.curva_rpm.setData(t_arr, np.array(self.buf_rpm))
            self.curva_curr.setData(t_arr, np.array(self.buf_curr))
            self.curva_volt.setData(t_arr, np.array(self.buf_volt))
            self.curva_pow.setData(t_arr, np.array(self.buf_pow))

    def closeEvent(self, event):
        if self.ser and self.ser.is_open:
            self.enviar_gas(0)
            self.ser.close()
        if self.csv_file:
            self.csv_file.close()
        event.accept()


if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    ventana = BancoMotorApp()
    ventana.show()
    sys.exit(app.exec_())
import sys
import csv
import re
import time
from bisect import bisect_right
from collections import deque
from pathlib import Path
import serial
import serial.tools.list_ports
import numpy as np
import pyqtgraph as pg
from PyQt5 import QtWidgets, QtCore, QtGui
from archivos_ensayo import CARPETA_DATOS, rutas_ensayo, renombrar_ensayo

# ==============================================================================
# PARÁMETROS DE CALIBRACIÓN DEL HARDWARE (GEPRCF405 - PC1 Voltaje)
# ==============================================================================
V_REF = 3.3
ADC_MAX = 4095.0
ESCALA_VOLTAJE = 11.41          # Calibrado en PC1 (ADC1_IN11) -> ~12.00 V

VENTANA_FILTRO = 30             # Media móvil de 30 muestras (~30 ms) para eliminar rizado PWM
MAX_PUNTOS_MEMORIA = 60000      # Guarda los últimos 60 segundos a 1 kHz
FH20_INTERVALO_S = 0.1          # Consultar a 10 Hz, independientemente de la telemetría STM32
FH20_TIMEOUT_S = 0.3
FH20_VALIDEZ_S = 0.5
BARRIDO_TIMEOUT_S = 0.5
BARRIDO_VOLT_MIN = 8.0          # Configuración de ensayo para batería LiPo 3S
BARRIDO_VOLT_MAX = 13
# FH: siete caracteres sin terminador; 0 = compresión (-), 1 = tracción (+).
FH20_TRAMA = re.compile(rb'([01])([0-9]{3}\.[0-9]{2})')


class BancoMotorApp(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Banco de Caracterización de Motores - Telemetría 1 kHz")
        self.resize(1350, 880)

        self.ser = None
        self.ser_fh20 = None
        self.rx_fh20 = b""
        self.fh20_pendiente = False
        self.fh20_peticion_en = 0.0
        self.fh20_siguiente_en = 0.0
        self.fuerza_n = None
        self.fuerza_recibida_en = None
        self.t0_host = None
        self.ultimo_t_us = None
        self.motor_transcurrido_us = 0
        self.motor_offset_s = 0.0
        self.pausado = False
        self.grabando = False
        self.csv_file = None
        self.csv_writer = None
        self.csv_nombre = None
        self.ultima_telemetria_en = None
        self.ultimo_voltaje_sensor = None
        self.barrido_activo = False
        self.barrido_resumen_file = None
        self.barrido_resumen_writer = None
        self.barrido_resumen_nombre = None
        self.barrido_grabacion_propia = False
        self.barrido_tiempos = []
        self.barrido_eventos = []
        self.barrido_ultimo_estado = None
        self.tipo_ensayo_activo = None
        self.ensayo_eventos = []
        self.pasos_ensayo = []
        self.rx_buffer = b""
        self.descartar_primera_linea = True

        self.filtro_volt = deque(maxlen=VENTANA_FILTRO)

        self.buf_t = deque(maxlen=MAX_PUNTOS_MEMORIA)
        self.buf_gas = deque(maxlen=MAX_PUNTOS_MEMORIA)
        self.buf_rpm = deque(maxlen=MAX_PUNTOS_MEMORIA)
        self.buf_volt = deque(maxlen=MAX_PUNTOS_MEMORIA)
        self.buf_fuerza_host = deque(maxlen=MAX_PUNTOS_MEMORIA)
        self.buf_fuerza = deque(maxlen=MAX_PUNTOS_MEMORIA)

        self._init_ui()

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.actualizar)
        self.timer.start(33)

        self.timer_fh20 = QtCore.QTimer()
        self.timer_fh20.timeout.connect(self.actualizar_fh20)
        self.timer_fh20.start(10)

        self.timer_barrido = QtCore.QTimer()
        self.timer_barrido.setTimerType(QtCore.Qt.PreciseTimer)
        self.timer_barrido.timeout.connect(self.avanzar_barrido)
        self.timer_barrido.start(10)

    def _init_ui(self):
        self.setWindowTitle("Banco de motores")
        self.setMinimumSize(1050, 720)
        self.setStyleSheet("""
            QWidget { color: #233047; font-size: 13px; }
            QWidget#root { background: #f3f5f9; }
            QLabel#heading { font-size: 24px; font-weight: 700; }
            QLabel#muted { color: #758297; font-size: 12px; }
            QGroupBox { background: white; border: 1px solid #dfe5ee;
                        border-radius: 10px; margin-top: 8px; padding: 12px 10px 8px; }
            QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 5px;
                              font-weight: 600; }
            QFrame#metric { background: white; border: 1px solid #dfe5ee; border-radius: 10px; }
            QPushButton, QToolButton { background: #ffffff; border: 1px solid #d8e0ec;
                        border-radius: 6px; padding: 7px 10px; font-weight: 500; }
            QPushButton:hover, QToolButton:hover { background: #edf3fc; }
            QPushButton:disabled { color: #9aa6b8; background: #edf0f5; }
            QPushButton:checked { background: #e7efff; border-color: #9ab9f7; }
            QPushButton#primary { background: #2563eb; color: white; border: none; font-weight: 600; }
            QPushButton#primary:hover { background: #1d4ed8; }
            QPushButton#primary:disabled { background: #b7c8e8; color: #f5f8ff; }
            QSpinBox, QComboBox, QLineEdit { background: white; border: 1px solid #d8e0ec;
                                 border-radius: 5px; padding: 6px; min-height: 20px; }
            QSpinBox:disabled { color: #8d9aad; background: #f3f5f9; }
            QTabWidget::pane { border: 1px solid #dfe5ee; border-radius: 8px; background: white; }
            QTabBar::tab { background: transparent; padding: 10px 18px; color: #758297; }
            QTabBar::tab:selected { color: #2563eb; border-bottom: 2px solid #2563eb; }
            QProgressBar { background: #e8edf5; border: none; border-radius: 5px;
                           min-height: 20px; text-align: center; font-size: 11px; }
            QProgressBar::chunk { background: #9ec0fc; border-radius: 5px; }
            QScrollArea { border: none; background: transparent; }
            QScrollArea > QWidget > QWidget { background: #f3f5f9; }
            QStatusBar { background: #f3f5f9; color: #758297; font-size: 11px; }
        """)
        central = QtWidgets.QWidget()
        central.setObjectName("root")
        self.setCentralWidget(central)
        layout = QtWidgets.QVBoxLayout(central)
        layout.setContentsMargins(20, 16, 20, 8)
        layout.setSpacing(14)
        header = QtWidgets.QHBoxLayout()
        heading = QtWidgets.QLabel("Banco de motores")
        heading.setObjectName("heading")
        header.addWidget(heading)
        header.addStretch()
        self.lbl_estado = QtWidgets.QLabel("Sin conexión")
        header.addWidget(self.lbl_estado)
        layout.addLayout(header)
        body = QtWidgets.QHBoxLayout()
        body.setSpacing(18)
        layout.addLayout(body, 1)

        sidebar = QtWidgets.QWidget()
        sidebar.setMinimumWidth(300)
        sidebar.setMaximumWidth(320)
        side = QtWidgets.QVBoxLayout(sidebar)
        side.setContentsMargins(0, 0, 4, 0)
        side.setSpacing(12)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        scroll.setWidget(sidebar)
        scroll.setMinimumWidth(310)
        scroll.setMaximumWidth(335)
        body.addWidget(scroll)

        conexiones = QtWidgets.QGroupBox("Conexiones")
        box = QtWidgets.QVBoxLayout(conexiones)
        self.combo_puertos = QtWidgets.QComboBox()
        self.combo_fh20 = QtWidgets.QComboBox()
        self.btn_conectar = QtWidgets.QPushButton("Conectar")
        self.btn_conectar.clicked.connect(self.toggle_conexion)
        for name, combo in [("Motor · STM32", self.combo_puertos),
                            ("Empuje · FH20", self.combo_fh20)]:
            box.addWidget(QtWidgets.QLabel(name))
            combo.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
            combo.setMinimumContentsLength(12)
            combo.setPlaceholderText("Selecciona puerto")
            box.addWidget(combo)
        box.addWidget(self.btn_conectar)
        self.lbl_fh20_estado = QtWidgets.QLabel("Unidad del FH20: N")
        self.lbl_fh20_estado.setObjectName("muted")
        self.lbl_fh20_estado.setWordWrap(True)
        nota = QtWidgets.QHBoxLayout()
        nota.addWidget(self.lbl_fh20_estado, 1)
        self.btn_refrescar = QtWidgets.QPushButton("↻")
        self.btn_refrescar.setFixedWidth(32)
        self.btn_refrescar.setToolTip("Actualizar puertos")
        self.btn_refrescar.clicked.connect(self.refrescar_puertos)
        nota.addWidget(self.btn_refrescar)
        box.addLayout(nota)
        self.refrescar_puertos()
        side.addWidget(conexiones)

        barrido = QtWidgets.QGroupBox("Ensayo automático")
        box = QtWidgets.QVBoxLayout(barrido)
        self.tipo_ensayo = QtWidgets.QComboBox()
        self.tipo_ensayo.addItem("Escalones en equilibrio (780–1040)", "equilibrio")
        self.tipo_ensayo.addItem("Barrido estático", "barrido")
        box.addWidget(self.tipo_ensayo)
        self.param_barrido = QtWidgets.QWidget()
        grid = QtWidgets.QGridLayout(self.param_barrido)
        grid.setContentsMargins(0, 0, 0, 0)
        self.barrido_inicio = QtWidgets.QSpinBox()
        self.barrido_inicio.setRange(48, 2047)
        self.barrido_inicio.setValue(100)
        self.barrido_fin = QtWidgets.QSpinBox()
        self.barrido_fin.setRange(48, 2047)
        self.barrido_fin.setValue(500)
        self.barrido_paso = QtWidgets.QSpinBox()
        self.barrido_paso.setRange(1, 1999)
        self.barrido_paso.setValue(10)
        self.barrido_ms = QtWidgets.QSpinBox()
        self.barrido_ms.setRange(100, 30000)
        self.barrido_ms.setValue(500)
        self.barrido_ms.setSuffix(" ms")
        self.controles_barrido = [self.barrido_inicio, self.barrido_fin,
                                 self.barrido_paso, self.barrido_ms]
        for i, (name, control) in enumerate(zip(["Desde DShot", "Hasta DShot", "Incremento", "Tiempo por nivel"],
                                               self.controles_barrido)):
            row, col = (i // 2) * 2, i % 2
            grid.addWidget(QtWidgets.QLabel(name), row, col)
            grid.addWidget(control, row + 1, col)
            control.valueChanged.connect(self.actualizar_plan_barrido)
        box.addWidget(self.param_barrido)

        self.param_equilibrio = QtWidgets.QWidget()
        grid_eq = QtWidgets.QGridLayout(self.param_equilibrio)
        grid_eq.setContentsMargins(0, 0, 0, 0)
        self.equilibrio_min = QtWidgets.QSpinBox()
        self.equilibrio_min.setRange(48, 2047)
        self.equilibrio_min.setValue(780)
        self.equilibrio_max = QtWidgets.QSpinBox()
        self.equilibrio_max.setRange(48, 2047)
        self.equilibrio_max.setValue(1040)
        self.equilibrio_base = QtWidgets.QSpinBox()
        self.equilibrio_base.setRange(48, 2047)
        self.equilibrio_base.setValue(920)
        self.equilibrio_salto = QtWidgets.QSpinBox()
        self.equilibrio_salto.setRange(1, 500)
        self.equilibrio_salto.setValue(20)
        self.equilibrio_ms = QtWidgets.QSpinBox()
        self.equilibrio_ms.setRange(100, 30000)
        self.equilibrio_ms.setValue(1000)
        self.equilibrio_ms.setSuffix(" ms")
        self.equilibrio_repeticiones = QtWidgets.QSpinBox()
        self.equilibrio_repeticiones.setRange(1, 50)
        self.equilibrio_repeticiones.setValue(3)

        eq_controls = [self.equilibrio_min, self.equilibrio_max,
                       self.equilibrio_base, self.equilibrio_salto,
                       self.equilibrio_ms, self.equilibrio_repeticiones]
        for i, (name, control) in enumerate(zip(
                ["Desde DShot", "Hasta DShot", "Centro (u₀)", "Salto DShot", "Tiempo por escalón", "Ciclos ida/vuelta"],
                eq_controls)):
            row, col = (i // 2) * 2, i % 2
            grid_eq.addWidget(QtWidgets.QLabel(name), row, col)
            grid_eq.addWidget(control, row + 1, col)
            control.valueChanged.connect(self.actualizar_plan_barrido)
        self.controles_barrido.extend(eq_controls + [self.tipo_ensayo])
        box.addWidget(self.param_equilibrio)

        self.tipo_ensayo.currentIndexChanged.connect(self.actualizar_plan_barrido)
        self.lbl_plan = QtWidgets.QLabel()
        self.lbl_plan.setObjectName("muted")
        self.lbl_plan.setWordWrap(True)
        box.addWidget(self.lbl_plan)
        self.btn_barrido = QtWidgets.QPushButton("Iniciar ensayo y guardar")
        self.btn_barrido.setObjectName("primary")
        self.btn_barrido.setMinimumHeight(40)
        self.btn_barrido.clicked.connect(self.iniciar_barrido)
        box.addWidget(self.btn_barrido)
        self.progreso_barrido = QtWidgets.QProgressBar()
        self.progreso_barrido.setRange(0, 1000)
        self.progreso_barrido.setValue(0)
        self.progreso_barrido.setFormat("Sin iniciar")
        box.addWidget(self.progreso_barrido)
        self.lbl_barrido = QtWidgets.QLabel("Conecta ambos dispositivos para empezar.")
        self.lbl_barrido.setWordWrap(True)
        box.addWidget(self.lbl_barrido)
        side.addWidget(barrido)

        manual_toggle = QtWidgets.QToolButton()
        manual_toggle.setText("Control manual")
        manual_toggle.setToolButtonStyle(QtCore.Qt.ToolButtonTextBesideIcon)
        manual_toggle.setArrowType(QtCore.Qt.RightArrow)
        manual_toggle.setCheckable(True)
        side.addWidget(manual_toggle)
        manual = QtWidgets.QFrame()
        manual.setObjectName("metric")
        row = QtWidgets.QHBoxLayout(manual)
        self.input_gas = QtWidgets.QSpinBox()
        self.input_gas.setRange(0, 2047)
        self.input_gas.setSingleStep(10)
        self.input_gas.setSpecialValueText("Parado")
        self.input_gas.setToolTip("Mando DShot: 0 para parar, 48–2047 para girar.")
        row.addWidget(self.input_gas, 1)
        btn_enviar = QtWidgets.QPushButton("Aplicar")
        btn_enviar.clicked.connect(lambda: self.enviar_gas(self.input_gas.value()))
        row.addWidget(btn_enviar)
        self.controles_gas = [self.input_gas, btn_enviar]
        side.addWidget(manual)
        manual.setVisible(False)
        manual_toggle.toggled.connect(manual.setVisible)
        manual_toggle.toggled.connect(lambda abierto: manual_toggle.setArrowType(
            QtCore.Qt.DownArrow if abierto else QtCore.Qt.RightArrow))

        resultados = QtWidgets.QGroupBox("Resultados")
        box = QtWidgets.QVBoxLayout(resultados)
        self.lbl_archivo = QtWidgets.QLabel("Lecturas y resumen en CSV.")
        self.lbl_archivo.setWordWrap(True)
        self.lbl_archivo.setObjectName("muted")
        box.addWidget(self.lbl_archivo)
        self.btn_grabar = QtWidgets.QPushButton("Grabar CSV manual")
        self.btn_grabar.setCheckable(True)
        self.btn_grabar.clicked.connect(self.toggle_grabacion)
        box.addWidget(self.btn_grabar)
        self.btn_resultados = QtWidgets.QPushButton("Abrir carpeta de resultados")
        self.btn_resultados.clicked.connect(self.abrir_resultados)
        box.addWidget(self.btn_resultados)
        side.addWidget(resultados)
        side.addStretch()

        content = QtWidgets.QVBoxLayout()
        content.setSpacing(12)
        body.addLayout(content, 1)
        metrics = QtWidgets.QHBoxLayout()
        self.lbl_gas = self._crear_kpi("—", "#b38326")
        self.lbl_rpm = self._crear_kpi("—", "#2563eb")
        self.lbl_fuerza = self._crear_kpi("— N", "#d97706")
        self.lbl_volt = self._crear_kpi("— V", "#16836c")
        self.lbl_rate = QtWidgets.QLabel()
        for title, value in [("DSHOT", self.lbl_gas), ("RPM", self.lbl_rpm),
                             ("EMPUJE", self.lbl_fuerza), ("BATERÍA", self.lbl_volt)]:
            card = QtWidgets.QFrame()
            card.setObjectName("metric")
            card_layout = QtWidgets.QVBoxLayout(card)
            caption = QtWidgets.QLabel(title)
            caption.setObjectName("muted")
            card_layout.addWidget(caption)
            card_layout.addWidget(value)
            metrics.addWidget(card, 1)
        content.addLayout(metrics)
        self.tabs = QtWidgets.QTabWidget()
        content.addWidget(self.tabs, 1)
        live = QtWidgets.QWidget()
        live_layout = QtWidgets.QVBoxLayout(live)
        live_layout.setContentsMargins(10, 8, 10, 4)
        toolbar = QtWidgets.QHBoxLayout()
        self.btn_pausa = QtWidgets.QPushButton("Pausar vista")
        self.btn_pausa.setCheckable(True)
        self.btn_pausa.setToolTip("Pausa solo la imagen; el ensayo y el registro continúan.")
        self.btn_pausa.clicked.connect(self.toggle_pausa)
        toolbar.addWidget(self.btn_pausa)
        ajustar = QtWidgets.QPushButton("Ajustar vista")
        ajustar.clicked.connect(self.reencuadrar_todo)
        toolbar.addWidget(ajustar)
        toolbar.addStretch()
        self.chk_tension = QtWidgets.QCheckBox("Ver tensión")
        self.chk_tension.toggled.connect(self.mostrar_tension)
        toolbar.addWidget(self.chk_tension)
        opciones = QtWidgets.QToolButton()
        opciones.setText("Opciones")
        opciones.setPopupMode(QtWidgets.QToolButton.InstantPopup)
        menu = QtWidgets.QMenu(opciones)
        self.radio_pan = menu.addAction("Mover gráfica")
        self.radio_rect = menu.addAction("Seleccionar área")
        group = QtWidgets.QActionGroup(self)
        for action in (self.radio_pan, self.radio_rect):
            action.setCheckable(True)
            group.addAction(action)
        self.radio_pan.setChecked(True)
        self.radio_pan.toggled.connect(self.cambiar_modo_raton)
        self.radio_rect.toggled.connect(self.cambiar_modo_raton)
        menu.addSeparator()
        self.chk_zoom_x = menu.addAction("Zoom en tiempo")
        self.chk_zoom_y = menu.addAction("Zoom en magnitud")
        for action in (self.chk_zoom_x, self.chk_zoom_y):
            action.setCheckable(True)
        self.chk_zoom_x.setChecked(True)
        for action in (self.chk_zoom_x, self.chk_zoom_y):
            action.toggled.connect(self.actualizar_ejes_raton)
        opciones.setMenu(menu)
        toolbar.addWidget(opciones)
        live_layout.addLayout(toolbar)

        pg.setConfigOptions(antialias=False, foreground='#64748b')
        self.win_plots = pg.GraphicsLayoutWidget()
        self.win_plots.setBackground('white')
        live_layout.addWidget(self.win_plots, 1)
        self.p_dshot = self.win_plots.addPlot(row=0, col=0, title="Consigna DShot")
        self.p_dshot.setLabel('left', 'DShot')
        self.curva_dshot = self.p_dshot.plot(pen=pg.mkPen('#b38326', width=1.5),
                                            stepMode='right', connect='finite')
        self.rango_tiempo = self.p_dshot.plot(pen=pg.mkPen((0, 0, 0, 0)))
        self.p_rpm = self.win_plots.addPlot(row=1, col=0, title="Velocidad")
        self.p_rpm.setLabel('left', 'RPM')
        self.curva_rpm = self.p_rpm.plot(pen=pg.mkPen('#2563eb', width=1.5), connect='finite')
        self.p_fuerza = self.win_plots.addPlot(row=2, col=0, title="Empuje")
        self.p_fuerza.setLabel('left', 'Empuje', units='N')
        self.curva_fuerza = self.p_fuerza.plot(pen=pg.mkPen('#d97706', width=1.5), connect='finite')
        self.p_volt = self.win_plots.addPlot(row=3, col=0, title="Tensión")
        self.p_volt.setLabel('left', 'Tensión', units='V')
        self.curva_volt = self.p_volt.plot(pen=pg.mkPen('#16836c', width=1.5), connect='finite')
        self.plots = [self.p_dshot, self.p_rpm, self.p_fuerza, self.p_volt]
        for plot in self.plots:
            plot.showGrid(x=True, y=True, alpha=.12)
            plot.getAxis('left').setWidth(90)
            if plot is not self.p_dshot:
                plot.setXLink(self.p_dshot)
        self.mostrar_tension(False)
        self.tabs.addTab(live, "En tiempo real")

        static = QtWidgets.QWidget()
        static_layout = QtWidgets.QVBoxLayout(static)
        note = QtWidgets.QLabel("Cada punto resume la segunda mitad de un escalón del barrido.")
        note.setObjectName("muted")
        static_layout.addWidget(note)
        self.plot_estatica = pg.PlotWidget(background='white')
        self.plot_estatica.setLabel('bottom', 'DShot')
        self.plot_estatica.setLabel('left', 'Empuje', units='N')
        self.plot_estatica.showGrid(x=True, y=True, alpha=.12)
        self.plot_estatica.addLegend()
        self.curva_subida = self.plot_estatica.plot(name='Subida', pen=pg.mkPen('#2563eb', width=2),
                                                   symbol='o', symbolBrush='#2563eb', symbolPen=None)
        self.curva_bajada = self.plot_estatica.plot(name='Bajada', pen=pg.mkPen('#d97706', width=2),
                                                   symbol='s', symbolBrush='#d97706', symbolPen=None)
        static_layout.addWidget(self.plot_estatica, 1)
        self.tabs.addTab(static, "Curva de empuje")
        self.puntos_barrido = {'subida': [], 'bajada': []}
        self.statusBar().showMessage("Rueda: zoom · Arrastrar: mover · Espacio: parar el motor")
        QtWidgets.QApplication.instance().installEventFilter(self)
        self.actualizar_ejes_raton()
        self.actualizar_plan_barrido()
        self.actualizar_estado_ui()

    def mostrar_tension(self, visible):
        self.p_volt.setVisible(visible)
        for plot in self.plots:
            axis = plot.getAxis('bottom')
            ultimo = plot is (self.p_volt if visible else self.p_fuerza)
            axis.setStyle(showValues=ultimo)
            axis.setHeight(35 if ultimo else 0)
            plot.setLabel('bottom', 'Tiempo', units='s') if ultimo else axis.setLabel('')

    def plan_barrido(self):
        inicio, fin, paso = self.barrido_inicio.value(), self.barrido_fin.value(), self.barrido_paso.value()
        if fin < inicio:
            return [], []
        subida = list(range(inicio, fin + 1, paso))
        if subida[-1] != fin:
            subida.append(fin)
        bajada = list(reversed(subida[:-1])) + list(range(inicio - paso, 47, -paso)) + [0]
        return subida + bajada, ['subida'] * len(subida) + ['bajada'] * len(bajada)

    def actualizar_plan_barrido(self):
        if not hasattr(self, 'lbl_plan'):
            return
        equilibrio = self.tipo_ensayo.currentData() == 'equilibrio'
        self.param_equilibrio.setVisible(equilibrio)
        self.param_barrido.setVisible(not equilibrio)
        pasos = self.plan_ensayo()
        if not pasos:
            self.lbl_plan.setText("Verifica que 48 ≤ Desde ≤ Centro ≤ Hasta ≤ 2047 y Salto > 0."
                                  if equilibrio else "El máximo debe ser mayor o igual al inicio.")
            return
        duracion = sum(p['duracion_s'] for p in pasos)
        if equilibrio:
            minimo = self.equilibrio_min.value()
            maximo = self.equilibrio_max.value()
            salto = self.equilibrio_salto.value()
            base = self.equilibrio_base.value()
            n_esc = len(pasos) - 1
            self.lbl_plan.setText(
                f"Escalones {minimo} ↔ {maximo} (salto {salto}, centro {base})\n"
                f"{n_esc} escalones · Prep. {pasos[0]['duracion_s']:g} s · Total ~{duracion:g} s"
            )
        else:
            self.lbl_plan.setText(f"Subida y bajada hasta 0 · ~{duracion:.1f} s")

    def plan_ensayo(self):
        if self.tipo_ensayo.currentData() == 'barrido':
            valores, sentidos = self.plan_barrido()
            return [dict(dshot=v, sentido=s, fase=s, repeticion=0,
                         duracion_s=self.barrido_ms.value() / 1000.0)
                    for v, s in zip(valores, sentidos)]

        minimo = self.equilibrio_min.value()
        maximo = self.equilibrio_max.value()
        base = self.equilibrio_base.value()
        salto = self.equilibrio_salto.value()
        if not (48 <= minimo <= base <= maximo <= 2047) or minimo == maximo:
            return []

        duracion = self.equilibrio_ms.value() / 1000.0
        subida = list(range(minimo, maximo + 1, salto))
        if subida[-1] != maximo:
            subida.append(maximo)
        bajada = list(reversed(subida[:-1]))

        pasos = [dict(dshot=minimo, base=base, sentido='preparacion', fase='preparacion',
                      repeticion=0, duracion_s=max(3.0, duracion))]

        for repeticion in range(1, self.equilibrio_repeticiones.value() + 1):
            for v in subida[1:]:
                pasos.append(dict(dshot=v, base=base, sentido='subida', fase='escalon_subida',
                                  repeticion=repeticion, duracion_s=duracion))
            for v in bajada:
                pasos.append(dict(dshot=v, base=base, sentido='bajada', fase='escalon_bajada',
                                  repeticion=repeticion, duracion_s=duracion))
        return pasos

    def actualizar_estado_ui(self):
        ahora = time.monotonic()
        motor = bool(self.ser and self.ser.is_open)
        fuerza = bool(self.ser_fh20 and self.ser_fh20.is_open)
        error = self.error_barrido(ahora)
        self.btn_barrido.setEnabled(not self.barrido_activo and not error and bool(self.plan_ensayo()))
        for control in self.controles_gas:
            control.setEnabled(motor and not self.barrido_activo)
        self.btn_grabar.setEnabled(not self.barrido_activo and (motor or self.grabando))
        conectado = motor or fuerza
        self.combo_puertos.setEnabled(not conectado)
        self.combo_fh20.setEnabled(not conectado)
        self.btn_refrescar.setEnabled(not conectado)
        self.btn_conectar.setText("Desconectar" if conectado else "Conectar")
        self.btn_conectar.setEnabled(conectado or bool(self.combo_puertos.currentText()
                                                     and self.combo_fh20.currentText()))
        estado = 'Ensayo en curso' if self.barrido_activo else ('Grabando' if self.grabando else
                 ('Listo' if not error else ('Conexión parcial' if motor or fuerza else 'Sin conexión')))
        self.lbl_estado.setText(estado)
        self.lbl_estado.setStyleSheet('background: #e6f4ee; color: #187652; padding: 7px 14px; border-radius: 14px;'
                                     if not error else 'background: #e6ebf2; color: #69778c; padding: 7px 14px; border-radius: 14px;')
        if self.barrido_activo:
            fraccion = min(1.0, max(0.0, (ahora - self.barrido_inicio_paso_host) / self.barrido_intervalo_s))
            anteriores = sum(p['duracion_s'] for p in self.pasos_ensayo[:self.barrido_indice])
            total = sum(p['duracion_s'] for p in self.pasos_ensayo)
            avance = (anteriores + fraccion * self.barrido_intervalo_s) / total
            self.progreso_barrido.setValue(round(avance * 1000))
            self.progreso_barrido.setFormat(f"{avance * 100:.0f} %")
        elif not getattr(self, 'barrido_ultimo_estado', None):
            self.lbl_barrido.setText(error or "Listo. El CSV se guardará automáticamente.")
        if self.csv_nombre:
            self.lbl_archivo.setText('Guardando lecturas…' if self.grabando else f'Guardado: {Path(self.csv_nombre).name}')
            self.lbl_archivo.setToolTip(self.csv_nombre)
        self.btn_conectar.setToolTip(self.lbl_rate.text())

    def abrir_resultados(self):
        carpeta = Path(self.csv_nombre).resolve().parent if self.csv_nombre else CARPETA_DATOS
        carpeta.mkdir(parents=True, exist_ok=True)
        QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(str(carpeta)))

    def pedir_nombre_csv(self, ruta_datos, ruta_resumen=None):
        if not ruta_datos or not Path(ruta_datos).exists():
            return
        sugerencia = str(Path(ruta_datos).resolve())
        destino, _ = QtWidgets.QFileDialog.getSaveFileName(
            self,
            "Guardar CSV de lecturas del ensayo",
            sugerencia,
            "Archivos CSV (*.csv);;Todos los archivos (*)",
        )
        if not destino:
            return
        destino_path = Path(destino)
        if destino_path.suffix.lower() != ".csv":
            destino_path = destino_path.with_suffix(".csv")
        try:
            datos, resumen = renombrar_ensayo(ruta_datos, destino_path, ruta_resumen)
            self.csv_nombre = str(datos)
            if resumen:
                self.barrido_resumen_nombre = str(resumen)
        except (OSError, ValueError) as exc:
            QtWidgets.QMessageBox.warning(
                self,
                "No se pudo renombrar el CSV",
                f"Los datos se conservan en {ruta_datos}.\nDetalle: {exc}",
            )

    def _crear_kpi(self, texto, color):
        lbl = QtWidgets.QLabel(texto)
        lbl.setAlignment(QtCore.Qt.AlignCenter)
        lbl.setStyleSheet(
            f"font-size: 25px; font-weight: 600; color: {color}; padding: 2px 0;"
        )
        return lbl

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
        self.refrescar_graficas()
        self.p_dshot.enableAutoRange(axis='x', enable=True)
        for p in self.plots:
            p.enableAutoRange(axis='y', enable=True)

    def iniciar_sesion(self):
        self.t0_host = time.monotonic()
        self.ultimo_t_us = None
        self.ultima_telemetria_en = None
        self.ultimo_voltaje_sensor = None
        self.motor_transcurrido_us = 0
        self.motor_offset_s = 0.0
        self.fuerza_n = None
        self.fuerza_recibida_en = None
        self.barrido_tiempos.clear()
        self.barrido_eventos.clear()
        self.ensayo_eventos.clear()
        self.filtro_volt.clear()
        for buffer in (self.buf_t, self.buf_gas, self.buf_rpm, self.buf_volt,
                       self.buf_fuerza_host, self.buf_fuerza):
            buffer.clear()
        self.curva_dshot.setData([], [])
        self.curva_rpm.setData([], [])
        self.curva_volt.setData([], [])
        self.curva_fuerza.setData([], [])
        self.rango_tiempo.setData([], [])
        self.p_dshot.enableAutoRange(axis='x', enable=True)

    def actualizar(self):
        self.actualizar_datos()
        self.refrescar_graficas()
        self.actualizar_estado_ui()

    def refrescar_graficas(self):
        if self.pausado or self.t0_host is None:
            return
        extremos = []
        if self.buf_t:
            t = np.array(self.buf_t)
            gas = np.array(self.buf_gas)
            cambios = np.r_[True, gas[1:] != gas[:-1]]
            cambios[-1] = True
            self.curva_dshot.setData(t[cambios], gas[cambios])
            self.curva_rpm.setData(t, np.array(self.buf_rpm))
            self.curva_volt.setData(t, np.array(self.buf_volt))
            extremos.extend((self.buf_t[0], self.buf_t[-1]))
        if self.buf_fuerza_host:
            t_fuerza = np.array(self.buf_fuerza_host) - self.t0_host
            self.curva_fuerza.setData(t_fuerza, np.array(self.buf_fuerza), connect='finite')
            extremos.extend((t_fuerza[0], t_fuerza[-1]))
        if extremos:
            self.rango_tiempo.setData([min(extremos), max(extremos)], [0, 0])

    def eventFilter(self, objeto, evento):
        if (evento.type() in (QtCore.QEvent.ShortcutOverride, QtCore.QEvent.KeyPress, QtCore.QEvent.KeyRelease)
                and evento.key() == QtCore.Qt.Key_Space
                and isinstance(objeto, QtWidgets.QWidget)
                and (objeto is self or self.isAncestorOf(objeto))):
            evento.accept()
            if evento.type() == QtCore.QEvent.KeyPress and not evento.isAutoRepeat():
                self.enviar_gas(0)
            return True
        return super().eventFilter(objeto, evento)

    def refrescar_puertos(self):
        puertos = [p.device for p in serial.tools.list_ports.comports()]
        for combo, preferido in [(self.combo_puertos, "/dev/ttyACM0"),
                                 (self.combo_fh20, "/dev/ttyUSB0")]:
            seleccionado = combo.currentText() or preferido
            combo.clear()
            combo.addItems(puertos)
            idx = combo.findText(seleccionado)
            combo.setCurrentIndex(idx)

    def desconectar_dispositivos(self, motivo="Desconectado"):
        if self.barrido_activo:
            self.detener_barrido(f"Interrumpido: {motivo}")
        if self.ser and self.ser.is_open:
            self.enviar_gas(0)
        errores = []
        for puerto in (self.ser, self.ser_fh20):
            if puerto:
                try:
                    puerto.close()
                except (serial.SerialException, OSError) as exc:
                    errores.append(str(exc))
        self.ser = self.ser_fh20 = None
        self.rx_buffer = self.rx_fh20 = b""
        self.fh20_pendiente = False
        self.fh20_siguiente_en = 0.0
        self.fuerza_n = self.fuerza_recibida_en = None
        self.ultima_telemetria_en = self.ultimo_voltaje_sensor = None
        if self.grabando:
            self.toggle_grabacion(False)
        self.input_gas.setValue(0)
        self.lbl_gas.setText("—")
        self.lbl_rpm.setText("—")
        self.lbl_fuerza.setText("— N")
        self.lbl_volt.setText("— V")
        self.lbl_fh20_estado.setText(motivo)
        if errores:
            self.statusBar().showMessage("Error al cerrar puertos: " + "; ".join(errores))
        self.actualizar_estado_ui()

    def lectura_fuerza(self, ahora):
        if self.fuerza_n is None or self.fuerza_recibida_en is None:
            return None, None
        fuerza = self.fuerza_n
        recibida_en = self.fuerza_recibida_en
        if ahora < recibida_en:
            indice = bisect_right(self.buf_fuerza_host, ahora) - 1
            if indice < 0:
                return None, None
            fuerza = self.buf_fuerza[indice]
            recibida_en = self.buf_fuerza_host[indice]
        edad_s = ahora - recibida_en
        if edad_s > FH20_VALIDEZ_S or not np.isfinite(fuerza):
            return None, None
        return fuerza, edad_s * 1000.0

    def actualizar_fh20(self):
        if not self.ser_fh20 or not self.ser_fh20.is_open:
            return
        ahora = time.monotonic()
        try:
            recibidos = self.ser_fh20.in_waiting
            if recibidos:
                self.rx_fh20 += self.ser_fh20.read(recibidos)
                fin = 0
                for trama in FH20_TRAMA.finditer(self.rx_fh20):
                    valor = float(trama[2])
                    if trama[1] == b'0':
                        valor = -valor
                    if (self.fuerza_recibida_en is not None
                            and ahora - self.fuerza_recibida_en > FH20_VALIDEZ_S):
                        self.buf_fuerza_host.append(ahora)
                        self.buf_fuerza.append(np.nan)
                    self.fuerza_n = valor
                    self.fuerza_recibida_en = ahora
                    self.buf_fuerza_host.append(ahora)
                    self.buf_fuerza.append(valor)
                    self.fh20_pendiente = False
                    fin = trama.end()
                self.rx_fh20 = self.rx_fh20[fin:][-6:]
                if fin:
                    self.lbl_fh20_estado.setText("Recibiendo")

            if self.fh20_pendiente and ahora - self.fh20_peticion_en >= FH20_TIMEOUT_S:
                self.fh20_pendiente = False
                self.rx_fh20 = b""
                self.lbl_fh20_estado.setText("Sin respuesta")

            if not self.fh20_pendiente and ahora >= self.fh20_siguiente_en:
                if self.ser_fh20.write(b'9') != 1:
                    raise serial.SerialException("No se pudo enviar la consulta al FH20")
                self.fh20_peticion_en = ahora
                self.fh20_siguiente_en = ahora + FH20_INTERVALO_S
                self.fh20_pendiente = True

            fuerza, _ = self.lectura_fuerza(ahora)
            self.lbl_fuerza.setText(f"{fuerza:+.2f} N" if fuerza is not None else "— N")
        except (serial.SerialException, OSError) as exc:
            self.desconectar_dispositivos(f"Error FH20: {exc}")

    def toggle_conexion(self):
        if (self.ser and self.ser.is_open) or (self.ser_fh20 and self.ser_fh20.is_open):
            self.desconectar_dispositivos()
            return
        motor = self.combo_puertos.currentText()
        fuerza = self.combo_fh20.currentText()
        if not motor or not fuerza:
            QtWidgets.QMessageBox.warning(self, "Selecciona los puertos", "Selecciona el puerto del motor y el del FH20.")
            return
        if Path(motor).resolve() == Path(fuerza).resolve():
            QtWidgets.QMessageBox.warning(self, "Puertos distintos", "El motor y el FH20 necesitan puertos diferentes.")
            return
        abiertos = []
        try:
            fh20 = serial.Serial(fuerza, 9600, timeout=0, write_timeout=0.1, exclusive=True)
            abiertos.append(fh20)
            stm32 = serial.Serial(motor, 115200, timeout=0, write_timeout=0.1, exclusive=True)
            abiertos.append(stm32)
            self.ser, self.ser_fh20 = stm32, fh20
            self.escribir_gas(0)
            stm32.reset_input_buffer()
            fh20.reset_input_buffer()
            self.rx_buffer = self.rx_fh20 = b""
            self.descartar_primera_linea = True
            self.fh20_pendiente = False
            self.fh20_peticion_en = self.fh20_siguiente_en = 0.0
            self.iniciar_sesion()
            self.barrido_ultimo_estado = None
            self.progreso_barrido.setValue(0)
            self.progreso_barrido.setFormat("Sin iniciar")
            self.lbl_gas.setText("—")
            self.lbl_rpm.setText("—")
            self.lbl_fuerza.setText("— N")
            self.lbl_volt.setText("— V")
            self.lbl_rate.setText("")
            self.tabs.setCurrentIndex(0)
            self.lbl_fh20_estado.setText("Esperando lecturas")
            self.actualizar_fh20()
            self.actualizar_estado_ui()
        except (serial.SerialException, OSError) as exc:
            if self.ser is not None or self.ser_fh20 is not None:
                self.desconectar_dispositivos("Error de conexión")
            for puerto in abiertos:
                try:
                    puerto.close()
                except (serial.SerialException, OSError):
                    pass
            QtWidgets.QMessageBox.critical(self, "No se pudieron conectar ambos", str(exc))

    def enviar_gas(self, valor):
        if self.barrido_activo:
            self.detener_barrido("Interrumpido por mando manual")
            return
        if valor != 0 and not 48 <= valor <= 2047:
            self.statusBar().showMessage("Usa 0 para parar o un DShot entre 48 y 2047.", 6000)
            return
        try:
            self.escribir_gas(valor)
        except (serial.SerialException, OSError) as exc:
            self.statusBar().showMessage(f"Error al enviar gas: {exc}")

    def escribir_gas(self, valor):
        self.input_gas.setValue(valor)
        if not self.ser or not self.ser.is_open:
            raise serial.SerialException("STM32 desconectado")
        mensaje = f"{valor}\n".encode('ascii')
        if self.ser.write(mensaje) != len(mensaje):
            raise serial.SerialException("Envío incompleto al STM32")

    def error_barrido(self, ahora):
        if not self.ser or not self.ser.is_open:
            return "STM32 desconectado"
        if (self.ultima_telemetria_en is None
                or ahora - self.ultima_telemetria_en > BARRIDO_TIMEOUT_S):
            return "Sin telemetría reciente del STM32"
        fuerza, _ = self.lectura_fuerza(ahora)
        if not self.ser_fh20 or not self.ser_fh20.is_open or fuerza is None:
            return "Sin lectura reciente del FH20"
        if (self.ultimo_voltaje_sensor is None
                or not BARRIDO_VOLT_MIN <= self.ultimo_voltaje_sensor <= BARRIDO_VOLT_MAX):
            return f"Tensión fuera del rango de ensayo 3S ({BARRIDO_VOLT_MIN:g}–{BARRIDO_VOLT_MAX:g} V)"
        return None

    def iniciar_barrido(self):
        if self.barrido_activo:
            return
        error = self.error_barrido(time.monotonic())
        pasos = self.plan_ensayo()
        if error or not pasos:
            QtWidgets.QMessageBox.warning(self, "No se puede iniciar", error or self.lbl_plan.text())
            return
        self.pasos_ensayo = pasos
        self.tipo_ensayo_activo = self.tipo_ensayo.currentData()
        self.barrido_valores = [p['dshot'] for p in pasos]
        self.barrido_sentidos = [p['sentido'] for p in pasos]
        if self.tipo_ensayo_activo == 'equilibrio':
            descripcion = (f"escalones_dshot{self.equilibrio_min.value()}-{self.equilibrio_max.value()}"
                           f"_centro{self.equilibrio_base.value()}_paso{self.equilibrio_salto.value()}"
                           f"_{self.equilibrio_ms.value()}ms_{self.equilibrio_repeticiones.value()}ciclos")
        else:
            descripcion = (f"barrido_dshot{self.barrido_inicio.value()}-{self.barrido_fin.value()}"
                           f"_paso{self.barrido_paso.value()}_{self.barrido_ms.value()}ms")
        try:
            archivos = rutas_ensayo(descripcion)
        except OSError as exc:
            QtWidgets.QMessageBox.critical(self, "Error de CSV", str(exc))
            return
        self.barrido_grabacion_propia = not self.grabando
        if self.barrido_grabacion_propia:
            self.toggle_grabacion(True, archivos=archivos)
            if not self.grabando:
                return
        try:
            self.barrido_resumen_nombre = str(archivos[1])
            self.barrido_resumen_file = open(self.barrido_resumen_nombre, 'x', newline='')
            self.barrido_resumen_writer = csv.writer(self.barrido_resumen_file)
            self.barrido_resumen_writer.writerow([
                "dshot", "sentido", "t_inicio_s", "t_fin_s", "duracion_ms", "ventana_media_ms",
                "muestras_rpm", "muestras_empuje", "rpm_media", "rpm_std",
                "empuje_medio_N", "empuje_std_N", "voltaje_medio_V", "estado",
                "ensayo_tipo", "ensayo_paso", "ensayo_fase", "ensayo_repeticion",
                "delta_dshot", "ensayo_t_orden_s",
                "equilibrio_dshot",
            ])
            self.barrido_resumen_file.flush()
            self.barrido_activo = True
            self.barrido_ultimo_estado = None
            self.barrido_indice = 0
            self.barrido_tiempos.clear()
            self.barrido_eventos.clear()
            self.ensayo_eventos.clear()
            if self.tipo_ensayo_activo == 'barrido':
                self.puntos_barrido = {'subida': [], 'bajada': []}
                self.curva_subida.setData([], [])
                self.curva_bajada.setData([], [])
            self.tabs.setCurrentIndex(0)
            self.progreso_barrido.setValue(0)
            self.barrido_inicio_paso_host = None
            self.barrido_confirmado = False
            self.controles_barrido_activos(False)
            self.enviar_paso_barrido()
        except (OSError, serial.SerialException) as exc:
            if self.barrido_activo:
                self.detener_barrido(f"Error: {exc}")
            else:
                if self.barrido_resumen_file:
                    try:
                        self.barrido_resumen_file.close()
                    except OSError:
                        pass
                    self.barrido_resumen_file = None
                self.barrido_resumen_writer = None
                if self.barrido_grabacion_propia:
                    self.toggle_grabacion(False, pedir_nombre=False)
                QtWidgets.QMessageBox.critical(self, "Error de CSV", str(exc))

    def controles_barrido_activos(self, habilitados):
        for control in self.controles_barrido + self.controles_gas:
            control.setEnabled(habilitados)
        self.btn_barrido.setEnabled(habilitados)
        self.btn_grabar.setEnabled(habilitados)

    def enviar_paso_barrido(self):
        paso = self.pasos_ensayo[self.barrido_indice]
        valor = paso['dshot']
        self.escribir_gas(valor)
        self.barrido_inicio_paso_host = time.monotonic()
        self.barrido_intervalo_s = paso['duracion_s']
        sentido = paso['sentido']
        self.barrido_tiempos.append(self.barrido_inicio_paso_host)
        self.barrido_eventos.append((sentido, valor))
        self.ensayo_eventos.append((
            self.tipo_ensayo_activo, self.barrido_indice + 1, paso['fase'], paso['repeticion'],
            valor - paso['base'] if self.tipo_ensayo_activo == 'equilibrio' else '',
            f"{self.barrido_inicio_paso_host - self.t0_host:.6f}",
            paso.get('base', ''),
        ))
        self.barrido_confirmado = False
        if self.tipo_ensayo_activo == 'equilibrio':
            if paso['fase'] == 'preparacion':
                fase = f"Preparando inicio ({valor})"
            else:
                dir_txt = "Subiendo" if sentido == "subida" else "Bajando"
                fase = f"{dir_txt} · ciclo {paso['repeticion']}/{self.equilibrio_repeticiones.value()}"
        else:
            fase = "Subiendo" if sentido == "subida" else "Bajando"
        self.lbl_barrido.setText(f"{fase} · DShot {valor}")

    def metadatos_barrido(self, instante):
        indice = bisect_right(self.barrido_tiempos, instante) - 1
        return self.barrido_eventos[indice] if indice >= 0 else ("", "")

    def metadatos_ensayo(self, instante):
        indice = bisect_right(self.barrido_tiempos, instante) - 1
        return self.ensayo_eventos[indice] if indice >= 0 else ("",) * 7

    def resumir_paso_barrido(self, fin_host, estado):
        inicio = self.barrido_inicio_paso_host
        if inicio is None:
            return
        objetivo = self.barrido_valores[self.barrido_indice]
        sentido = self.barrido_sentidos[self.barrido_indice]
        desde = (inicio + fin_host) / 2.0
        rpm, volt = [], []
        for t, gas, r, v in zip(self.buf_t, self.buf_gas, self.buf_rpm, self.buf_volt):
            if desde <= self.t0_host + t < fin_host and gas == objetivo and np.isfinite(r):
                rpm.append(r)
                volt.append(v)
        empuje = [f for t, f in zip(self.buf_fuerza_host, self.buf_fuerza)
                  if desde <= t < fin_host and np.isfinite(f)]
        def media(valores):
            return f"{np.mean(valores):.6f}" if valores else ""
        def desviacion(valores):
            return f"{np.std(valores):.6f}" if valores else ""
        self.barrido_resumen_writer.writerow([
            objetivo, sentido, f"{inicio - self.t0_host:.6f}", f"{fin_host - self.t0_host:.6f}",
            f"{(fin_host - inicio) * 1000:.1f}", f"{(fin_host - desde) * 1000:.1f}",
            len(rpm), len(empuje), media(rpm), desviacion(rpm),
            media(empuje), desviacion(empuje), media(volt), estado,
            *self.ensayo_eventos[self.barrido_indice],
        ])
        self.barrido_resumen_file.flush()
        if self.csv_file:
            self.csv_file.flush()
        if estado == "completo" and empuje and self.tipo_ensayo_activo == 'barrido':
            self.puntos_barrido[sentido].append((objetivo, float(np.mean(empuje))))
            puntos = np.array(self.puntos_barrido[sentido])
            curva = self.curva_subida if sentido == 'subida' else self.curva_bajada
            curva.setData(puntos[:, 0], puntos[:, 1])
        self.barrido_inicio_paso_host = None

    def avanzar_barrido(self):
        if not self.barrido_activo:
            return
        ahora = time.monotonic()
        error = self.error_barrido(ahora)
        if error:
            self.detener_barrido(f"Interrumpido: {error}")
            return
        if ahora - self.barrido_inicio_paso_host < self.barrido_intervalo_s:
            return
        if not self.barrido_confirmado:
            self.detener_barrido("Interrumpido: DShot sin confirmar")
            return
        try:
            if self.barrido_indice + 1 == len(self.barrido_valores):
                self.detener_barrido("Completado")
            else:
                self.resumir_paso_barrido(ahora, "completo")
                self.barrido_indice += 1
                self.enviar_paso_barrido()
        except (OSError, serial.SerialException) as exc:
            self.detener_barrido(f"Error: {exc}")

    def detener_barrido(self, motivo="Interrumpido"):
        if not self.barrido_activo:
            return
        ahora = time.monotonic()
        self.barrido_activo = False
        self.barrido_tiempos.append(ahora)
        self.barrido_eventos.append(("", ""))
        self.ensayo_eventos.append(("",) * 7)
        try:
            self.escribir_gas(0)
        except (serial.SerialException, OSError) as exc:
            motivo += f" · no se pudo enviar cero: {exc}"
        try:
            self.resumir_paso_barrido(ahora, "completo" if motivo == "Completado" else "interrumpido")
        except OSError as exc:
            motivo += f" · error CSV: {exc}"
        finally:
            if self.barrido_resumen_file:
                try:
                    self.barrido_resumen_file.close()
                except OSError as exc:
                    motivo += f" · error al cerrar resumen: {exc}"
                self.barrido_resumen_file = None
            self.barrido_resumen_writer = None
            if self.barrido_grabacion_propia:
                self.toggle_grabacion(False, pedir_nombre=False)
            self.controles_barrido_activos(True)
            self.lbl_barrido.setText(motivo)
            self.barrido_ultimo_estado = motivo
            self.progreso_barrido.setFormat("Completado" if motivo == "Completado" else "Interrumpido")
            if motivo == "Completado":
                self.progreso_barrido.setValue(1000)
                self.tabs.setCurrentIndex(1 if self.tipo_ensayo_activo == 'barrido' else 0)
            if not motivo.startswith("Interrumpido: Ventana cerrada"):
                self.pedir_nombre_csv(self.csv_nombre, self.barrido_resumen_nombre)
            self.lbl_barrido.setToolTip(f"Lecturas: {self.csv_nombre}\nResumen: {self.barrido_resumen_nombre}")
            self.actualizar_estado_ui()

    def toggle_pausa(self, checked):
        self.pausado = checked
        if checked:
            self.btn_pausa.setText("Continuar vista")
        else:
            self.btn_pausa.setText("Pausar vista")
            self.reencuadrar_todo()

    def toggle_grabacion(self, checked, pedir_nombre=True, archivos=None):
        if self.barrido_activo:
            self.detener_barrido("Interrumpido: grabación detenida")
            return
        if checked:
            try:
                nombre = str((archivos or rutas_ensayo("manual"))[0])
                self.csv_file = open(nombre, mode='x', newline='')
                self.csv_writer = csv.writer(self.csv_file)
                self.csv_writer.writerow(["tiempo_s", "gas", "rpm", "voltaje_V", "raw_V", "fuerza_N", "edad_fuerza_ms",
                                          "barrido_sentido", "barrido_objetivo", "ensayo_tipo", "ensayo_paso",
                                          "ensayo_fase", "ensayo_repeticion", "delta_dshot", "ensayo_t_orden_s",
                                          "equilibrio_dshot"])
                self.csv_file.flush()
            except OSError as exc:
                if self.csv_file:
                    self.csv_file.close()
                self.csv_file = self.csv_writer = None
                self.btn_grabar.setChecked(False)
                QtWidgets.QMessageBox.critical(self, "Error de CSV", str(exc))
                return
            self.csv_nombre = nombre
            self.grabando = True
            self.btn_grabar.setChecked(True)
            self.btn_grabar.setText("Finalizar grabación")
        else:
            self.grabando = False
            if self.csv_file:
                try:
                    self.csv_file.close()
                except OSError as exc:
                    self.statusBar().showMessage(f"Error al cerrar CSV: {exc}")
                self.csv_file = None
            self.csv_writer = None
            self.btn_grabar.setChecked(False)
            self.btn_grabar.setText("Grabar CSV manual")
            if pedir_nombre:
                self.pedir_nombre_csv(self.csv_nombre)
                self.actualizar_estado_ui()

    def actualizar_datos(self):
        if not self.ser or not self.ser.is_open:
            return

        try:
            bytes_disp = self.ser.in_waiting
            if bytes_disp == 0:
                return
            self.rx_buffer += self.ser.read(bytes_disp)
        except (serial.SerialException, OSError) as exc:
            self.desconectar_dispositivos(f"Error STM32: {exc}")
            self.statusBar().showMessage(f"Error al leer STM32: {exc}")
            return
        recibido_en = time.monotonic()
        lineas = self.rx_buffer.split(b'\n')
        self.rx_buffer = lineas.pop()
        if self.descartar_primera_linea and lineas:
            lineas.pop(0)
            self.descartar_primera_linea = False

        filas = []
        for linea in lineas:
            partes = linea.split(b',')
            if len(partes) != 4:
                continue
            try:
                t_us = int(partes[0])
                gas = int(partes[1])
                rpm = int(partes[2])
                raw_v = int(partes[3])
            except ValueError:
                continue

            if not (0 <= t_us <= 0xFFFFFFFF and 0 <= gas <= 2047
                    and rpm >= 0 and 0 <= raw_v <= 4095):
                continue

            filas.append((t_us, gas, rpm, raw_v))

        if not filas:
            return
        self.ultima_telemetria_en = recibido_en
        if self.t0_host is None:
            self.iniciar_sesion()
        for t_us, gas, rpm, raw_v in filas:
            delta_us = ((t_us - self.ultimo_t_us) & 0xFFFFFFFF
                        if self.ultimo_t_us is not None else None)
            nuevo_tramo = delta_us is None or delta_us >= 0x80000000
            if nuevo_tramo:
                cola_us = (filas[-1][0] - t_us) & 0xFFFFFFFF
                if cola_us >= 0x80000000:
                    cola_us = 0
                self.motor_offset_s = recibido_en - self.t0_host - cola_us / 1_000_000.0
                self.motor_transcurrido_us = 0
            else:
                self.motor_transcurrido_us += delta_us
            self.ultimo_t_us = t_us
            t_s = self.motor_offset_s + self.motor_transcurrido_us / 1_000_000.0

            if self.buf_t and (nuevo_tramo or delta_us > 500000):
                self.buf_t.append(t_s)
                self.buf_gas.append(np.nan)
                self.buf_rpm.append(np.nan)
                self.buf_volt.append(np.nan)

            v_volt_inst = (raw_v * V_REF / ADC_MAX) * ESCALA_VOLTAJE
            self.ultimo_voltaje_sensor = v_volt_inst

            if (self.barrido_activo and self.barrido_inicio_paso_host is not None
                    and self.t0_host + t_s >= self.barrido_inicio_paso_host
                    and gas == self.barrido_valores[self.barrido_indice]):
                self.barrido_confirmado = True

            self.filtro_volt.append(v_volt_inst)

            volt = float(np.mean(self.filtro_volt))

            self.buf_t.append(t_s)
            self.buf_gas.append(gas)
            self.buf_rpm.append(rpm)
            self.buf_volt.append(volt)

            if self.grabando and self.csv_writer:
                fuerza, edad_ms = self.lectura_fuerza(self.t0_host + t_s)
                sentido, objetivo = self.metadatos_barrido(self.t0_host + t_s)
                try:
                    self.csv_writer.writerow([
                        f"{t_s:.6f}", gas, rpm, f"{volt:.3f}", raw_v,
                        f"{fuerza:.2f}" if fuerza is not None else "",
                        f"{edad_ms:.1f}" if edad_ms is not None else "",
                        sentido, objetivo,
                        *self.metadatos_ensayo(self.t0_host + t_s),
                    ])
                except OSError as exc:
                    if self.barrido_activo:
                        self.detener_barrido(f"Interrumpido: error CSV: {exc}")
                    else:
                        self.toggle_grabacion(False, pedir_nombre=False)
                    self.statusBar().showMessage(f"Error de CSV: {exc}")

        self.lbl_gas.setText(str(self.buf_gas[-1]))
        self.lbl_rpm.setText(str(self.buf_rpm[-1]))
        self.lbl_volt.setText(f"{self.buf_volt[-1]:.2f} V")
        if len(filas) > 1:
            intervalo_us = (filas[-1][0] - filas[0][0]) & 0xFFFFFFFF
            if 0 < intervalo_us < 0x80000000:
                frecuencia = (len(filas) - 1) * 1_000_000.0 / intervalo_us
                self.lbl_rate.setText(f"Frecuencia STM32: ~{frecuencia:.0f} Hz")

    def closeEvent(self, event):
        QtWidgets.QApplication.instance().removeEventFilter(self)
        self.timer_barrido.stop()
        self.timer.stop()
        self.timer_fh20.stop()
        self.desconectar_dispositivos("Ventana cerrada")
        event.accept()


if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    ventana = BancoMotorApp()
    ventana.show()
    sys.exit(app.exec_())

import math
import queue
import re
import sys
import threading
import time

import numpy as np
import pyqtgraph as pg
import serial
import serial.tools.list_ports
from PyQt5 import QtCore, QtGui, QtWidgets

UART_BAUDRATE = 115200
BAUD_RATES = ("115200", "230400", "460800", "921600")

# El firmware muestrea cada 5 ms y usa PWM de 10 bits (0..1024).
CONTROL_PERIOD = 0.005
WINDOW_SAMPLES = 2000
WINDOW_SECONDS = WINDOW_SAMPLES * CONTROL_PERIOD
PWM_MAX = 1024.0

UART_READ_TIMEOUT = 0.10
UART_QUEUE_SIZE = 1000
GUI_UPDATE_INTERVAL_MS = 20
PORT_SCAN_INTERVAL_MS = 1000
SYNC_RETRY_INTERVAL_MS = 350
SYNC_MAX_ATTEMPTS = 2

DEFAULT_REF = 0.0
DEFAULT_KP = 0.0
DEFAULT_KI = 0.0
DEFAULT_KD = 0.0
DEFAULT_WINDUP = True
DEFAULT_KICK = True

FLOAT_RE = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"
DATA_RE = re.compile(rf"^R({FLOAT_RE})A({FLOAT_RE})U({FLOAT_RE})$")
PARAM_ACK_RE = re.compile(
    rf"^ok\s+(kp|ki|kd|windup|kick|ref):({FLOAT_RE})$",
    re.IGNORECASE,
)
PARAMS_ACK_RE = re.compile(
    rf"^ok\s+params\s+"
    rf"kp:({FLOAT_RE})\s+"
    rf"ki:({FLOAT_RE})\s+"
    rf"kd:({FLOAT_RE})\s+"
    rf"windup:([01])\s+"
    rf"kick:([01])\s+"
    rf"ref:({FLOAT_RE})\s+"
    rf"state:([01])$",
    re.IGNORECASE,
)
STATE_ACK_RE = re.compile(r"^ok\s+(start|stop)$", re.IGNORECASE)
MCU_PORT_RE = re.compile(r"(ttyUSB|ttyACM|usbserial|usbmodem)")

OVERLAY_DISCONNECTED_TEXT = (
    "Microcontrolador no conectado\n"
    "Seleccione un puerto y presione Conectar para habilitar el gráfico y los controles"
)
OVERLAY_SYNCING_TEXT = "Sincronizando parámetros con el microcontrolador..."


class UARTReader(threading.Thread):
    def __init__(self, ser, rx_queue):
        super().__init__(daemon=True)
        self.ser = ser
        self.rx_queue = rx_queue
        self.stop_event = threading.Event()

    def run(self):
        while not self.stop_event.is_set():
            try:
                line = self.ser.readline()
                if not line:
                    continue
                text = line.decode("utf-8", errors="replace").strip()
                if text:
                    self._push_line(text)
            except serial.SerialException as exc:
                if not self.stop_event.is_set():
                    self._push_line(f"__SERIAL_ERROR__:{exc}")
                break
            except Exception as exc:
                if not self.stop_event.is_set():
                    self._push_line(f"__THREAD_ERROR__:{exc}")
                break

    def _push_line(self, line):
        try:
            self.rx_queue.put_nowait(line)
        except queue.Full:
            try:
                self.rx_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self.rx_queue.put_nowait(line)
            except queue.Full:
                pass

    def stop(self):
        self.stop_event.set()


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Control de Posición PID")
        self.resize(1150, 800)

        self.ser = None
        self.port_name = ""
        self.rx_queue = queue.Queue(maxsize=UART_QUEUE_SIZE)
        self.reader_thread = None
        self.connected = False
        self.streaming = False
        self.syncing = False
        self.synced = False
        self._sync_attempts = 0
        self._available_ports = None

        self.last_ref = 0.0
        self.last_angle = 0.0
        self.last_error = 0.0
        self.last_u_percent = 0.0

        self.kp = DEFAULT_KP
        self.ki = DEFAULT_KI
        self.kd = DEFAULT_KD
        self.windup = DEFAULT_WINDUP
        self.kick = DEFAULT_KICK
        self.firmware_ref = DEFAULT_REF

        self.rx_data_pending = []
        self.plot_data = np.full((4, WINDOW_SAMPLES), np.nan)
        self.x_axis = np.arange(WINDOW_SAMPLES) * CONTROL_PERIOD

        self.init_ui()
        self.sync_default_parameters_to_ui()
        self.refresh_ports(force=True)

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.process_uart_and_update_gui)

        self.sync_timer = QtCore.QTimer(self)
        self.sync_timer.timeout.connect(self._on_sync_timeout)

        self.port_scan_timer = QtCore.QTimer(self)
        self.port_scan_timer.timeout.connect(self.auto_refresh_ports)
        self.port_scan_timer.start(PORT_SCAN_INTERVAL_MS)

    def init_ui(self):
        container = QtWidgets.QWidget()
        self.setCentralWidget(container)
        main_layout = QtWidgets.QVBoxLayout(container)

        main_layout.addWidget(self._build_connection_bar())
        main_layout.addWidget(self._build_plot_panel(), stretch=3)

        bottom_layout = QtWidgets.QHBoxLayout()
        bottom_layout.addWidget(self._build_readings_group(), stretch=1)
        bottom_layout.addWidget(self._build_config_group(), stretch=1)
        main_layout.addLayout(bottom_layout, stretch=1)

    def _build_connection_bar(self):
        bar = QtWidgets.QFrame()
        bar.setFrameShape(QtWidgets.QFrame.StyledPanel)
        bar.setFrameShadow(QtWidgets.QFrame.Raised)

        layout = QtWidgets.QHBoxLayout(bar)
        layout.setContentsMargins(10, 6, 10, 6)
        layout.setSpacing(10)

        self.combo_port = QtWidgets.QComboBox()
        self.combo_port.setMinimumWidth(160)

        self.btn_refresh = QtWidgets.QPushButton("Refrescar")
        self.btn_refresh.clicked.connect(lambda: self.refresh_ports(force=True))

        self.combo_baud = QtWidgets.QComboBox()
        self.combo_baud.addItems(BAUD_RATES)
        self.combo_baud.setCurrentText(str(UART_BAUDRATE))

        self.btn_connect = QtWidgets.QPushButton("Conectar")
        self.btn_connect.setMinimumWidth(115)
        self.btn_connect.clicked.connect(self.toggle_connection)

        self.lbl_connection_status = QtWidgets.QLabel()
        self.set_connection_status("● Desconectado", "disconnected")

        layout.addWidget(QtWidgets.QLabel("Puerto:"))
        layout.addWidget(self.combo_port)
        layout.addWidget(self.btn_refresh)
        layout.addSpacing(8)
        layout.addWidget(QtWidgets.QLabel("Baud Rate:"))
        layout.addWidget(self.combo_baud)
        layout.addSpacing(8)
        layout.addWidget(self.btn_connect)
        layout.addStretch()
        layout.addWidget(self.lbl_connection_status)
        return bar

    def _build_plot_panel(self):
        wrapper = QtWidgets.QWidget()
        layout = QtWidgets.QGridLayout(wrapper)
        layout.setContentsMargins(0, 0, 0, 0)

        self.plot = pg.PlotWidget()
        self.plot.setBackground("k")
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.setLabel("bottom", "Tiempo", units="s")
        self.plot.setLabel("left", "Ángulo / Error", units="°")
        self.plot.setXRange(0, WINDOW_SECONDS, padding=0)
        self.plot.setYRange(-360, 360, padding=0)
        self.plot.setLimits(
            xMin=0,
            xMax=WINDOW_SECONDS,
            yMin=-360,
            yMax=360,
            minYRange=720,
            maxYRange=720,
        )
        self.plot.setMouseEnabled(x=True, y=False)
        self.plot.showAxis("right")

        self.legend = self.plot.addLegend(offset=(10, 10))
        self.curve_ref = self.plot.plot(
            self.x_axis,
            self.plot_data[0],
            pen=pg.mkPen("y", width=2, style=QtCore.Qt.DashLine),
            name="Referencia [°]",
        )
        self.curve_ang = self.plot.plot(
            self.x_axis,
            self.plot_data[1],
            pen=pg.mkPen("b", width=2),
            name="Ángulo [°]",
        )
        self.curve_err = self.plot.plot(
            self.x_axis,
            self.plot_data[2],
            pen=pg.mkPen("r", width=2),
            name="Error [°]",
        )

        self.p2 = pg.ViewBox()
        self.plot.scene().addItem(self.p2)
        self.plot.getAxis("right").linkToView(self.p2)
        self.p2.setXLink(self.plot)
        self.plot.getAxis("right").setLabel("Señal de control", units="%")

        self.curve_u = pg.PlotCurveItem(
            self.x_axis, self.plot_data[3], pen=pg.mkPen("g", width=2)
        )
        self.p2.addItem(self.curve_u)
        self.p2.setYRange(-100, 100, padding=0)
        self.p2.setLimits(yMin=-100, yMax=100, minYRange=200, maxYRange=200)
        self.p2.setMouseEnabled(x=True, y=False)
        self.legend.addItem(self.curve_u, "Señal U [%]")
        self.plot.getViewBox().sigResized.connect(self.update_views)

        self.curves = (self.curve_ref, self.curve_ang, self.curve_err, self.curve_u)

        self.plot_overlay = QtWidgets.QLabel(OVERLAY_DISCONNECTED_TEXT)
        self.plot_overlay.setAlignment(QtCore.Qt.AlignCenter)
        self.plot_overlay.setStyleSheet(
            "background-color: rgba(35, 35, 35, 190);"
            "color: #d0d0d0;"
            "font-size: 14px;"
            "font-weight: bold;"
            "padding: 16px;"
        )

        layout.addWidget(self.plot, 0, 0)
        layout.addWidget(self.plot_overlay, 0, 0)
        self.plot_overlay.raise_()
        return wrapper

    def _build_readings_group(self):
        self.group_leidas = QtWidgets.QGroupBox("Lectura")
        layout = QtWidgets.QGridLayout(self.group_leidas)

        self.lbl_read_ref = QtWidgets.QLabel("Referencia: --")
        self.lbl_read_ang = QtWidgets.QLabel("Ángulo: --")
        self.lbl_read_err = QtWidgets.QLabel("Error: --")
        self.lbl_read_u = QtWidgets.QLabel("Señal U: --")

        self.lbl_param_kp = QtWidgets.QLabel(f"Kp: {DEFAULT_KP:.3f}")
        self.lbl_param_ki = QtWidgets.QLabel(f"Ki: {DEFAULT_KI:.3f}")
        self.lbl_param_kd = QtWidgets.QLabel(f"Kd: {DEFAULT_KD:.3f}")
        self.lbl_param_wu = QtWidgets.QLabel(
            f"Anti Wind-Up: {'SÍ' if DEFAULT_WINDUP else 'NO'}"
        )
        self.lbl_param_ks = QtWidgets.QLabel(
            f"Kickstart: {'SÍ' if DEFAULT_KICK else 'NO'}"
        )

        font = QtGui.QFont("Consolas", 13, QtGui.QFont.Bold)
        columns = (
            (self.lbl_read_ref, self.lbl_read_ang, self.lbl_read_err, self.lbl_read_u),
            (
                self.lbl_param_kp,
                self.lbl_param_ki,
                self.lbl_param_kd,
                self.lbl_param_wu,
                self.lbl_param_ks,
            ),
        )
        for col, labels in enumerate(columns):
            for row, label in enumerate(labels):
                label.setFont(font)
                layout.addWidget(label, row, col)

        return self.group_leidas

    def _build_config_group(self):
        self.group_mandar = QtWidgets.QGroupBox("Configuración")
        layout = QtWidgets.QGridLayout(self.group_mandar)

        self.ref_input = self._add_spinbox_row(layout, 0, "ref", "Ref: ", 0, 360, 1.0, "Enviar Ref")

        steps_layout = QtWidgets.QGridLayout()
        steps_layout.setSpacing(4)
        for col, step in enumerate((10, 45, 90, 180)):
            for row, delta in enumerate((step, -step)):
                btn = QtWidgets.QPushButton(f"{delta:+}°")
                btn.clicked.connect(lambda _, d=delta: self.step_reference(d))
                steps_layout.addWidget(btn, row, col)
        layout.addLayout(steps_layout, 1, 0, 1, 2)

        self.kp_input = self._add_spinbox_row(layout, 2, "kp", "Kp: ", 0, 1000, 0.1, "Enviar Kp")
        self.ki_input = self._add_spinbox_row(layout, 3, "ki", "Ki: ", 0, 1000, 0.1, "Enviar Ki")
        self.kd_input = self._add_spinbox_row(layout, 4, "kd", "Kd: ", 0, 1000, 0.1, "Enviar Kd")

        self.chk_windup = self._add_checkbox_row(
            layout, 5, "windup", "Activar Anti Wind-Up", DEFAULT_WINDUP
        )
        self.chk_kick = self._add_checkbox_row(
            layout, 6, "kick", "Activar kickstart", DEFAULT_KICK
        )

        self.btn_start_stop = QtWidgets.QPushButton("Iniciar Control")
        self.btn_start_stop.clicked.connect(self.toggle_start_stop)
        layout.addWidget(self.btn_start_stop, 7, 0, 1, 2)

        self.lbl_status = QtWidgets.QLabel("Sin conexión")
        self.lbl_status.setAlignment(QtCore.Qt.AlignCenter)
        layout.addWidget(self.lbl_status, 8, 0, 1, 2)

        self._numeric_params = {
            "kp": ("kp", self.kp_input),
            "ki": ("ki", self.ki_input),
            "kd": ("kd", self.kd_input),
            "ref": ("firmware_ref", self.ref_input),
        }
        self._bool_params = {
            "windup": ("windup", self.chk_windup),
            "kick": ("kick", self.chk_kick),
        }
        return self.group_mandar

    def _add_spinbox_row(self, layout, row, param, prefix, minimum, maximum, step, btn_text):
        spinbox = QtWidgets.QDoubleSpinBox()
        spinbox.setRange(minimum, maximum)
        spinbox.setSingleStep(step)
        spinbox.setPrefix(prefix)
        spinbox.setDecimals(3)
        spinbox.setFont(QtGui.QFont("Arial", 11))

        btn = QtWidgets.QPushButton(btn_text)
        btn.clicked.connect(lambda: self.send_parameter(param, spinbox.value()))

        layout.addWidget(spinbox, row, 0)
        layout.addWidget(btn, row, 1)
        return spinbox

    def _add_checkbox_row(self, layout, row, param, text, default):
        checkbox = QtWidgets.QCheckBox(text)
        checkbox.setChecked(default)

        btn = QtWidgets.QPushButton("Enviar")
        btn.clicked.connect(lambda: self.send_parameter(param, int(checkbox.isChecked())))

        layout.addWidget(checkbox, row, 0)
        layout.addWidget(btn, row, 1)
        return checkbox

    def sync_default_parameters_to_ui(self):
        self.kp = DEFAULT_KP
        self.ki = DEFAULT_KI
        self.kd = DEFAULT_KD
        self.windup = DEFAULT_WINDUP
        self.kick = DEFAULT_KICK
        self.firmware_ref = DEFAULT_REF

        self.ref_input.setValue(DEFAULT_REF)
        self.kp_input.setValue(DEFAULT_KP)
        self.ki_input.setValue(DEFAULT_KI)
        self.kd_input.setValue(DEFAULT_KD)
        self.chk_windup.setChecked(DEFAULT_WINDUP)
        self.chk_kick.setChecked(DEFAULT_KICK)

    def update_views(self):
        view_box = self.plot.getViewBox()
        self.p2.setGeometry(view_box.sceneBoundingRect())
        self.p2.linkedViewChanged(view_box, self.p2.XAxis)

    def set_connection_status(self, text, state="disconnected"):
        colors = {
            "connected": "#27ae60",
            "warning": "#d35400",
            "disconnected": "#c0392b",
        }
        color = colors.get(state, "#c0392b")
        self.lbl_connection_status.setText(text)
        self.lbl_connection_status.setStyleSheet(f"color: {color}; font-weight: bold;")

    def set_streaming_state(self, active, status_text):
        self.streaming = active
        self.btn_start_stop.setText("Detener Control" if active else "Iniciar Control")
        self.lbl_status.setText(status_text)

    @staticmethod
    def is_microcontroller_port(port):
        device = port.device or ""
        hwid = (port.hwid or "").upper()
        if port.vid is not None and port.pid is not None:
            return True
        return "USB" in hwid or bool(MCU_PORT_RE.search(device))

    def auto_refresh_ports(self):
        if self.connected or self.combo_port.view().isVisible():
            return
        self.refresh_ports(force=False)

    def refresh_ports(self, force=False):
        ports = sorted(
            (
                (port.device, port.description or "")
                for port in serial.tools.list_ports.comports()
                if self.is_microcontroller_port(port)
            ),
            key=lambda item: item[0],
        )

        if not force and ports == self._available_ports:
            return

        self._available_ports = ports
        current_device = self.combo_port.currentData()

        self.combo_port.blockSignals(True)
        self.combo_port.clear()

        if not ports:
            self.combo_port.addItem("Sin puertos detectados", "")
        else:
            for index, (device, description) in enumerate(ports):
                self.combo_port.addItem(device, device)
                if description and description != "n/a":
                    self.combo_port.setItemData(
                        index, f"{device} - {description}", QtCore.Qt.ToolTipRole
                    )

            if current_device:
                idx = self.combo_port.findData(current_device)
                if idx >= 0:
                    self.combo_port.setCurrentIndex(idx)

        self.combo_port.blockSignals(False)
        self.update_connection_ui_state()

    def update_connection_ui_state(self):
        has_port = bool(self.combo_port.currentData())

        self.combo_port.setEnabled(not self.connected and has_port)
        self.combo_baud.setEnabled(not self.connected)
        self.btn_refresh.setEnabled(not self.connected)

        if self.connected:
            self.btn_connect.setText("Desconectar")
            self.btn_connect.setEnabled(True)
            self.btn_connect.setStyleSheet(
                "QPushButton { background-color: #e74c3c; color: white; "
                "font-weight: bold; padding: 4px 12px; }"
            )
        else:
            self.btn_connect.setText("Conectar")
            self.btn_connect.setEnabled(has_port)
            self.btn_connect.setStyleSheet(
                "QPushButton { background-color: #2ecc71; color: white; "
                "font-weight: bold; padding: 4px 12px; }"
                "QPushButton:disabled { background-color: #95a5a6; color: #ecf0f1; }"
            )

        controls_ready = self.connected and not self.syncing
        self.plot.setEnabled(controls_ready)
        self.plot_overlay.setText(
            OVERLAY_SYNCING_TEXT if self.syncing else OVERLAY_DISCONNECTED_TEXT
        )
        self.plot_overlay.setVisible(not controls_ready)
        if not controls_ready:
            self.plot_overlay.raise_()

        self.group_leidas.setEnabled(controls_ready)
        self.group_mandar.setEnabled(controls_ready)

    def toggle_connection(self):
        if self.connected:
            self.reset_app()
        else:
            self.start_connection()

    def start_connection(self):
        if self.connected:
            return

        port = (self.combo_port.currentData() or "").strip()
        if not port:
            QtWidgets.QMessageBox.warning(
                self, "Puerto serie", "No hay ningún puerto disponible."
            )
            return

        if self.reader_thread is not None or self.ser is not None:
            self.disconnect_serial(send_stop=False)

        ser = None
        try:
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = int(self.combo_baud.currentText())
            ser.bytesize = serial.EIGHTBITS
            ser.parity = serial.PARITY_NONE
            ser.stopbits = serial.STOPBITS_ONE
            ser.timeout = UART_READ_TIMEOUT
            ser.write_timeout = 1.0
            ser.open()

            # Espera breve por estabilización o reinicio automático al abrir UART.
            time.sleep(0.2)
            ser.reset_input_buffer()
            ser.reset_output_buffer()

            self.port_scan_timer.stop()
            self.ser = ser
            self.port_name = port
            self.connected = True
            self.streaming = False
            self.syncing = True
            self.synced = False
            self._sync_attempts = 0
            self.clear_runtime_data(reset_params=False)

            if not self.timer.isActive():
                self.timer.start(GUI_UPDATE_INTERVAL_MS)

            self.reader_thread = UARTReader(self.ser, self.rx_queue)
            self.reader_thread.start()

            self.set_streaming_state(False, "Sincronizando parámetros...")
            self.set_connection_status(f"● Sincronizando {port}...", "warning")
            self.update_connection_ui_state()

            # Limpia una posible línea parcial en el buffer RX del ESP32 antes de pedir parámetros.
            try:
                self.ser.write(b"\n")
            except (serial.SerialException, OSError) as exc:
                self.handle_serial_error(str(exc))
                return

            self._request_params_sync()
            if self.connected and self.syncing:
                self.sync_timer.start(SYNC_RETRY_INTERVAL_MS)
        except Exception as exc:
            self.connected = False
            self.streaming = False
            self.syncing = False
            self.synced = False
            if ser is not None and ser.is_open:
                try:
                    ser.close()
                except Exception:
                    pass
            self.ser = None
            if not self.port_scan_timer.isActive():
                self.port_scan_timer.start(PORT_SCAN_INTERVAL_MS)
            self.update_connection_ui_state()
            QtWidgets.QMessageBox.critical(
                self, "Error de conexión", f"No se pudo abrir el puerto:\n\n{exc}"
            )

    def _request_params_sync(self):
        if not self.connected or not self.syncing:
            return
        self._sync_attempts += 1
        self.send_command("get")

    def _on_sync_timeout(self):
        if not self.connected or not self.syncing:
            self.sync_timer.stop()
            return

        if self._sync_attempts < SYNC_MAX_ATTEMPTS:
            self._request_params_sync()
            return

        self.sync_timer.stop()
        self.syncing = False
        self.synced = False
        self.set_streaming_state(False, "Conectado - Sin sincronizar parámetros")
        self.set_connection_status(
            f"● Conectado a {self.port_name} (sin sincronizar)", "warning"
        )
        self.update_labels()
        self.update_connection_ui_state()
        QtWidgets.QMessageBox.warning(
            self,
            "Sincronización de parámetros",
            "No se pudieron leer los parámetros actuales del microcontrolador.\n\n"
            "Los valores mostrados pueden no coincidir con los del dispositivo.",
        )

    def disconnect_serial(self, send_stop=True):
        self.sync_timer.stop()
        self.timer.stop()

        ser = self.ser
        was_connected = self.connected

        self.streaming = False
        self.connected = False
        self.syncing = False
        self.synced = False

        if send_stop and was_connected and ser is not None and ser.is_open:
            try:
                ser.write(b"stop\n")
                ser.flush()
            except Exception:
                pass

        if self.reader_thread is not None:
            self.reader_thread.stop()

        # Cerrar el puerto antes del join desbloquea readline().
        if ser is not None and ser.is_open:
            try:
                ser.close()
            except Exception:
                pass
        self.ser = None

        if self.reader_thread is not None:
            self.reader_thread.join(timeout=0.5)
            self.reader_thread = None

        self.clear_rx_queue()

    def reset_app(self):
        self.disconnect_serial(send_stop=True)
        self.set_streaming_state(False, "Sin conexión")
        self.set_connection_status("● Desconectado", "disconnected")
        self.clear_runtime_data(reset_params=True)
        self.refresh_ports(force=True)
        if not self.port_scan_timer.isActive():
            self.port_scan_timer.start(PORT_SCAN_INTERVAL_MS)

    def send_command(self, command):
        if not self.connected or self.ser is None or not self.ser.is_open:
            return False

        try:
            message = f"{command.rstrip()}\n"
            self.ser.write(message.encode("ascii"))
            return True
        except (serial.SerialException, OSError) as exc:
            self.handle_serial_error(str(exc))
            return False

    def send_parameter(self, parameter, value):
        self.send_command(f"set {parameter} {value:.6f}")

    def step_reference(self, delta):
        new_ref = round((self.ref_input.value() + delta) % 360.0, 3)
        if new_ref >= 360.0:
            new_ref = 0.0
        self.ref_input.setValue(new_ref)
        self.send_parameter("ref", new_ref)

    def toggle_start_stop(self):
        if not self.connected:
            return

        if self.streaming:
            if self.send_command("stop"):
                self.set_streaming_state(False, "Control detenido")
        elif self.send_command("start"):
            self.set_streaming_state(True, "Control iniciado")

    def process_uart_and_update_gui(self):
        if not self.connected:
            return

        for _ in range(UART_QUEUE_SIZE):
            try:
                line = self.rx_queue.get_nowait()
            except queue.Empty:
                break
            self.process_uart_line(line)

        self.update_labels()
        self.update_plot()

    def process_uart_line(self, line):
        if line.startswith(("__SERIAL_ERROR__:", "__THREAD_ERROR__:")):
            self.handle_serial_error(line.split(":", 1)[1])
            return

        params_match = PARAMS_ACK_RE.match(line)
        if params_match:
            self.apply_synced_parameters(
                kp=float(params_match.group(1)),
                ki=float(params_match.group(2)),
                kd=float(params_match.group(3)),
                windup=params_match.group(4) == "1",
                kick=params_match.group(5) == "1",
                ref=float(params_match.group(6)),
                running=params_match.group(7) == "1",
            )
            return

        state_match = STATE_ACK_RE.match(line)
        if state_match:
            active = state_match.group(1).lower() == "start"
            self.set_streaming_state(
                active, "Control activo" if active else "Control detenido"
            )
            return

        param_match = PARAM_ACK_RE.match(line)
        if param_match:
            self.update_parameter(
                param_match.group(1).lower(), float(param_match.group(2))
            )
            return

        data_match = DATA_RE.match(line)
        if data_match:
            ref, angle, u_raw = (float(data_match.group(i)) for i in (1, 2, 3))
            error = self.calculate_angular_error(ref, angle)
            u_percent = float(np.clip(u_raw / PWM_MAX * 100.0, -100.0, 100.0))

            self.rx_data_pending.append((ref, angle, error, u_percent))
            self.last_ref = ref
            self.last_angle = angle
            self.last_error = error
            self.last_u_percent = u_percent

    def apply_synced_parameters(self, kp, ki, kd, windup, kick, ref, running):
        if not all(math.isfinite(val) for val in (kp, ki, kd, ref)):
            return

        self.sync_timer.stop()
        self.syncing = False
        self.synced = True

        self.update_parameter("kp", kp)
        self.update_parameter("ki", ki)
        self.update_parameter("kd", kd)
        self.update_parameter("windup", 1 if windup else 0)
        self.update_parameter("kick", 1 if kick else 0)
        self.update_parameter("ref", ref)

        self.set_streaming_state(
            running, "Control activo" if running else "Conectado - Control detenido"
        )
        self.set_connection_status(f"● Conectado a {self.port_name}", "connected")
        self.update_labels()
        self.update_connection_ui_state()

    def update_parameter(self, parameter, value):
        if parameter in self._numeric_params:
            attr, spinbox = self._numeric_params[parameter]
            setattr(self, attr, value)
            spinbox.setValue(value)
        elif parameter in self._bool_params:
            attr, checkbox = self._bool_params[parameter]
            state = value != 0
            setattr(self, attr, state)
            checkbox.setChecked(state)

    @staticmethod
    def calculate_angular_error(ref, angle):
        error = ref - angle
        if error > 180.0:
            error -= 360.0
        elif error < -180.0:
            error += 360.0
        return error

    def update_labels(self):
        if not self.connected:
            self.lbl_read_ref.setText("Referencia: --")
            self.lbl_read_ang.setText("Ángulo: --")
            self.lbl_read_err.setText("Error: --")
            self.lbl_read_u.setText("Señal U: --")
        else:
            self.lbl_read_ref.setText(f"Referencia: {self.last_ref:.2f} °")
            self.lbl_read_ang.setText(f"Ángulo: {self.last_angle:.2f} °")
            self.lbl_read_err.setText(f"Error: {self.last_error:.2f} °")
            self.lbl_read_u.setText(f"Señal U: {self.last_u_percent:.2f} %")

        self.lbl_param_kp.setText(f"Kp: {self.kp:.3f}")
        self.lbl_param_ki.setText(f"Ki: {self.ki:.3f}")
        self.lbl_param_kd.setText(f"Kd: {self.kd:.3f}")
        self.lbl_param_wu.setText(f"Anti Wind-Up: {'SÍ' if self.windup else 'NO'}")
        self.lbl_param_ks.setText(f"Kickstart: {'SÍ' if self.kick else 'NO'}")

    def refresh_curves(self):
        for curve, series in zip(self.curves, self.plot_data):
            curve.setData(self.x_axis, series)

    def update_plot(self):
        if not self.rx_data_pending:
            return

        data = np.asarray(self.rx_data_pending, dtype=float).T
        self.rx_data_pending = []
        num_new = data.shape[1]

        if num_new >= WINDOW_SAMPLES:
            self.plot_data[:] = data[:, -WINDOW_SAMPLES:]
        else:
            self.plot_data[:, :-num_new] = self.plot_data[:, num_new:]
            self.plot_data[:, -num_new:] = data

        self.refresh_curves()

    def clear_rx_queue(self):
        while True:
            try:
                self.rx_queue.get_nowait()
            except queue.Empty:
                break

    def clear_runtime_data(self, reset_params=True):
        self.clear_rx_queue()
        self.rx_data_pending = []
        self.plot_data.fill(np.nan)

        self.last_ref = 0.0
        self.last_angle = 0.0
        self.last_error = 0.0
        self.last_u_percent = 0.0

        if reset_params:
            self.sync_default_parameters_to_ui()
        self.update_labels()
        self.refresh_curves()

    def handle_serial_error(self, message):
        if not self.connected and self.ser is None:
            return

        self.disconnect_serial(send_stop=False)
        self.set_streaming_state(False, "Error de comunicación")
        self.set_connection_status("● Error de comunicación", "disconnected")
        self.update_labels()
        self.refresh_ports(force=True)
        if not self.port_scan_timer.isActive():
            self.port_scan_timer.start(PORT_SCAN_INTERVAL_MS)
        print(f"Error UART: {message}")

    def closeEvent(self, event):
        self.port_scan_timer.stop()
        self.disconnect_serial(send_stop=True)
        event.accept()


if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())

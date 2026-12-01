"""Ventana principal de la aplicación de control del péndulo."""

from __future__ import annotations

from collections import deque
from enum import Enum
import math

import pyqtgraph as pg
from PySide6.QtCore import QLocale, Qt, QTimer
from PySide6.QtGui import QDoubleValidator, QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QButtonGroup,
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
    QTabWidget,
)

from .serial_manager import ConnectionState, SerialManager


# Límites de formato, no límites mecánicos del péndulo. Los límites físicos
# reales deben definirse cuando se conozca el recorrido permitido del mecanismo
# y deben volver a validarse obligatoriamente en el firmware.
TARGET_INPUT_DECIMALS = 3
GRAPH_BUFFER_SIZE = 1500
GRAPH_REFRESH_MS = 33  # aproximadamente 30 actualizaciones visuales por segundo
TELEMETRY_TIMEOUT_MS = 1500  # provisional; ajustar a la frecuencia real del ESP32

class MotionState(str, Enum):
    UNKNOWN = "UNKNOWN"
    IDLE = "IDLE"
    REQUESTED = "REQUESTED"
    EXECUTING = "EXECUTING"
    STOP_REQUESTED = "STOP_REQUESTED"
    COMPLETED = "COMPLETED"
    STOPPED = "STOPPED"
    FAULT = "FAULT"


APP_STYLE = """
QWidget {
    background-color: #101820;
    color: #E8EEF4;
    font-family: 'Segoe UI';
    font-size: 10pt;
}
QMainWindow { background-color: #101820; }
QLabel { background-color: transparent; }
QFrame#Card {
    background-color: #18232E;
    border: 1px solid #263646;
    border-radius: 12px;
}
QFrame#SubCard {
    background-color: #202E3A;
    border: 1px solid #2B3C4B;
    border-radius: 10px;
}
QFrame#Separator {
    background-color: #2B3C4B;
    border: 0;
    max-height: 1px;
}
QLabel#Title { font-size: 20pt; font-weight: 700; color: #F4F7FA; }
QLabel#Subtitle { color: #91A1B1; font-size: 9pt; }
QLabel#SectionTitle { font-size: 11pt; font-weight: 700; color: #F1F5F9; }
QLabel#Muted { color: #91A1B1; }
QLabel#MetricValue { font-size: 25pt; font-weight: 700; color: #F4F7FA; }
QLabel#MetricUnit { color: #91A1B1; font-size: 9pt; }
QLabel#ConnectionStatus {
    background-color: #3B2B1C;
    color: #F6C779;
    border: 1px solid #72552E;
    border-radius: 9px;
    padding: 7px 12px;
    font-weight: 600;
}
QLabel#ConnectionStatus[connected="true"] {
    background-color: #173B31;
    color: #8DE0B7;
    border: 1px solid #276B53;
}
QLineEdit, QComboBox, QDoubleSpinBox {
    background-color: #101820;
    border: 1px solid #34495B;
    border-radius: 7px;
    padding: 9px 10px;
    min-height: 20px;
    selection-background-color: #2878B8;
}
QLineEdit:focus, QComboBox:focus, QDoubleSpinBox:focus { border: 1px solid #4B9AD6; }
QComboBox::drop-down { border: 0; width: 25px; }
QComboBox QAbstractItemView {
    background-color: #18232E;
    border: 1px solid #34495B;
    selection-background-color: #285B82;
}
QPushButton {
    background-color: #263747;
    border: 1px solid #3A5063;
    border-radius: 8px;
    padding: 9px 13px;
    font-weight: 600;
}
QPushButton:hover { background-color: #30485C; }
QPushButton:pressed { background-color: #1D2B38; }
QPushButton:disabled { color: #657583; background-color: #202B35; border-color: #2A3742; }
QPushButton#PrimaryButton {
    background-color: #1976B9;
    border: 1px solid #278BD0;
    color: white;
}
QPushButton#PrimaryButton:hover { background-color: #2388CC; }
QPushButton#DangerButton {
    background-color: #43262B;
    border: 1px solid #81424B;
    color: #FFB6BC;
}
QPushButton#DangerButton:hover { background-color: #593037; }
QPushButton#StopButton {
    background-color: #762F38;
    border: 1px solid #B64D5A;
    color: #FFFFFF;
    font-size: 11pt;
    font-weight: 700;
    padding: 12px;
}
QPushButton#StopButton:hover { background-color: #913944; }
QPushButton#MethodButton { background-color: #202E3A; border: 1px solid #34495B; padding: 10px 5px; }
QPushButton#MethodButton:checked { background-color: #174D72; border: 1px solid #328BC2; color: #FFFFFF; }
QPushButton#MethodButton:hover { border-color: #4B9AD6; }
/* Apariencia de botones deshabilitados */
QPushButton#PrimaryButton:disabled,
QPushButton#DangerButton:disabled,
QPushButton#StopButton:disabled,
QPushButton#MethodButton:disabled,
QPushButton#MethodButton:checked:disabled {
    background-color: #202B35;
    border: 1px solid #2A3742;
    color: #657583;
}
QLabel#InlineStatus { color: #91A1B1; font-size: 9pt; }
QLabel#StateValue { font-size: 15pt; font-weight: 700; color: #D7E0E8; }
QLabel#StateValue[fault="true"] { color: #FF8D96; }
QLabel#StateValue[executing="true"] { color: #7BC4FF; }
"""


class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("MiniProyecto")
        # Tamaño más adecuado para pantallas de laptop comunes.
        self.resize(1120, 740)
        self.setMinimumSize(940, 610)
        self.setStyleSheet(APP_STYLE)

        self.serial = SerialManager(self)
        self._connection_state = ConnectionState.DISCONNECTED
        self._motion_state = MotionState.UNKNOWN
        self._last_command_detail = "Esperando dispositivo"

        # Estos buffers conservan una ventana reciente para la gráfica en vivo.
        # No son un registro histórico completo ni una función de exportación.
        self._time_data: deque[float] = deque(maxlen=GRAPH_BUFFER_SIZE)
        self._reference_data: deque[float] = deque(maxlen=GRAPH_BUFFER_SIZE)
        self._position_data: deque[float] = deque(maxlen=GRAPH_BUFFER_SIZE)
        self._control_data: deque[float] = deque(maxlen=GRAPH_BUFFER_SIZE)
        self._graph_dirty = False
        self._metric_labels: dict[str, QLabel] = {}

        self._build_ui()
        self._connect_signals()
        self._refresh_ports()

        self._telemetry_received_once = False
        self._telemetry_timer = QTimer(self)
        self._telemetry_timer.setSingleShot(True)
        self._telemetry_timer.timeout.connect(self._on_telemetry_timeout)
        self._apply_connection_state(ConnectionState.DISCONNECTED)

        # El gráfico se redibuja a un ritmo visual estable, no en cada paquete.
        self._plot_timer = QTimer(self)
        self._plot_timer.setInterval(GRAPH_REFRESH_MS)
        self._plot_timer.timeout.connect(self._refresh_plot)
        self._plot_timer.start()

        # Escape solicita una detención por software; no sustituye un paro físico.
        self._stop_shortcut = QShortcut(QKeySequence(Qt.Key.Key_Escape), self)
        self._stop_shortcut.activated.connect(self._send_stop)

    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(20, 16, 20, 14)
        root.setSpacing(13)

        root.addLayout(self._build_header())
        root.addWidget(self._build_connection_card())

        content = QHBoxLayout()
        content.setSpacing(13)
        content.addWidget(self._build_control_card(), 0)
        content.addWidget(self._build_monitor_panel(), 1)
        root.addLayout(content, 1)

        self.footer_status = QLabel(
            "Conecta el microcontrolador para habilitar los controles."
        )
        self.footer_status.setObjectName("InlineStatus")
        root.addWidget(self.footer_status)

    def _build_header(self) -> QHBoxLayout:
        layout = QHBoxLayout()
        title_block = QVBoxLayout()
        title = QLabel("MiniProyecto")
        title.setObjectName("Title")
        subtitle = QLabel("Generación de referencia Telemetría")
        subtitle.setObjectName("Subtitle")
        title_block.addWidget(title)
        title_block.addWidget(subtitle)
        layout.addLayout(title_block)
        layout.addStretch(1)

        self.connection_badge = QLabel("●  Desconectado")
        self.connection_badge.setObjectName("ConnectionStatus")
        self.connection_badge.setProperty("connected", False)
        self.connection_badge.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(self.connection_badge, 0, Qt.AlignmentFlag.AlignVCenter)
        return layout

    def _card(self, object_name: str = "Card") -> QFrame:
        frame = QFrame()
        frame.setObjectName(object_name)
        return frame

    def _build_connection_card(self) -> QFrame:
        card = self._card()
        layout = QHBoxLayout(card)
        layout.setContentsMargins(15, 11, 15, 11)
        layout.setSpacing(10)

        title = QLabel("COMUNICACIÓN SERIAL")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)

        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(145)
        self.port_combo.setSizePolicy(
            QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed
        )
        self.port_combo.setToolTip("Puerto serial del ESP32")
        layout.addWidget(self.port_combo, 2)

        self.refresh_button = QPushButton("Actualizar")
        layout.addWidget(self.refresh_button)

        baud_label = QLabel("Baudios")
        baud_label.setObjectName("Muted")
        layout.addWidget(baud_label)
        self.baud_combo = QComboBox()
        self.baud_combo.addItems(["115200", "9600", "57600", "230400"])
        self.baud_combo.setCurrentText("115200")
        self.baud_combo.setMinimumWidth(100)
        layout.addWidget(self.baud_combo)

        self.connect_button = QPushButton("Conectar")
        self.connect_button.setObjectName("PrimaryButton")
        self.connect_button.setMinimumWidth(120)
        layout.addWidget(self.connect_button)
        return card

    def _build_control_card(self) -> QFrame:
        card = self._card()
        card.setMinimumWidth(315)
        card.setMaximumWidth(370)
        layout = QVBoxLayout(card)
        layout.setContentsMargins(17, 16, 17, 16)
        layout.setSpacing(11)

        heading = QLabel("CONFIGURACIÓN DE MOVIMIENTO")
        heading.setObjectName("SectionTitle")
        layout.addWidget(heading)

        method_label = QLabel("Método de referencia")
        method_label.setObjectName("Muted")
        layout.addWidget(method_label)

        methods = QHBoxLayout()
        methods.setSpacing(6)
        self.method_group = QButtonGroup(self)
        self.method_group.setExclusive(True)
        self.method_buttons: dict[str, QPushButton] = {}
        for text, key in [
            ("Instatntanea", "STEP"),
            ("Lineal", "LINE"),
            ("Cúbica", "CUBIC"),
        ]:
            button = QPushButton(text)
            button.setObjectName("MethodButton")
            button.setCheckable(True)
            button.setMinimumHeight(40)
            self.method_group.addButton(button)
            self.method_buttons[key] = button
            methods.addWidget(button)
        self.method_buttons["STEP"].setChecked(True)
        self.method_group.buttonClicked.connect(self._on_method_changed)
        layout.addLayout(methods)

        target_label = QLabel("Posición final deseada")
        target_label.setObjectName("Muted")
        layout.addWidget(target_label)
        target_row = QHBoxLayout()
        self.target_input = QLineEdit("60.0")
        validator = QDoubleValidator(self)
        validator.setNotation(QDoubleValidator.Notation.StandardNotation)
        validator.setDecimals(TARGET_INPUT_DECIMALS)
        validator.setLocale(QLocale.c())
        self.target_input.setValidator(validator)
        self.target_input.setMaxLength(16)
        self.target_input.setPlaceholderText("Ej. 60.0")
        self.target_input.setMinimumHeight(40)
        self.target_input.setToolTip(
            "Introduce un ángulo en grados usando punto decimal. "
            "El firmware debe validar los límites físicos del mecanismo."
        )
        target_row.addWidget(self.target_input, 1)
        unit = QLabel("°")
        unit.setObjectName("MetricUnit")
        target_row.addWidget(unit)
        layout.addLayout(target_row)

        self.duration_label = QLabel("Duración de trayectoria")
        self.duration_label.setObjectName("Muted")
        layout.addWidget(self.duration_label)
        duration_row = QHBoxLayout()
        self.duration_spin = QDoubleSpinBox()
        self.duration_spin.setRange(0.01, 600.0)
        self.duration_spin.setDecimals(2)
        self.duration_spin.setSingleStep(0.1)
        self.duration_spin.setValue(3.0)
        self.duration_spin.setSuffix(" s")
        self.duration_spin.setMinimumHeight(40)
        duration_row.addWidget(self.duration_spin)
        layout.addLayout(duration_row)

        separator = QFrame()
        separator.setObjectName("Separator")
        separator.setFixedHeight(1)
        layout.addWidget(separator)

        actions_label = QLabel("Acciones")
        actions_label.setObjectName("Muted")
        layout.addWidget(actions_label)

        self.execute_button = QPushButton("START")
        self.execute_button.setObjectName("PrimaryButton")
        self.execute_button.setMinimumHeight(45)
        layout.addWidget(self.execute_button)

        self.home_button = QPushButton("HOME")
        self.home_button.setMinimumHeight(40)
        layout.addWidget(self.home_button)

        self.stop_button = QPushButton("Paro")
        self.stop_button.setObjectName("StopButton")
        self.stop_button.setMinimumHeight(50)
        self.stop_button.setToolTip(
            "Envía una solicitud STOP al ESP32. No sustituye un paro de emergencia físico."
        )
        layout.addWidget(self.stop_button)

        self._on_method_changed()

        return card

    def _build_monitor_panel(self) -> QWidget:
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(13)

        metrics = QGridLayout()
        metrics.setSpacing(10)
        metrics.addWidget(
            self._build_metric_card("POSICIÓN ACTUAL", "—", "°", "position"), 0, 0
        )
        metrics.addWidget(
            self._build_metric_card("REFERENCIA", "—", "°", "reference"), 0, 1
        )
        metrics.addWidget(self._build_state_card(), 0, 2)
        layout.addLayout(metrics)

        graph_card = self._card()
        graph_layout = QVBoxLayout(graph_card)
        graph_layout.setContentsMargins(15, 13, 15, 12)
        graph_layout.setSpacing(9)

        graph_header = QHBoxLayout()
        graph_title_block = QVBoxLayout()
        graph_title = QLabel("Gráfica comparativa")
        graph_title.setObjectName("SectionTitle")
        graph_subtitle = QLabel("Referencia generada frente a posición medida")
        graph_subtitle.setObjectName("Subtitle")
        graph_title_block.addWidget(graph_title)
        graph_title_block.addWidget(graph_subtitle)
        graph_header.addLayout(graph_title_block)
        graph_header.addStretch(1)

        self.clear_graph_button = QPushButton("Limpiar gráfica")
        graph_header.addWidget(self.clear_graph_button)
        graph_layout.addLayout(graph_header)

        self.plot_widget = pg.PlotWidget()
        self.plot_widget.setBackground("#18232E")
        self.plot_widget.showGrid(x=True, y=True, alpha=0.22)
        self.plot_widget.setLabel("left", "Ángulo (°)", color="#A9BAC8")
        self.plot_widget.setLabel("bottom", "Tiempo (s)", color="#A9BAC8")
        self.plot_widget.getAxis("left").enableAutoSIPrefix(False)
        self.plot_widget.getAxis("bottom").enableAutoSIPrefix(False)
        self.plot_widget.getAxis("left").setTextPen("#A9BAC8")
        self.plot_widget.getAxis("bottom").setTextPen("#A9BAC8")
        self.plot_widget.getAxis("left").setPen("#526575")
        self.plot_widget.getAxis("bottom").setPen("#526575")
        self.plot_widget.setMinimumHeight(300)
        self.plot_widget.setClipToView(True)
        self.plot_widget.setDownsampling(auto=True, mode="peak")

        legend = self.plot_widget.addLegend(offset=(12, 10))
        legend.setBrush(pg.mkBrush("#202E3A"))
        legend.setPen(pg.mkPen("#34495B"))
        self.reference_curve = self.plot_widget.plot(
            pen=pg.mkPen(
                color="#4C9BE8", width=2.2, style=Qt.PenStyle.DashLine
            ),
            name="Referencia",
        )
        self.position_curve = self.plot_widget.plot(
            pen=pg.mkPen(color="#4CC38A", width=2.2),
            name="Posición actual",
        )
        # Pestañas para organizar las dos gráficas.
        self.graph_tabs = QTabWidget()

        # Primera gráfica: referencia y posición.
        self.graph_tabs.addTab(
            self.plot_widget,
            "Referencia y posición"
        )

        # Segunda gráfica: salida y señal de control.
        self.control_graph_widget = pg.GraphicsLayoutWidget()
        self.control_graph_widget.setBackground("#18232E")

        # Gráfica superior: yk.
        self.yk_plot = self.control_graph_widget.addPlot(
            row=0, col=0
        )

        self.yk_plot.setLabel(
            "left", "y_k (°)", color="#4CC38A"
        )
        self.yk_plot.setLabel(
            "bottom", "Tiempo (s)", color="#A9BAC8"
        )
        self.yk_plot.showGrid(x=True, y=True, alpha=0.22)

        self.yk_curve = self.yk_plot.plot(
            pen=pg.mkPen(color="#4CC38A", width=2.2),
            name="y_k"
        )

        # Gráfica inferior: uk.
        self.uk_plot = self.control_graph_widget.addPlot(
            row=1, col=0
        )

        # Ambas gráficas comparten el mismo eje X.
        self.uk_plot.setXLink(self.yk_plot)

        self.uk_plot.setLabel(
            "left", "u_k (PWM)", color="#F0B44D"
        )
        self.uk_plot.setLabel(
            "bottom", "Tiempo (s)", color="#A9BAC8"
        )
        self.uk_plot.showGrid(x=True, y=True, alpha=0.22)

        self.uk_curve = self.uk_plot.plot(
            pen=pg.mkPen(color="#F0B44D", width=2.2),
            name="u_k"
        )

        self.control_graph_widget.setMinimumHeight(300)

        self.graph_tabs.addTab(
            self.control_graph_widget,
            "Control y salida"
        )

        graph_layout.addWidget(self.graph_tabs, 1)

        layout.addWidget(graph_card, 1)
        return panel

    def _build_metric_card(
        self, title: str, value: str, unit: str, key: str
    ) -> QFrame:
        card = self._card("SubCard")
        layout = QVBoxLayout(card)
        layout.setContentsMargins(13, 11, 13, 11)
        layout.setSpacing(4)

        label = QLabel(title)
        label.setObjectName("Muted")
        value_row = QHBoxLayout()
        value_label = QLabel(value)
        value_label.setObjectName("MetricValue")
        unit_label = QLabel(unit)
        unit_label.setObjectName("MetricUnit")
        value_row.addWidget(value_label, 0, Qt.AlignmentFlag.AlignBottom)
        value_row.addWidget(unit_label, 0, Qt.AlignmentFlag.AlignBottom)
        value_row.addStretch(1)
        layout.addWidget(label)
        layout.addLayout(value_row)

        self._metric_labels[key] = value_label
        return card

    def _build_state_card(self) -> QFrame:
        card = self._card("SubCard")
        layout = QVBoxLayout(card)
        layout.setContentsMargins(13, 11, 13, 11)
        layout.setSpacing(7)
        label = QLabel("ESTADO DEL SISTEMA")
        label.setObjectName("Muted")
        self.state_value = QLabel("Sin conexión")
        self.state_value.setObjectName("StateValue")
        self.state_value.setProperty("fault", False)
        self.state_value.setProperty("executing", False)
        self.state_detail = QLabel("Esperando dispositivo")
        self.state_detail.setObjectName("InlineStatus")
        self.state_detail.setWordWrap(True)
        self.telemetry_status = QLabel("Telemetría inactiva")
        self.telemetry_status.setObjectName("InlineStatus")
        layout.addWidget(label)
        layout.addWidget(self.state_value)
        layout.addWidget(self.state_detail)
        layout.addWidget(self.telemetry_status)
        layout.addStretch(1)
        return card

    def _connect_signals(self) -> None:
        self.refresh_button.clicked.connect(self._refresh_ports)
        self.connect_button.clicked.connect(self._toggle_connection)
        self.execute_button.clicked.connect(self._execute_move)
        self.target_input.returnPressed.connect(self._execute_move)
        self.home_button.clicked.connect(self._send_home)
        self.stop_button.clicked.connect(self._send_stop)
        self.clear_graph_button.clicked.connect(self._clear_graph)

        self.serial.connection_changed.connect(self._apply_connection_state)
        self.serial.status_message.connect(self._set_footer_status)
        self.serial.telemetry_received.connect(self._on_telemetry)
        self.serial.state_received.connect(self._on_state_received)
        self.serial.error_occurred.connect(self._on_serial_error)
        self.serial.request_rejected.connect(self._on_request_rejected)

    def _refresh_ports(self) -> None:
        previous = self.port_combo.currentData()
        self.port_combo.clear()
        for port_name, description in self.serial.available_ports():
            self.port_combo.addItem(f"{port_name} — {description}", port_name)

        if previous:
            index = self.port_combo.findData(previous)
            if index >= 0:
                self.port_combo.setCurrentIndex(index)

        if self.port_combo.count() == 0:
            self.port_combo.addItem("No se encontraron puertos", "")

    def _toggle_connection(self) -> None:
        if self._connection_state in {
            ConnectionState.CONNECTED,
            ConnectionState.CONNECTING,
        }:
            self.serial.disconnect_from_port()
            return

        port_name = self.port_combo.currentData()
        if not port_name:
            QMessageBox.information(
                self,
                "Puerto serial",
                "Conecta el ESP32 y actualiza la lista de puertos.",
            )
            return

        baud_rate = int(self.baud_combo.currentText())
        self.serial.connect_to_port(port_name, baud_rate)

    def _apply_connection_state(self, state: ConnectionState) -> None:
        """Aplica en un único lugar los cambios visuales de conexión."""
        self._connection_state = state

        state_labels = {
            ConnectionState.DISCONNECTED: "●  Desconectado",
            ConnectionState.CONNECTING: "●  Validando conexión",
            ConnectionState.CONNECTED: "●  Conectado",
        }
        self.connection_badge.setText(state_labels[state])
        self.connection_badge.setProperty(
            "connected", state is ConnectionState.CONNECTED
        )
        self._repolish(self.connection_badge)

        is_disconnected = state is ConnectionState.DISCONNECTED
        is_connecting = state is ConnectionState.CONNECTING
        is_connected = state is ConnectionState.CONNECTED

        # Evita conservar los colores de un FAULT/EXECUTING anterior al
        # desconectar o volver a establecer la comunicación.
        self.state_value.setProperty("fault", False)
        self.state_value.setProperty("executing", False)
        self._repolish(self.state_value)

        if is_connected:
            self.connect_button.setText("Desconectar")
            self.connect_button.setObjectName("DangerButton")

            self._motion_state = MotionState.UNKNOWN
            self.state_value.setText("Estado desconocido")
            self.state_detail.setText("Consultando estado del microcontrolador...")
        elif is_connecting:
            self._telemetry_timer.stop()
            self.telemetry_status.setText("Esperando validación del dispositivo")
            self.connect_button.setText("Cancelar")
            self.connect_button.setObjectName("DangerButton")
            self.state_value.setText("Validando")
            self.state_detail.setText("Esperando respuesta READY")
        else:
            self._telemetry_timer.stop()
            self.telemetry_status.setText("Telemetría inactiva")
            self.connect_button.setText("Conectar")
            self.connect_button.setObjectName("PrimaryButton")
            self._motion_state = MotionState.UNKNOWN
            self.state_value.setText("Sin conexión")
            self.state_detail.setText("Esperando dispositivo")

        self.connect_button.setEnabled(True)
        self.refresh_button.setEnabled(is_disconnected)
        self.port_combo.setEnabled(is_disconnected)
        self.baud_combo.setEnabled(is_disconnected)
        self._repolish(self.connect_button)
        self._update_control_availability()
        if is_connected:
            if not self.serial.request_status():
                self._set_footer_status(
                    "No se pudo consultar el estado del ESP32."
                )

    def _update_control_availability(self) -> None:
        connected = self._connection_state is ConnectionState.CONNECTED

        can_configure = connected and self._motion_state in {
            MotionState.IDLE.value,
            MotionState.COMPLETED.value,
            MotionState.STOPPED.value,
        }

        for button in self.method_buttons.values():
            button.setEnabled(can_configure)
        self.target_input.setEnabled(can_configure)
        self.duration_spin.setEnabled(
            can_configure and self._selected_method() != "STEP"
        )
        self.execute_button.setEnabled(can_configure)
        self.home_button.setEnabled(can_configure)
        # STOP queda disponible mientras exista conexión, incluso en reposo.
        self.stop_button.setEnabled(connected)

    def _selected_method(self) -> str:
        for method, button in self.method_buttons.items():
            if button.isChecked():
                return method
        return "STEP"

    def _on_method_changed(self, *_args) -> None:
        is_trajectory = self._selected_method() != "STEP"
        self.duration_label.setEnabled(is_trajectory)
        if is_trajectory:
            self.duration_label.setText("Duración de trayectoria")
        else:
            self.duration_label.setText("Duración (no aplica al Instantanea)")
        self._update_control_availability()

    def _execute_move(self) -> None:
        if not self.target_input.hasAcceptableInput():
            QMessageBox.warning(
                self,
                "Dato inválido",
                "Introduce una posición numérica con punto decimal y hasta tres decimales.",
            )
            self.target_input.setFocus()
            return

        raw_target = self.target_input.text().strip()
        try:
            target = float(raw_target)
        except ValueError:
            QMessageBox.warning(
                self, "Dato inválido", "Introduce una posición final numérica."
            )
            self.target_input.setFocus()
            return

        if not math.isfinite(target):
            QMessageBox.warning(
                self, "Dato inválido", "La posición debe ser un número finito."
            )
            self.target_input.setFocus()
            return

        method = self._selected_method()
        duration = 0.0 if method == "STEP" else self.duration_spin.value()
        if self.serial.send_move(method, target, duration):
            self._last_command_detail = f"Destino: {target:.2f}° · {method}"
            self._apply_motion_state("REQUESTED")

    def _send_home(self) -> None:
        if self.serial.send_home():
            self._last_command_detail = "Solicitud de regreso a HOME enviada"
            self._apply_motion_state("REQUESTED")

    def _send_stop(self) -> None:
        if not self.serial.is_connected:
            return
        if self.serial.send_stop():
            if self._motion_state in {"REQUESTED", "EXECUTING"}:
                self._apply_motion_state("STOP_REQUESTED")
            else:
                self.state_value.setText("Paro solicitado")
                self.state_detail.setText(
                    "Esperando confirmación del microcontrolador"
                )

    def _on_telemetry(self, elapsed_s: float, reference_deg: float, position_deg: float, control_output: float,) -> None:
        
        # Si el reloj del microcontrolador vuelve a cero, comienza un nuevo registro.
        if self._time_data and elapsed_s < self._time_data[-1]:
            self._clear_graph()

        self._time_data.append(elapsed_s)
        self._reference_data.append(reference_deg)
        self._position_data.append(position_deg)
        self._control_data.append(control_output)

        self._metric_labels["position"].setText(f"{position_deg:.2f}")
        self._metric_labels["reference"].setText(f"{reference_deg:.2f}")

        self._graph_dirty = True
        self._telemetry_received_once = True
        self.telemetry_status.setText("Telemetría activa")
        self._telemetry_timer.start(TELEMETRY_TIMEOUT_MS)
        # No sobrescribimos state_detail en cada muestra: así permanece visible
        # el último objetivo o la explicación del estado actual.

    def _refresh_plot(self) -> None:
        if not self._graph_dirty:
            return
        self.reference_curve.setData(list(self._time_data), list(self._reference_data))
        self.position_curve.setData(list(self._time_data), list(self._position_data))
        self._graph_dirty = False
        self.yk_curve.setData(list(self._time_data), list(self._position_data))
        self.uk_curve.setData(list(self._time_data), list(self._control_data))

    def _on_telemetry_timeout(self) -> None:
        if self.serial.is_connected:
            if self._telemetry_received_once:
                self.telemetry_status.setText("Telemetría sin actualizar")
            else:
                self.telemetry_status.setText("No se recibió telemetría")

    def _on_state_received(self, state: str) -> None:

        # Si se solicitó STOP y el dispositivo todavía reporta
        # EXECUTING, mantenemos la interfaz en STOP_REQUESTED.
        if (
            self._motion_state == "STOP_REQUESTED"
            and state == "EXECUTING"
        ):

            self.state_detail.setText(
                "El dispositivo continúa ejecutando. "
                "Esperando confirmación de detención."
            )

            return

        self._apply_motion_state(state)

    def _apply_motion_state(self, state: str) -> None:
        self._motion_state = state
        labels = {
            "IDLE": ("En espera", "Listo para recibir una solicitud"),
            "REQUESTED": ("Solicitud enviada", self._last_command_detail),
            "EXECUTING": ("Ejecutando", self._last_command_detail),
            "STOP_REQUESTED": (
                "Paro solicitado",
                "Esperando confirmación del microcontrolador",
            ),
            "COMPLETED": ("Completado", self._last_command_detail),
            "STOPPED": ("Detenido", "El microcontrolador reportó la detención"),
            "FAULT": ("Fallo", "El microcontrolador reportó una condición de error"),
        }
        label, detail = labels.get(state, (state, "Estado reportado por el dispositivo"))
        self.state_value.setText(label)
        self.state_detail.setText(detail)
        self.state_value.setProperty("fault", state == "FAULT")
        self.state_value.setProperty("executing", state == "EXECUTING")
        self._repolish(self.state_value)
        self._update_control_availability()

    def _on_serial_error(self, message: str) -> None:
        self._set_footer_status(message)
        if not self.serial.is_connected:
            self.state_value.setText("Conexión no disponible")
            self.state_detail.setText("Revisa el puerto y el firmware")

    def _on_request_rejected(self, message: str) -> None:

        self._set_footer_status(
            f"Solicitud rechazada: {message}"
        )

        if self._motion_state == "REQUESTED":

            self._apply_motion_state("IDLE")

            self.state_detail.setText(
                "El ESP32 rechazó la solicitud. "
                "Puedes corregir los parámetros."
            )

    def _set_footer_status(self, message: str) -> None:
        self.footer_status.setText(message)

    def _clear_graph(self) -> None:
        self._time_data.clear()
        self._reference_data.clear()
        self._position_data.clear()
        self.reference_curve.clear()
        self.position_curve.clear()
        self._control_data.clear()
        self.yk_curve.clear()
        self.uk_curve.clear()
        self._graph_dirty = False

    @staticmethod
    def _repolish(widget: QWidget) -> None:
        widget.style().unpolish(widget)
        widget.style().polish(widget)
        widget.update()

    def closeEvent(self, event) -> None:  # noqa: N802 - nombre exigido por Qt
        if (
            self._connection_state is ConnectionState.CONNECTED
            and self._motion_state in {"REQUESTED", "EXECUTING", "STOP_REQUESTED"}
        ):
            answer = QMessageBox.warning(
                self,
                "Movimiento en ejecución",
                "Cerrar esta ventana "
                "desconectará la supervisión, pero no garantiza detener el movimiento.\n\n"
                "Pulsa 'No' para volver y detenerlo desde la interfaz, o 'Sí' para "
                "cerrar sin enviar una orden de paro.",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
            if answer != QMessageBox.StandardButton.Yes:
                event.ignore()
                return

        self._plot_timer.stop()
        self._telemetry_timer.stop()
        self.serial.disconnect_from_port(announce=False)
        event.accept()

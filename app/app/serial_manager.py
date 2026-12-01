
from __future__ import annotations

from enum import Enum, auto
import math

from PySide6.QtCore import QObject, QIODevice, QTimer, Signal, Slot
from PySide6.QtSerialPort import QSerialPort, QSerialPortInfo


class ConnectionState(Enum):
    DISCONNECTED = auto()
    CONNECTING = auto()
    CONNECTED = auto()


class SerialManager(QObject):
    connection_changed = Signal(object)
    status_message = Signal(str)
    telemetry_received = Signal(float, float, float, float)
    state_received = Signal(str)
    error_occurred = Signal(str)
    request_rejected = Signal(str)

    HANDSHAKE_COMMAND = "HELLO"
    HANDSHAKE_PREFIX = "READY"
    HANDSHAKE_DELAY_MS = 700
    HANDSHAKE_TIMEOUT_MS = 3000

    def __init__(self, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._serial = QSerialPort(self)
        self._rx_buffer = bytearray()
        self._connected = False
        self._handshake_pending = False
        self._pending_operation: str | None = None
        self._stop_pending = False
        self._status_request_pending = False

        self._handshake_timer = QTimer(self)
        self._handshake_timer.setSingleShot(True)
        self._handshake_timer.timeout.connect(self._on_handshake_timeout)

        self._serial.readyRead.connect(self._on_ready_read)
        self._serial.errorOccurred.connect(self._on_serial_error)

    @staticmethod
    def available_ports() -> list[tuple[str, str]]:
        ports: list[tuple[str, str]] = []
        for info in QSerialPortInfo.availablePorts():
            description = info.description() or "Dispositivo serial"
            ports.append((info.portName(), description))
        return ports

    @property
    def is_connected(self) -> bool:
        return self._connected and self._serial.isOpen()

    def connect_to_port(self, port_name: str, baud_rate: int) -> None:
        if not port_name:
            self.error_occurred.emit("Selecciona un puerto serial.")
            return

        self.disconnect_from_port(announce=False)
        self._rx_buffer.clear()
        self._serial.setPortName(port_name)
        self._serial.setBaudRate(baud_rate)
        self._serial.setDataBits(QSerialPort.DataBits.Data8)
        self._serial.setParity(QSerialPort.Parity.NoParity)
        self._serial.setStopBits(QSerialPort.StopBits.OneStop)
        self._serial.setFlowControl(QSerialPort.FlowControl.NoFlowControl)

        if not self._serial.open(QIODevice.OpenModeFlag.ReadWrite):
            message = self._serial.errorString() or "No se pudo abrir el puerto serial."
            self.error_occurred.emit(message)
            self.connection_changed.emit(ConnectionState.DISCONNECTED)
            return

        self._handshake_pending = True
        self.status_message.emit(f"Puerto {port_name} abierto; validando dispositivo…")
        self.connection_changed.emit(ConnectionState.CONNECTING)
        self._handshake_timer.start(self.HANDSHAKE_TIMEOUT_MS)

        QTimer.singleShot(self.HANDSHAKE_DELAY_MS, self._send_handshake)

    def disconnect_from_port(self, announce: bool = True) -> None:
        self._handshake_timer.stop()
        self._handshake_pending = False
        was_active = self._serial.isOpen() or self._connected
        self._connected = False
        if self._serial.isOpen():
            self._serial.close()
        self._rx_buffer.clear()

        if announce and was_active:
            self.status_message.emit("Comunicación serial cerrada.")
        if announce:
            self.connection_changed.emit(ConnectionState.DISCONNECTED)

    def send_move(self, method: str, target_deg: float, duration_s: float) -> bool:
        return self._send_line(
            f"MOVE,{method},{target_deg:.3f},{duration_s:.3f}",
            operation="MOVE"
        )

    def send_home(self) -> bool:
        return self._send_line("HOME", operation="HOME")

    def send_stop(self) -> bool:
        return self._send_line("STOP", operation="STOP")

    def request_status(self) -> bool:
        return self._send_line("STATUS", operation="STATUS")

    def _send_line(
        self,
        message: str,
        operation: str | None = None
    ) -> bool:

        if not self.is_connected:
            self.error_occurred.emit(
                "No hay una conexión validada con el microcontrolador."
            )
            return False

        payload = (message + "\n").encode("ascii", errors="strict")

        previous_operation = self._pending_operation
        previous_stop = self._stop_pending
        previous_status = self._status_request_pending

        # Seguimiento independiente de cada operación.
        if operation in {"MOVE", "HOME"}:

            if self._pending_operation in {"MOVE", "HOME"}:
                self.status_message.emit(
                    "Ya existe una solicitud de movimiento pendiente."
                )
                return False

            self._pending_operation = operation

        elif operation == "STOP":

            self._stop_pending = True

        elif operation == "STATUS":

            self._status_request_pending = True

        written = self._serial.write(payload)

        if written != len(payload):

            self._pending_operation = previous_operation
            self._stop_pending = previous_stop
            self._status_request_pending = previous_status

            self.error_occurred.emit(
                "No se pudo escribir el mensaje completo "
                "en el puerto serial."
            )
            return False

        self._serial.flush()

        self.status_message.emit(
            f"Solicitud enviada: {message}"
        )

        return True

    @Slot()
    def _send_handshake(self) -> None:
        if not self._handshake_pending or not self._serial.isOpen():
            return
        payload = (self.HANDSHAKE_COMMAND + "\n").encode("ascii")
        written = self._serial.write(payload)
        if written != len(payload):
            self.error_occurred.emit("No se pudo enviar la solicitud inicial de conexión.")
        self._serial.flush()

    @Slot()
    def _on_ready_read(self) -> None:
        self._rx_buffer.extend(bytes(self._serial.readAll()))
        while b"\n" in self._rx_buffer:
            raw_line, _, remainder = self._rx_buffer.partition(b"\n")
            self._rx_buffer = bytearray(remainder)
            line = raw_line.decode("utf-8", errors="replace").strip("\r \t\x00")
            if line:
                self._process_line(line)

    def _process_line(self, line: str) -> None:
        if self._handshake_pending:
            if line == self.HANDSHAKE_PREFIX or line.startswith(self.HANDSHAKE_PREFIX + ","):
                self._handshake_pending = False
                self._handshake_timer.stop()
                self._connected = True
                self.connection_changed.emit(ConnectionState.CONNECTED)
                self.status_message.emit(f"Dispositivo identificado: {line}")
                return
            if line.startswith("ERROR"):
                self.error_occurred.emit(
                    f"El dispositivo rechazó el handshake: {line}"
                )
                self.disconnect_from_port()
                return

        fields = [field.strip() for field in line.split(",")]

        if not fields or not fields[0]:
            return

        command = fields[0].upper()

        # ----------------------------------
        # 1. TELEMETRÍA
        # ----------------------------------
        if command == "DATA":
            if len(fields) != 6:
                self.status_message.emit(
                    f"Trama DATA ignorada: se esperaban 5 valores "
                    f"y llegaron {len(fields) - 1}."
                )
                return

            try:
                elapsed_s = float(fields[1])
                reference_deg = float(fields[2])
                position_deg = float(fields[3])
                control_output = float(fields[4])
                error_deg = float(fields[5])

            except ValueError:
                self.status_message.emit(
                    f"Trama DATA ignorada por formato inválido: {line}"
                )
                return

            values = (
                elapsed_s,
                reference_deg,
                position_deg,
                control_output,
                error_deg,
            )

            if not all(math.isfinite(value) for value in values):
                self.status_message.emit(
                    f"Trama DATA ignorada por contener valores no finitos: {line}"
                )
                return

            self.telemetry_received.emit(
                elapsed_s,
                reference_deg,
                position_deg,
                control_output,
            )
            return


        # ----------------------------------
        # 2. ESTADOS DEL MICROCONTROLADOR
        # ----------------------------------
        if command == "STATE":

            if len(fields) != 2:
                self.status_message.emit(
                    f"Trama STATE inválida: {line}"
                )
                return

            remote_state = fields[1].upper()

            valid_states = {
                "IDLE",
                "EXECUTING",
                "COMPLETED",
                "STOPPED",
                "FAULT",
            }

            if remote_state not in valid_states:
                self.status_message.emit(
                    f"Estado desconocido recibido: {remote_state}"
                )
                return

            # El estado recibido confirma la situación actual.
            self._pending_operation = None
            self._status_request_pending = False

            # STOP solamente se considera confirmado cuando
            # el dispositivo informa que ya no está ejecutando.
            if self._stop_pending and remote_state in {
                "IDLE",
                "STOPPED",
                "COMPLETED",
                "FAULT",
            }:
                self._stop_pending = False

            self.state_received.emit(remote_state)
            return


        # ----------------------------------
        # 3. CONFIRMACIONES
        # ----------------------------------
        if command == "ACK":

            if len(fields) < 2:
                self.status_message.emit(
                    f"Confirmación ACK inválida: {line}"
                )
                return

            operation = fields[1].upper()

            if operation == "STOP" and self._stop_pending:
                self.status_message.emit(
                    "STOP aceptado; esperando confirmación de detención."
                )
            else:
                self.status_message.emit(
                    f"Solicitud aceptada: {operation}"
                )

            return


        # ----------------------------------
        # 4. ERRORES Y RECHAZOS
        # ----------------------------------
        if command in {"ERROR", "ERR"}:

            # Formato recomendado:
            # ERROR,MOVE,OUT_OF_RANGE

            if len(fields) >= 3:

                operation = fields[1].upper()
                reason = ",".join(fields[2:])

                if (
                    operation in {"MOVE", "HOME"}
                    and self._pending_operation == operation
                ):

                    self._pending_operation = None

                    self.request_rejected.emit(
                        f"{operation}: {reason}"
                    )

                elif operation == "STOP" and self._stop_pending:

                    self._stop_pending = False

                    self.error_occurred.emit(
                        f"El ESP32 rechazó STOP: {reason}"
                    )

                    # Consultamos el estado real porque no sabemos
                    # si el movimiento continúa ejecutándose.
                    self.request_status()

                elif operation == "STATUS":

                    self._status_request_pending = False

                    self.error_occurred.emit(
                        f"No se pudo consultar STATUS: {reason}"
                    )

                else:

                    self.error_occurred.emit(
                        f"Error del microcontrolador: {line}"
                    )

                return

            # Compatibilidad con el formato anterior:
            # ERROR,OUT_OF_RANGE

            if self._pending_operation in {"MOVE", "HOME"}:

                operation = self._pending_operation
                self._pending_operation = None

                self.request_rejected.emit(
                    f"{operation}: {fields[1]}"
                )

                return

            self.error_occurred.emit(
                f"Error del microcontrolador: {line}"
            )

            return


        # ----------------------------------
        # 5. MENSAJE NO RECONOCIDO
        # ----------------------------------
        self.status_message.emit(
            f"Mensaje serial recibido: {line}"
        )

    @Slot()
    def _on_handshake_timeout(self) -> None:
        if self._handshake_pending:
            self._handshake_pending = False
            self.error_occurred.emit(
                "No se recibió una respuesta READY válida. Verifica el puerto, "
                "la velocidad y que el firmware implemente el handshake provisional."
            )
            self.disconnect_from_port()

    @Slot(QSerialPort.SerialPortError)
    def _on_serial_error(self, error: QSerialPort.SerialPortError) -> None:
        if error == QSerialPort.SerialPortError.NoError:
            return

        message = self._serial.errorString() or f"Error de comunicación serial: {error}"
        self.error_occurred.emit(message)
        if self._serial.isOpen() or self._handshake_pending or self._connected:
            self.disconnect_from_port()

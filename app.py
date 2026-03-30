"""
IMU Calibration Desktop Application
A PyQt5-based application for real-time IMU data visualization and calibration commands.
Extended with Device ID setting capability.
"""

import sys
import serial
import serial.tools.list_ports
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGroupBox, QLabel, QComboBox, QPushButton, QTextEdit, QGridLayout,
    QFrame, QSizePolicy, QSpinBox
)
from PyQt5.QtCore import QThread, pyqtSignal, QMutex, Qt
from PyQt5.QtGui import QFont, QTextCursor


class SerialHandler(QThread):
    """
    Thread for handling serial communication.
    Emits signals for parsed data and raw messages.
    """
    # Signal for parsed IMU data: (roll, pitch, x_accel, y_accel, z_accel)
    data_received = pyqtSignal(float, float, float, float, float)
    # Signal for raw messages that couldn't be parsed
    raw_message_received = pyqtSignal(str)
    # Signal for connection status changes
    connection_status_changed = pyqtSignal(bool, str)
    # Signal for errors
    error_occurred = pyqtSignal(str)

    # Calibration command bytes
    COMMANDS = {
        'X+': 0x01,
        'X-': 0x02,
        'Y+': 0x03,
        'Y-': 0x04,
        'Z+': 0x05,
        'Z-': 0x06,
        'Calibrate': 0x07,
        'End': 0x08
    }
    
    # Device ID command byte
    CMD_SET_DEVICE_ID = 0x09
    
    # Device ID valid range
    DEVICE_ID_MIN = 1
    DEVICE_ID_MAX = 254

    def __init__(self):
        super().__init__()
        self.serial_port = None
        self.running = False
        self.mutex = QMutex()
        self.port_name = ""
        self.baud_rate = 115200

    def connect_port(self, port_name: str) -> bool:
        """
        Connect to the specified COM port.
        
        Args:
            port_name: Name of the COM port to connect to
            
        Returns:
            True if connection successful, False otherwise
        """
        self.mutex.lock()
        try:
            if self.serial_port and self.serial_port.is_open:
                self.serial_port.close()
            
            self.serial_port = serial.Serial(
                port=port_name,
                baudrate=self.baud_rate,
                timeout=0.1,
                write_timeout=1.0
            )
            self.port_name = port_name
            self.connection_status_changed.emit(True, f"Connected to {port_name}")
            return True
        except serial.SerialException as e:
            self.error_occurred.emit(f"Connection failed: {str(e)}")
            self.connection_status_changed.emit(False, "Disconnected")
            return False
        finally:
            self.mutex.unlock()

    def disconnect_port(self):
        """Disconnect from the current serial port."""
        self.mutex.lock()
        try:
            if self.serial_port and self.serial_port.is_open:
                self.serial_port.close()
            self.serial_port = None
            self.connection_status_changed.emit(False, "Disconnected")
        except Exception as e:
            self.error_occurred.emit(f"Disconnect error: {str(e)}")
        finally:
            self.mutex.unlock()

    def send_command(self, command_name: str) -> bool:
        """
        Send a calibration command over serial.
        
        Args:
            command_name: Name of the command to send
            
        Returns:
            True if command sent successfully, False otherwise
        """
        if command_name not in self.COMMANDS:
            self.error_occurred.emit(f"Unknown command: {command_name}")
            return False
        
        self.mutex.lock()
        try:
            if self.serial_port and self.serial_port.is_open:
                command_byte = bytes([self.COMMANDS[command_name]])
                self.serial_port.write(command_byte)
                return True
            else:
                self.error_occurred.emit("Serial port not connected")
                return False
        except serial.SerialException as e:
            self.error_occurred.emit(f"Send error: {str(e)}")
            self.connection_status_changed.emit(False, "Disconnected")
            return False
        finally:
            self.mutex.unlock()

    def send_device_id(self, device_id: int) -> bool:
        """
        Send device ID command over serial.
        
        Sends command byte 0x09 followed by the device ID byte.
        
        Args:
            device_id: Device ID value (1-254)
            
        Returns:
            True if command sent successfully, False otherwise
        """
        # Validate device ID range
        if not (self.DEVICE_ID_MIN <= device_id <= self.DEVICE_ID_MAX):
            self.error_occurred.emit(
                f"Invalid Device ID: {device_id}. Must be between "
                f"{self.DEVICE_ID_MIN} and {self.DEVICE_ID_MAX}"
            )
            return False
        
        self.mutex.lock()
        try:
            if self.serial_port and self.serial_port.is_open:
                # Send command byte followed by device ID byte
                data = bytes([self.CMD_SET_DEVICE_ID, device_id])
                self.serial_port.write(data)
                return True
            else:
                self.error_occurred.emit("Serial port not connected")
                return False
        except serial.SerialException as e:
            self.error_occurred.emit(f"Send error: {str(e)}")
            self.connection_status_changed.emit(False, "Disconnected")
            return False
        finally:
            self.mutex.unlock()

    def parse_data(self, line: str) -> tuple:
        """
        Parse a line of IMU data.
        
        Expected format: roll,pitch,x,y,z
        
        Args:
            line: Raw line from serial
            
        Returns:
            Tuple of (success, data) where data is (roll, pitch, x, y, z) or None
        """
        try:
            parts = line.strip().split(',')
            if len(parts) != 5:
                return False, None
            
            values = [float(p.strip()) for p in parts]
            return True, tuple(values)
        except (ValueError, AttributeError):
            return False, None

    def run(self):
        """Main thread loop for reading serial data."""
        self.running = True
        buffer = ""
        
        while self.running:
            self.mutex.lock()
            port_open = self.serial_port and self.serial_port.is_open
            self.mutex.unlock()
            
            if not port_open:
                self.msleep(100)
                continue
            
            try:
                self.mutex.lock()
                if self.serial_port and self.serial_port.in_waiting > 0:
                    data = self.serial_port.read(self.serial_port.in_waiting)
                    buffer += data.decode('utf-8', errors='ignore')
                self.mutex.unlock()
                
                # Process complete lines
                while '\n' in buffer:
                    line, buffer = buffer.split('\n', 1)
                    line = line.strip()
                    
                    if line:
                        success, values = self.parse_data(line)
                        if success:
                            self.data_received.emit(*values)
                        else:
                            self.raw_message_received.emit(line)
                
            except serial.SerialException as e:
                self.mutex.unlock()
                self.error_occurred.emit(f"Read error: {str(e)}")
                self.connection_status_changed.emit(False, "Disconnected")
                self.disconnect_port()
            except Exception as e:
                if self.mutex.tryLock():
                    self.mutex.unlock()
                self.error_occurred.emit(f"Error: {str(e)}")
            
            self.msleep(10)  # ~100 Hz polling rate for smooth 10 Hz display

    def stop(self):
        """Stop the serial reading thread."""
        self.running = False
        self.wait()
        self.disconnect_port()


class DataDisplay(QFrame):
    """Widget for displaying a single data value with label."""
    
    def __init__(self, label_text: str, unit: str = "", parent=None):
        super().__init__(parent)
        self.unit = unit
        self.setup_ui(label_text)
    
    def setup_ui(self, label_text: str):
        """Initialize the UI components."""
        self.setFrameStyle(QFrame.Box | QFrame.Raised)
        self.setLineWidth(2)
        self.setMinimumWidth(180)  # Ensure minimum width
        self.setMinimumHeight(90)  # Ensure minimum height
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        
        self.setStyleSheet("""
            QFrame {
                background-color: #2b2b2b;
                border: 2px solid #555;
                border-radius: 8px;
            }
        """)
        
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(5)
        
        # Label
        self.label = QLabel(label_text)
        self.label.setFont(QFont("Arial", 11, QFont.Bold))
        self.label.setStyleSheet("color: #aaa; border: none;")
        self.label.setAlignment(Qt.AlignCenter)
        layout.addWidget(self.label)
        
        # Value display - smaller font that fits better
        self.value_label = QLabel("---")
        self.value_label.setFont(QFont("Consolas", 18, QFont.Bold))
        self.value_label.setStyleSheet("color: #00ff88; border: none;")
        self.value_label.setAlignment(Qt.AlignCenter)
        self.value_label.setMinimumWidth(150)
        self.value_label.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        layout.addWidget(self.value_label)
    
    def set_value(self, value: float, decimals: int = 2):
        """Update the displayed value."""
        formatted = f"{value:.{decimals}f}"
        if self.unit:
            formatted += f" {self.unit}"
        self.value_label.setText(formatted)

class MainWindow(QMainWindow):
    """Main application window."""
    
    def __init__(self):
        super().__init__()
        self.serial_handler = SerialHandler()
        self.setup_ui()
        self.connect_signals()
        self.serial_handler.start()
        self.refresh_ports()
    
    def setup_ui(self):
        """Initialize the main UI."""
        self.setWindowTitle("IMU Calibration Tool")
        self.setMinimumSize(800, 750)
        self.setStyleSheet("""
            QMainWindow {
                background-color: #1e1e1e;
            }
            QGroupBox {
                font-weight: bold;
                font-size: 12px;
                color: #ddd;
                border: 2px solid #444;
                border-radius: 8px;
                margin-top: 12px;
                padding-top: 10px;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 5px;
            }
            QLabel {
                color: #ddd;
            }
            QPushButton {
                background-color: #0078d4;
                color: white;
                border: none;
                border-radius: 4px;
                padding: 8px 16px;
                font-weight: bold;
                min-width: 80px;
            }
            QPushButton:hover {
                background-color: #1084d8;
            }
            QPushButton:pressed {
                background-color: #006cbd;
            }
            QPushButton:disabled {
                background-color: #555;
                color: #888;
            }
            QComboBox {
                background-color: #333;
                color: #ddd;
                border: 1px solid #555;
                border-radius: 4px;
                padding: 5px;
                min-width: 150px;
            }
            QComboBox:drop-down {
                border: none;
            }
            QComboBox QAbstractItemView {
                background-color: #333;
                color: #ddd;
                selection-background-color: #0078d4;
            }
            QTextEdit {
                background-color: #1a1a1a;
                color: #00ff88;
                border: 1px solid #444;
                border-radius: 4px;
                font-family: Consolas;
                font-size: 11px;
            }
            QSpinBox {
                background-color: #333;
                color: #ddd;
                border: 1px solid #555;
                border-radius: 4px;
                padding: 5px;
                min-width: 80px;
                font-size: 14px;
            }
            QSpinBox:disabled {
                background-color: #2a2a2a;
                color: #666;
            }
        """)
        
        # Central widget
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)
        main_layout.setSpacing(15)
        main_layout.setContentsMargins(15, 15, 15, 15)
        
        # Connection section
        main_layout.addWidget(self.create_connection_section())
        
        # Data display section
        main_layout.addWidget(self.create_data_display_section())
        
        # Control buttons section
        main_layout.addWidget(self.create_control_section())
        
        # Device ID section (NEW)
        main_layout.addWidget(self.create_device_id_section())
        
        # Serial monitor section
        main_layout.addWidget(self.create_monitor_section())
    
    def create_connection_section(self) -> QGroupBox:
        """Create the serial connection section."""
        group = QGroupBox("Serial Connection")
        layout = QHBoxLayout(group)
        layout.setSpacing(10)
        
        # Port selection
        layout.addWidget(QLabel("COM Port:"))
        self.port_combo = QComboBox()
        self.port_combo.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        layout.addWidget(self.port_combo)
        
        # Refresh button
        self.refresh_btn = QPushButton("Refresh")
        self.refresh_btn.clicked.connect(self.refresh_ports)
        layout.addWidget(self.refresh_btn)
        
        # Connect button
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self.toggle_connection)
        layout.addWidget(self.connect_btn)
        
        # Status label
        self.status_label = QLabel("Disconnected")
        self.status_label.setStyleSheet("color: #ff6b6b; font-weight: bold;")
        self.status_label.setMinimumWidth(150)
        layout.addWidget(self.status_label)
        
        return group
    
    def create_data_display_section(self) -> QGroupBox:
        """Create the main data display section."""
        group = QGroupBox("IMU Data")
        layout = QGridLayout(group)
        layout.setSpacing(15)
        
        # Orientation displays
        self.roll_display = DataDisplay("Roll", "°")
        self.pitch_display = DataDisplay("Pitch", "°")
        
        # Acceleration displays
        self.x_accel_display = DataDisplay("X Acceleration", "G")
        self.y_accel_display = DataDisplay("Y Acceleration", "G")
        self.z_accel_display = DataDisplay("Z Acceleration", "G")
        
        # Layout: 2 rows
        layout.addWidget(self.roll_display, 0, 0)
        layout.addWidget(self.pitch_display, 0, 1)
        layout.addWidget(self.x_accel_display, 1, 0)
        layout.addWidget(self.y_accel_display, 1, 1)
        layout.addWidget(self.z_accel_display, 1, 2)
        
        return group
    
    def create_control_section(self) -> QGroupBox:
        """Create the calibration control buttons section."""
        group = QGroupBox("Calibration Commands")
        layout = QGridLayout(group)
        layout.setSpacing(10)
        
        # Command button definitions
        commands = [
            ("Get X+", 0, 0), ("Get X-", 0, 1),
            ("Get Y+", 0, 2), ("Get Y-", 0, 3),
            ("Get Z+", 1, 0), ("Get Z-", 1, 1),
            ("Calibrate", 1, 2), ("End", 1, 3)
        ]
        
        self.command_buttons = {}
        
        for name, row, col in commands:
            btn = QPushButton(name)
            btn.setMinimumHeight(40)
            
            # Special styling for Calibrate and End buttons
            if name == "Calibrate":
                btn.setStyleSheet("""
                    QPushButton {
                        background-color: #28a745;
                        color: white;
                        border: none;
                        border-radius: 4px;
                        padding: 8px 16px;
                        font-weight: bold;
                    }
                    QPushButton:hover { background-color: #34ce57; }
                    QPushButton:pressed { background-color: #1e7e34; }
                    QPushButton:disabled { background-color: #555; color: #888; }
                """)
            elif name == "End":
                btn.setStyleSheet("""
                    QPushButton {
                        background-color: #dc3545;
                        color: white;
                        border: none;
                        border-radius: 4px;
                        padding: 8px 16px;
                        font-weight: bold;
                    }
                    QPushButton:hover { background-color: #e4606d; }
                    QPushButton:pressed { background-color: #bd2130; }
                    QPushButton:disabled { background-color: #555; color: #888; }
                """)
            
            # Map button names to command names
            command_name = name.replace("Get ", "")
            btn.clicked.connect(lambda checked, cmd=command_name: self.send_command(cmd))
            btn.setEnabled(False)  # Disabled until connected
            
            self.command_buttons[name] = btn
            layout.addWidget(btn, row, col)
        
        return group
    
    def create_device_id_section(self) -> QGroupBox:
        """Create the device ID setting section."""
        group = QGroupBox("Device ID Configuration")
        layout = QHBoxLayout(group)
        layout.setSpacing(15)
        
        # Device ID label
        id_label = QLabel("Device ID:")
        id_label.setFont(QFont("Arial", 11))
        layout.addWidget(id_label)
        
        # Device ID spin box (1-254 range)
        self.device_id_spinbox = QSpinBox()
        self.device_id_spinbox.setMinimum(SerialHandler.DEVICE_ID_MIN)
        self.device_id_spinbox.setMaximum(SerialHandler.DEVICE_ID_MAX)
        self.device_id_spinbox.setValue(1)
        self.device_id_spinbox.setEnabled(False)  # Disabled until connected
        self.device_id_spinbox.setToolTip(
            f"Enter Device ID ({SerialHandler.DEVICE_ID_MIN}-{SerialHandler.DEVICE_ID_MAX})"
        )
        layout.addWidget(self.device_id_spinbox)
        
        # Range hint label
        range_label = QLabel(f"(Valid range: {SerialHandler.DEVICE_ID_MIN}-{SerialHandler.DEVICE_ID_MAX})")
        range_label.setStyleSheet("color: #888; font-size: 10px;")
        layout.addWidget(range_label)
        
        # Set Device ID button
        self.set_device_id_btn = QPushButton("Set Device ID")
        self.set_device_id_btn.setMinimumHeight(36)
        self.set_device_id_btn.setStyleSheet("""
            QPushButton {
                background-color: #6f42c1;
                color: white;
                border: none;
                border-radius: 4px;
                padding: 8px 20px;
                font-weight: bold;
            }
            QPushButton:hover { background-color: #7e55c7; }
            QPushButton:pressed { background-color: #5a32a3; }
            QPushButton:disabled { background-color: #555; color: #888; }
        """)
        self.set_device_id_btn.setEnabled(False)  # Disabled until connected
        self.set_device_id_btn.clicked.connect(self.send_device_id)
        layout.addWidget(self.set_device_id_btn)
        
        # Add stretch to push elements to the left
        layout.addStretch()
        
        return group
    
    def create_monitor_section(self) -> QGroupBox:
        """Create the serial monitor section."""
        group = QGroupBox("Serial Monitor (Unparsed Messages)")
        layout = QVBoxLayout(group)
        
        self.monitor_text = QTextEdit()
        self.monitor_text.setReadOnly(True)
        self.monitor_text.setMinimumHeight(120)
        self.monitor_text.setMaximumHeight(200)
        layout.addWidget(self.monitor_text)
        
        # Clear button
        clear_btn = QPushButton("Clear Monitor")
        clear_btn.setMaximumWidth(120)
        clear_btn.clicked.connect(self.monitor_text.clear)
        layout.addWidget(clear_btn)
        
        return group
    
    def connect_signals(self):
        """Connect all signals to their handlers."""
        self.serial_handler.data_received.connect(self.update_data_display)
        self.serial_handler.raw_message_received.connect(self.append_monitor_message)
        self.serial_handler.connection_status_changed.connect(self.update_connection_status)
        self.serial_handler.error_occurred.connect(self.show_error)
    
    def refresh_ports(self):
        """Refresh the list of available COM ports."""
        self.port_combo.clear()
        ports = serial.tools.list_ports.comports()
        for port in ports:
            self.port_combo.addItem(f"{port.device} - {port.description}", port.device)
        
        if not ports:
            self.port_combo.addItem("No ports available", "")
    
    def toggle_connection(self):
        """Toggle serial connection state."""
        if self.serial_handler.serial_port and self.serial_handler.serial_port.is_open:
            self.serial_handler.disconnect_port()
        else:
            port = self.port_combo.currentData()
            if port:
                self.serial_handler.connect_port(port)
            else:
                self.show_error("Please select a valid COM port")
    
    def update_connection_status(self, connected: bool, message: str):
        """Update UI based on connection status."""
        self.status_label.setText(message)
        
        if connected:
            self.status_label.setStyleSheet("color: #00ff88; font-weight: bold;")
            self.connect_btn.setText("Disconnect")
            self.port_combo.setEnabled(False)
            self.refresh_btn.setEnabled(False)
        else:
            self.status_label.setStyleSheet("color: #ff6b6b; font-weight: bold;")
            self.connect_btn.setText("Connect")
            self.port_combo.setEnabled(True)
            self.refresh_btn.setEnabled(True)
        
        # Enable/disable command buttons
        for btn in self.command_buttons.values():
            btn.setEnabled(connected)
        
        # Enable/disable device ID controls
        self.device_id_spinbox.setEnabled(connected)
        self.set_device_id_btn.setEnabled(connected)
    
    def update_data_display(self, roll: float, pitch: float, x: float, y: float, z: float):
        """Update the data display widgets with new values."""
        self.roll_display.set_value(roll, 2)
        self.pitch_display.set_value(pitch, 2)
        self.x_accel_display.set_value(x, 4)
        self.y_accel_display.set_value(y, 4)
        self.z_accel_display.set_value(z, 4)
    
    def append_monitor_message(self, message: str):
        """Append a message to the serial monitor."""
        self.monitor_text.append(message)
        # Auto-scroll to bottom
        cursor = self.monitor_text.textCursor()
        cursor.movePosition(QTextCursor.End)
        self.monitor_text.setTextCursor(cursor)
        
        # Limit buffer size (keep last 1000 lines)
        if self.monitor_text.document().blockCount() > 1000:
            cursor = self.monitor_text.textCursor()
            cursor.movePosition(QTextCursor.Start)
            cursor.movePosition(QTextCursor.Down, QTextCursor.KeepAnchor, 100)
            cursor.removeSelectedText()
    
    def send_command(self, command_name: str):
        """Send a calibration command."""
        if self.serial_handler.send_command(command_name):
            self.append_monitor_message(f">> Sent command: {command_name}")
    
    def send_device_id(self):
        """Send the device ID command with the entered value."""
        device_id = self.device_id_spinbox.value()
        
        if self.serial_handler.send_device_id(device_id):
            self.append_monitor_message(
                f">> Sent Set Device ID command: 0x09 + ID={device_id} (0x{device_id:02X})"
            )
    
    def show_error(self, message: str):
        """Display an error message in the monitor."""
        self.append_monitor_message(f"[ERROR] {message}")
    
    def closeEvent(self, event):
        """Handle application close."""
        self.serial_handler.stop()
        event.accept()


def main():
    """Application entry point."""
    app = QApplication(sys.argv)
    app.setStyle('Fusion')  # Use Fusion style for consistent look
    
    window = MainWindow()
    window.show()
    
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
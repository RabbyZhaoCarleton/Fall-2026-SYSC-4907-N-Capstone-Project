"""The serial connection to the ESP32."""

import threading

import serial

from . import protocol

BAUD = 460800   # SERIAL_BAUD in arduino/robot_firmware/config.h


class SerialLink:
    """Opens the port and sends / receives checked messages."""

    def __init__(self, port, baud=BAUD):
        self._lock = threading.Lock()       # commands come from several threads
        self._buffer = b''
        self.bad_lines = 0
        # Opening a serial port normally pulses DTR and RTS, which resets an ESP32
        # board. Switch both off *before* opening, so that restarting the bridge
        # doesn't restart the firmware.
        self._ser = serial.Serial()
        self._ser.port, self._ser.baudrate = port, baud
        self._ser.timeout, self._ser.write_timeout = 0.1, 0.2
        self._ser.dtr = self._ser.rts = False
        self._ser.open()

    def send(self, body):
        with self._lock:
            self._ser.write(protocol.frame(body))

    def receive(self):
        """Messages that have arrived, [(type, fields)]. Waits at most 0.1 s."""
        self._buffer += self._ser.read(self._ser.in_waiting or 1)
        *lines, self._buffer = self._buffer.split(b'\n')
        messages = []
        for line in lines:
            m = protocol.parse(line)
            if m:
                messages.append(m)
            elif line.strip():
                self.bad_lines += 1         # boot messages, or damaged on the way
        self._buffer = self._buffer[-512:]
        return messages

    def close(self):
        self._ser.close()

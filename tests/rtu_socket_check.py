"""Prueba RTU extremo a extremo con pyserial socket:// y pymodbus.

Dos conexiones serie virtuales quedan cruzadas por un puente TCP local. No se
escribe a ningún COM físico ni se requiere software adicional.
"""
from __future__ import annotations

import socket
import struct
import sys
import threading
from pathlib import Path

from pymodbus.client import ModbusSerialClient

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from server import RtuServer, plant


class SerialBridge:
    def __init__(self) -> None:
        self.listeners = []
        self.urls = []
        for _ in range(2):
            listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            listener.bind(("127.0.0.1", 0))
            listener.listen(1)
            self.listeners.append(listener)
            self.urls.append(f"socket://127.0.0.1:{listener.getsockname()[1]}")
        self.connections: list[socket.socket] = []
        self.threads: list[threading.Thread] = []
        self.accept_thread = threading.Thread(target=self._accept, daemon=True)

    def start(self) -> None:
        self.accept_thread.start()

    def _accept(self) -> None:
        for listener in self.listeners:
            conn, _ = listener.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.connections.append(conn)
            listener.close()
        for source, target in ((self.connections[0], self.connections[1]), (self.connections[1], self.connections[0])):
            thread = threading.Thread(target=self._pump, args=(source, target), daemon=True)
            thread.start()
            self.threads.append(thread)

    @staticmethod
    def _pump(source: socket.socket, target: socket.socket) -> None:
        try:
            while True:
                data = source.recv(1024)
                if not data:
                    break
                target.sendall(data)
        except OSError:
            pass

    def close(self) -> None:
        for conn in self.connections:
            try:
                conn.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            conn.close()
        for listener in self.listeners:
            try:
                listener.close()
            except OSError:
                pass


def words(value: float) -> list[int]:
    return list(struct.unpack(">HH", struct.pack(">f", value)))


def floating(registers: list[int]) -> float:
    return struct.unpack(">f", struct.pack(">HH", *registers))[0]


bridge = SerialBridge()
bridge.start()
rtu = RtuServer({"port": bridge.urls[0], "baudrate": 9600, "bytesize": 8, "parity": "N", "stopbits": 1})
client = ModbusSerialClient(port=bridge.urls[1], baudrate=9600, bytesize=8, parity="N", stopbits=1, timeout=2)
try:
    rtu.start()
    assert client.connect(), "El cliente serie virtual no pudo conectarse"
    constant = client.read_holding_registers(49012, count=2, slave=plant.unit_id)
    assert not constant.isError() and abs(floating(constant.registers) - 12345.0) < 0.001
    written = client.write_registers(20000, words(2222.0), slave=plant.unit_id)
    assert not written.isError()
    pressure = client.read_holding_registers(20000, count=2, slave=plant.unit_id)
    assert not pressure.isError() and abs(floating(pressure.registers) - 2222.0) < 0.01
    print("OK: RTU extremo a extremo con pyserial y pymodbus; FC03/FC16 y CRC válidos")
finally:
    client.close()
    rtu.stop()
    bridge.close()

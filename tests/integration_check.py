"""Verificación integral contra una instancia iniciada con --no-browser."""
from __future__ import annotations

import json
import struct
import sys
import urllib.error
import urllib.request
from pathlib import Path

from pymodbus.client import ModbusTcpClient

BASE = sys.argv[1] if len(sys.argv) > 1 else "http://127.0.0.1:7100"
ROOT = Path(__file__).resolve().parents[1]


def request(path: str, payload: dict | None = None) -> dict:
    data = None if payload is None else json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(
        BASE + path,
        data=data,
        headers={"Content-Type": "application/json"},
        method="GET" if data is None else "POST",
    )
    with urllib.request.urlopen(req, timeout=5) as response:
        return json.load(response)


def words(value: float) -> list[int]:
    return list(struct.unpack(">HH", struct.pack(">f", value)))


def floating(registers: list[int]) -> float:
    return struct.unpack(">f", struct.pack(">HH", *registers))[0]


initial = request("/api/state")
assert initial["modbus"]["mode"] == "rtu", initial["modbus"]
assert initial["modbus"]["serial"]["port"] == "COM6", initial["modbus"]
if initial["modbus"]["running"]:
    print("OK: arranque predeterminado RTU COM6 y apertura del puerto real")
else:
    assert initial["modbus"]["error"], "COM6 no está activo ni muestra un error"
    print("OK: arranque RTU COM6 con error de hardware controlado; la web sigue activa")

rtu = initial["modbus"]["serial"]
config = {"mode": "tcp", "unitId": initial["modbus"]["unitId"], "rtu": rtu}
tcp = request("/api/modbus", config)
assert tcp["modbus"]["running"] and tcp["modbus"]["mode"] == "tcp"
client = ModbusTcpClient(tcp["modbus"]["host"], port=tcp["modbus"]["port"], timeout=2)
assert client.connect(), "No se pudo conectar el cliente pymodbus"
try:
    constant = client.read_holding_registers(49012, count=2, slave=tcp["modbus"]["unitId"])
    assert not constant.isError() and abs(floating(constant.registers) - 12345.0) < 0.001
    written = client.write_registers(20000, words(2222.0), slave=tcp["modbus"]["unitId"])
    assert not written.isError()
    pressure = client.read_holding_registers(20000, count=2, slave=tcp["modbus"]["unitId"])
    assert not pressure.isError() and abs(floating(pressure.registers) - 2222.0) < 0.01
finally:
    client.close()
print("OK: cliente pymodbus TCP, FC03 y FC16, float 12345.0 y 2222.0")

invalid = dict(config)
invalid["unitId"] = 0
try:
    request("/api/modbus", invalid)
except urllib.error.HTTPError as err:
    assert err.code == 400
    error = json.load(err)
    assert "Device ID" in error["error"]
else:
    raise AssertionError("La API aceptó un Device ID inválido")
print("OK: validación de configuración y respuesta de error")

try:
    restored = request("/api/modbus", {"mode": "rtu", "unitId": 1, "rtu": rtu})
except urllib.error.HTTPError as err:
    assert err.code == 400
    failure = json.load(err)
    assert not failure["state"]["modbus"]["running"]
    assert failure["state"]["modbus"]["mode"] == "rtu"
    print("OK: regreso a RTU con puerto físico ausente informado sin cerrar la web")
else:
    assert restored["modbus"]["running"] and restored["modbus"]["mode"] == "rtu"
    saved = json.loads((ROOT / "modbus_config.json").read_text(encoding="utf-8"))
    assert saved["mode"] == "rtu" and saved["rtu"]["port"] == "COM6"
    print("OK: regreso a RTU COM6 y persistencia de la última configuración")
print("Verificación integral completada")

# -*- coding: utf-8 -*-
"""Simulador de sensores virtuales Modbus RTU/TCP del Emerson Wireless 1410S.

El mapa y el proceso son compartidos por ambos transportes:
  - Modbus RTU sobre puerto serie (pyserial + tramas/CRC de pymodbus).
  - Modbus TCP sobre Ethernet, con MBAP y el mismo PDU.

Reglas de mapa tomadas del manual 00809-0600-4410, rev. AD:
  - Registros 0-19999: booleanos, un holding por punto, valor 0 o 1 (no coils).
  - Registros 20000+: float IEEE-754 o enteros. Cada float ocupa dos registros.
  - Orden de float por defecto: el primer registro es la palabra alta.
    "Use swapped floating point format" invierte las dos palabras.
  - Un registro sin mapear responde 0.
  - El bloque 49001-49040 es el mapa predefinido SYSTEM_DIAG que el 1410S
    sigue publicando (la tabla numérica está en el manual del gateway Emerson;
    el manual de febrero 2026 confirma los mismos nombres).

Open ModScan, en esta PC:
  IP 127.0.0.1  puerto 502 (o 1502 si Windows no deja abrir el 502)
  Device ID 1
  FC03 Holding, address 20000, length 2  -> presión de cabeza, float
  FC03 address 49012, length 2            -> constante 12345.0
  Si ModScan numera desde 1, sumá 1 a la address.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import random
import socket
import struct
import sys
import threading
import time
import webbrowser
from copy import deepcopy
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import serial
from pymodbus.framer.rtu import FramerRTU
from serial.tools import list_ports

HOST = "127.0.0.1"
BIND_HOST = HOST
WEB_PORT = 8080
ROOT = Path(__file__).resolve().parent
CONFIG_PATH = ROOT / "modbus_config.json"
IGNORE = b""
DEFAULT_CONFIG = {
    "mode": "rtu",
    "unitId": 1,
    "rtu": {
        "port": "COM6",
        "baudrate": 9600,
        "bytesize": 8,
        "parity": "N",
        "stopbits": 1,
    },
}

# tag, param, model, group, reg, unit, value, lo, hi, noise, step, high, low
PROCESS = [
    ("WHP-3051", "PV", "Rosemount 3051S", "Pozo", 20000, "psi", 1850, 0, 5000, 4, 0.1, 2500, None),
    ("WHP-3051", "SV", "Rosemount 3051S", "Temperatura", 20002, "°C", 41, 0, 120, 0.08, 0.1, 85, None),
    ("CSG-3051", "PV", "Rosemount 3051S", "Pozo", 20004, "psi", 620, 0, 3000, 2, 0.1, 1200, None),
    ("TBG-3051", "PV", "Rosemount 3051S", "Pozo", 20006, "psi", 1720, 0, 5000, 3, 0.1, 2800, None),
    ("FLW-3051", "PV", "Rosemount 3051S", "Pozo", 20008, "psi", 240, 0, 1500, 1.5, 0.1, 600, None),
    ("ANL-3051", "PV", "Rosemount 3051S", "Pozo", 20010, "psi", 480, 0, 3000, 1.5, 0.1, 1000, None),
    ("SEP-3051", "PV", "Rosemount 3051S", "Pozo", 20012, "psi", 180, 0, 1500, 0.8, 0.1, 400, None),
    ("SEP-648", "PV", "Rosemount 648", "Temperatura", 20014, "°C", 55, 0, 180, 0.08, 0.1, 110, None),
    ("WHT-648", "PV", "Rosemount 648", "Temperatura", 20016, "°C", 68, 0, 180, 0.12, 0.1, 120, None),
    ("FLOW-SMV", "PV", "Rosemount 3051SMV", "Producción", 20018, "bbl/d", 1250, 0, 8000, 12, 1, None, None),
    ("FLOW-SMV", "SV", "Rosemount 3051SMV", "Producción", 20020, "Mscf/d", 980, 0, 20000, 8, 1, None, None),
    ("FLOW-SMV", "TV", "Rosemount 3051SMV", "Producción", 20022, "bbl/d", 310, 0, 4000, 4, 1, None, None),
    ("FLOW-SMV", "QV", "Rosemount 3051SMV", "Producción", 20024, "%", 6.5, 0, 100, 0.04, 0.1, 20, None),
    ("CHK-DVC", "PV", "Fisher DVC6200", "Producción", 20026, "%", 42, 0, 100, 0.05, 0.1, None, None),
    ("ESP-VFD", "PV", "Variador ESP", "Bomba ESP", 20028, "Hz", 52, 0, 70, 0.05, 0.1, None, None),
    ("ESP-VFD", "SV", "Variador ESP", "Bomba ESP", 20030, "A", 38, 0, 120, 0.15, 0.1, 70, None),
    ("ESP-PI", "PV", "Rosemount 3051S", "Bomba ESP", 20032, "psi", 940, 0, 4000, 3, 0.1, None, 200),
    ("ESP-9420", "PV", "AMS 9420", "Bomba ESP", 20034, "mm/s", 2.4, 0, 25, 0.04, 0.01, 7, None),
    ("TNK-3308", "PV", "Rosemount 3308", "Facilidades", 20036, "%", 47, 0, 100, 0, 0.1, 85, 15),
    ("H2S-928", "PV", "Rosemount 928", "Seguridad", 20038, "ppm", 1.2, 0, 100, 0.03, 0.1, 10, None),
    ("LEL-GAS", "PV", "WirelessHART LEL", "Seguridad", 20040, "% LEL", 0.4, 0, 100, 0.02, 0.1, 10, None),
    ("CALC", "WATERCUT", "Cálculo del gateway", "Calculado", 20042, "%", 19.9, 0, 100, 0, 0.1, None, None),
    ("CALC", "GOR", "Cálculo del gateway", "Calculado", 20044, "scf/bbl", 784, 0, 20000, 0, 1, None, None),
]

PARAM_NAME = {
    "PV": "Variable primaria",
    "SV": "Variable secundaria",
    "TV": "Variable terciaria",
    "QV": "Variable cuaternaria",
    "ONLINE": "En red",
    "PV_HEALTHY": "PV sana",
    "SV_HEALTHY": "SV sana",
    "TV_HEALTHY": "TV sana",
    "QV_HEALTHY": "QV sana",
    "RELIABILITY": "Confiabilidad de radio",
    "WATERCUT": "Corte de agua",
    "GOR": "Relación gas-petróleo",
}

POINT_NAME = {
    ("WHP-3051", "PV"): "Presión cabeza de pozo",
    ("WHP-3051", "SV"): "Temperatura del sensor de cabeza",
    ("CSG-3051", "PV"): "Presión de casing",
    ("TBG-3051", "PV"): "Presión de tubing",
    ("FLW-3051", "PV"): "Presión de línea",
    ("ANL-3051", "PV"): "Presión anular",
    ("SEP-3051", "PV"): "Presión del separador",
    ("SEP-648", "PV"): "Temperatura del separador",
    ("WHT-648", "PV"): "Temperatura de cabeza",
    ("FLOW-SMV", "PV"): "Caudal de petróleo",
    ("FLOW-SMV", "SV"): "Caudal de gas",
    ("FLOW-SMV", "TV"): "Caudal de agua",
    ("FLOW-SMV", "QV"): "Agua y sedimentos (BS&W)",
    ("CHK-DVC", "PV"): "Apertura de choke",
    ("ESP-VFD", "PV"): "Frecuencia ESP",
    ("ESP-VFD", "SV"): "Corriente del motor",
    ("ESP-PI", "PV"): "Presión de intake",
    ("ESP-9420", "PV"): "Vibración del motor",
    ("TNK-3308", "PV"): "Nivel de tanque",
    ("H2S-928", "PV"): "H2S en cabeza",
    ("LEL-GAS", "PV"): "Gas combustible",
    ("CALC", "WATERCUT"): "Corte de agua",
    ("CALC", "GOR"): "GOR",
    ("ESD-702", "PV"): "Parada de emergencia (ESD)",
    ("WELL-702", "PV"): "Válvula de pozo abierta",
    ("ESP-702", "PV"): "Bomba ESP en marcha",
}

COMMANDS = [
    ("ESD-702", "Rosemount 702", 0),
    ("WELL-702", "Rosemount 702", 1),
    ("ESP-702", "Rosemount 702", 1),
]


def stamp() -> str:
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]


def float_to_words(value: float, swap: bool) -> tuple[int, int]:
    hi, lo = struct.unpack(">HH", struct.pack(">f", float(value)))
    return (lo, hi) if swap else (hi, lo)


def words_to_float(first: int, second: int, swap: bool) -> float:
    hi, lo = (second, first) if swap else (first, second)
    return struct.unpack(">f", struct.pack(">HH", hi & 0xFFFF, lo & 0xFFFF))[0]


def u16_from_signed(value: int) -> int:
    value = int(value)
    if value < 0:
        value += 0x10000
    return value & 0xFFFF


class Point:
    def __init__(self, **kw) -> None:
        self.tag = kw["tag"]
        self.param = kw["param"]
        self.model = kw.get("model", "")
        self.group = kw.get("group", "")
        self.reg = int(kw["reg"])
        self.dtype = kw["dtype"]
        self.kind = kw["kind"]
        essential = (self.tag, self.param) in {("WHP-3051", "PV"), ("WHT-648", "PV")}
        self.connected = bool(kw.get("connected", self.kind not in ("process", "calc") or essential))
        self.unit = kw.get("unit", "")
        self.value = kw.get("value", 0)
        self.min = kw.get("min", 0)
        self.max = kw.get("max", 1)
        self.noise = kw.get("noise", 0)
        self.step = kw.get("step", 0.1)
        self.high = kw.get("high")
        self.low = kw.get("low")
        self.writable = kw.get("writable", False)
        self.note = kw.get("note", "")
        self.setpoint = float(self.value) if self.dtype != "bool" else float(bool(self.value))
        self.hold_until = 0.0
        self.width = 2 if self.dtype in ("float", "i32", "u32") else 1

    @property
    def hart(self) -> str:
        return f"{self.tag}.{self.param}"

    @property
    def label(self) -> str:
        return POINT_NAME.get((self.tag, self.param), f"{self.tag} {PARAM_NAME.get(self.param, self.param)}")


def build_points() -> list[Point]:
    points: list[Point] = []
    seen: set[str] = set()
    bool_reg = 0
    rel_reg = 20200

    def add_health(tag: str, model: str, params: list[str]) -> None:
        nonlocal bool_reg, rel_reg
        points.append(Point(
            tag=tag, param="ONLINE", model=model, group="Red WirelessHART",
            reg=bool_reg, dtype="bool", kind="health", value=1, writable=True,
        ))
        bool_reg += 1
        for param in params:
            points.append(Point(
                tag=tag, param=f"{param}_HEALTHY", model=model, group="Red WirelessHART",
                reg=bool_reg, dtype="bool", kind="health", value=1, writable=True,
            ))
            bool_reg += 1
        points.append(Point(
            tag=tag, param="RELIABILITY", model=model, group="Red WirelessHART",
            reg=rel_reg, dtype="float", kind="health", unit="%", value=98.5,
            min=0, max=100, noise=0.25, step=0.1, writable=True,
        ))
        rel_reg += 2

    for spec in PROCESS:
        tag, param, model, group, reg, unit, value, lo, hi, noise, step, high, low = spec
        kind = "calc" if tag == "CALC" else "process"
        if tag not in seen and kind == "process":
            params = [row[1] for row in PROCESS if row[0] == tag and row[0] != "CALC"]
            add_health(tag, model, params)
            seen.add(tag)
        points.append(Point(
            tag=tag, param=param, model=model, group=group, reg=reg, dtype="float",
            kind=kind, unit=unit, value=value, min=lo, max=hi, noise=noise, step=step,
            high=high, low=low, writable=kind == "process",
        ))

    for tag, model, initial in COMMANDS:
        points.append(Point(
            tag=tag, param="PV", model=model, group="Discretos 702", reg=bool_reg,
            dtype="bool", kind="command", value=initial, writable=True,
        ))
        bool_reg += 1
        add_health(tag, model, [])

    diag = [
        ("YEAR", 49001, "u16", "año"),
        ("MONTH", 49002, "u16", "mes"),
        ("DAY", 49003, "u16", "día"),
        ("HOUR", 49004, "u16", "hora"),
        ("MINUTE", 49005, "u16", "minuto"),
        ("SECOND", 49006, "u16", "segundo"),
        ("MESSAGES_RX", 49007, "u16", "mensajes recibidos"),
        ("MESSAGES_CORRUPT", 49008, "u16", "mensajes corruptos"),
        ("MESSAGES_EXCEPTION", 49009, "u16", "respuestas con excepción"),
        ("MESSAGES_TX", 49010, "u16", "mensajes enviados"),
        ("MESSAGES_IGNORED", 49011, "u16", "mensajes ignorados"),
        ("CONST_FLOAT", 49012, "float", "constante 12345.0"),
        ("HART_DEVICES", 49014, "u16", "equipos WirelessHART"),
        ("ADDITIONAL_STATUS_0", 49015, "u16", "bit0 ESD, bit1 alarma, bit2 produciendo"),
        ("UNREACHABLE", 49028, "u16", "equipos fuera de red"),
        ("UPTIME", 49029, "u32", "segundos encendido"),
        ("TEST_BOOLEAN", 49031, "bool", "patrón bool = 1"),
        ("TEST_BYTE", 49032, "u16", "patrón 127"),
        ("TEST_UNSIGNED_BYTE", 49033, "u16", "patrón 255"),
        ("TEST_SHORT", 49034, "i16", "patrón -12345"),
        ("TEST_UNSIGNED_SHORT", 49035, "u16", "patrón 54321"),
        ("TEST_INT", 49036, "i32", "patrón 123456"),
        ("TEST_UNSIGNED_INT", 49038, "u32", "patrón 0x12345678"),
        ("TEST_FLOAT", 49040, "float", "float de prueba 12345.0"),
    ]
    for name, reg, dtype, note in diag:
        points.append(Point(
            tag="SYSTEM_DIAG", param=name, model="1410S", group="Diagnóstico",
            reg=reg, dtype=dtype, kind="diag", note=note, writable=False, value=0,
        ))
    for idx in range(1, 13):
        points.append(Point(
            tag="SYSTEM_DIAG", param=f"ADDITIONAL_STATUS_{idx}", model="1410S",
            group="Diagnóstico", reg=49015 + idx, dtype="u16", kind="diag",
            note="reservado en 0", writable=False, value=0,
        ))
    return points


class Plant:
    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.points = build_points()
        self.by_key = {(p.tag, p.param): p for p in self.points}
        self.auto = True
        self.swap_float = False
        self.error_as_nan = False
        self.modbus_mode = "rtu"
        self.modbus_running = False
        self.modbus_error = "Transporte no iniciado"
        self.modbus_port: int | None = None
        self.unit_id = 1
        self.serial_config = deepcopy(DEFAULT_CONFIG["rtu"])
        self.serial_ports: list[str] = []
        self.overlay: dict[int, int] = {}
        self.word_cache: dict[int, list[int]] = {}
        self.logs: list[dict] = []
        self.log_seq = 0
        self.last_request: float | None = None
        self.started = time.time()
        self.rx = 0
        self.tx = 0
        self.exc = 0
        self.corrupt = 0
        self.ignored = 0
        self._defaults = [(p.tag, p.param, p.value, p.setpoint, p.connected) for p in self.points]

    def point(self, tag: str, param: str) -> Point:
        return self.by_key[(tag, param)]

    def point_at(self, addr: int) -> Point | None:
        for item in self.points:
            if item.reg <= addr < item.reg + item.width:
                return item
        return None

    def active_tags(self) -> set[str]:
        return {p.tag for p in self.points if p.kind in ("process", "calc") and p.connected}

    def is_published(self, item: Point) -> bool:
        if item.kind in ("process", "calc"):
            return item.connected
        if item.kind == "health":
            return item.tag in self.active_tags()
        return True

    def set_connected(self, item: Point, connected: bool) -> None:
        if item.kind not in ("process", "calc"):
            raise ValueError("Solo los sensores se pueden conectar o desconectar")
        item.connected = connected
        item.hold_until = time.monotonic() + 2.0
        self.word_cache.pop(item.reg, None)
        online = self.by_key.get((item.tag, "ONLINE"))
        if online is not None:
            online.value = 1 if connected else 0
            online.hold_until = 0.0
        self.refresh_health()

    def reset(self) -> None:
        with self.lock:
            for tag, param, value, setpoint, connected in self._defaults:
                item = self.point(tag, param)
                item.value = value
                item.setpoint = setpoint
                item.connected = connected
                item.hold_until = 0.0
            self.overlay.clear()
            self.word_cache.clear()
            self.refresh_health()

    def is_alarm(self, item: Point) -> bool:
        if item.high is not None and float(item.value) >= item.high:
            return True
        if item.low is not None and float(item.value) <= item.low:
            return True
        return False

    def bad_comm(self, item: Point) -> bool:
        if not item.connected:
            return True
        online = self.by_key.get((item.tag, "ONLINE"))
        if online is not None and not online.value:
            return True
        return self.is_alarm(item)

    def producing(self) -> bool:
        return bool(self.point("ESP-702", "PV").value) and bool(self.point("WELL-702", "PV").value) and not bool(self.point("ESD-702", "PV").value)

    def any_alarm(self) -> bool:
        return any(self.is_alarm(item) for item in self.points if item.kind == "process" and item.connected)

    def refresh_health(self) -> None:
        grouped: dict[str, list[Point]] = {}
        for item in self.points:
            if item.kind == "process" and item.connected:
                grouped.setdefault(item.tag, []).append(item)
        for tag, variables in grouped.items():
            online = self.by_key.get((tag, "ONLINE"))
            online_ok = True if online is None else bool(online.value)
            for var in variables:
                healthy = self.by_key.get((tag, f"{var.param}_HEALTHY"))
                if healthy is None or time.monotonic() < healthy.hold_until:
                    continue
                healthy.value = 1 if online_ok and not self.is_alarm(var) else 0
            rel = self.by_key.get((tag, "RELIABILITY"))
            if rel is None or time.monotonic() < rel.hold_until:
                continue
            target = 99.0
            if not online_ok or any(self.is_alarm(var) for var in variables):
                target = 42.0
            rel.value += (target - float(rel.value)) * 0.2
            rel.value += random.uniform(-rel.noise, rel.noise)
            rel.value = max(0.0, min(100.0, float(rel.value)))
            self.word_cache.pop(rel.reg, None)

    def refresh_diag(self) -> None:
        now = datetime.now()
        values = {
            "YEAR": now.year,
            "MONTH": now.month,
            "DAY": now.day,
            "HOUR": now.hour,
            "MINUTE": now.minute,
            "SECOND": now.second,
            "MESSAGES_RX": self.rx & 0xFFFF,
            "MESSAGES_CORRUPT": self.corrupt & 0xFFFF,
            "MESSAGES_EXCEPTION": self.exc & 0xFFFF,
            "MESSAGES_TX": self.tx & 0xFFFF,
            "MESSAGES_IGNORED": self.ignored & 0xFFFF,
            "CONST_FLOAT": 12345.0,
            "HART_DEVICES": len(self.active_tags() | {p.tag for p in self.points if p.kind == "command"}),
            "UNREACHABLE": sum(1 for p in self.points if p.param == "ONLINE" and p.tag in self.active_tags() and not p.value),
            "UPTIME": int(time.time() - self.started) & 0xFFFFFFFF,
            "TEST_BOOLEAN": 1,
            "TEST_BYTE": 127,
            "TEST_UNSIGNED_BYTE": 255,
            "TEST_SHORT": -12345,
            "TEST_UNSIGNED_SHORT": 54321,
            "TEST_INT": 123456,
            "TEST_UNSIGNED_INT": 0x12345678,
            "TEST_FLOAT": 12345.0,
        }
        status = 0
        if self.point("ESD-702", "PV").value:
            status |= 1
        if self.any_alarm():
            status |= 2
        if self.producing():
            status |= 4
        values["ADDITIONAL_STATUS_0"] = status
        for item in self.points:
            if item.kind != "diag":
                continue
            if item.param in values:
                item.value = values[item.param]

    def encode_words(self, item: Point) -> list[int]:
        if item.dtype == "float":
            value = float(item.value)
            if self.error_as_nan and item.kind == "process" and self.bad_comm(item):
                value = float("nan")
            return list(float_to_words(value, self.swap_float))
        if item.dtype == "bool":
            return [1 if item.value else 0]
        if item.dtype == "i16":
            return [u16_from_signed(int(item.value))]
        if item.dtype == "u16":
            return [int(item.value) & 0xFFFF]
        raw = int(item.value) & 0xFFFFFFFF
        return [(raw >> 16) & 0xFFFF, raw & 0xFFFF]

    def current_words(self, item: Point) -> list[int]:
        cached = self.word_cache.get(item.reg)
        if cached and len(cached) == item.width:
            return list(cached)
        return self.encode_words(item)

    def image(self) -> dict[int, int]:
        self.refresh_health()
        self.refresh_diag()
        regs = dict(self.overlay)
        for item in self.points:
            if not self.is_published(item):
                for offset in range(item.width):
                    regs.pop(item.reg + offset, None)
                continue
            words = self.current_words(item)
            for offset, word in enumerate(words):
                regs[item.reg + offset] = word & 0xFFFF
        return regs

    def read_regs(self, start: int, qty: int) -> list[int] | None:
        if qty < 1 or start < 0 or start + qty > 65536:
            return None
        img = self.image()
        return [img.get(start + i, 0) for i in range(qty)]

    def set_engineering(self, item: Point, value: float, hold_s: float = 4.0) -> None:
        if item.dtype == "bool":
            item.value = 1 if value else 0
        else:
            value = max(float(item.min), min(float(item.max), float(value)))
            item.value = value
            item.setpoint = value
        item.hold_until = time.monotonic() + hold_s
        self.word_cache.pop(item.reg, None)
        if item.tag == "ESD-702" and item.param == "PV" and item.value:
            pump = self.point("ESP-702", "PV")
            pump.value = 0
            pump.hold_until = time.monotonic() + hold_s
        self.refresh_health()

    def write_word(self, addr: int, word: int) -> str:
        word &= 0xFFFF
        item = self.point_at(addr)
        if item is None:
            self.overlay[addr] = word
            return f"sin mapear {addr}"
        if item.kind == "diag":
            return f"{item.hart} solo lectura"
        if not self.is_published(item):
            return f"{item.hart} desconectado; escritura ignorada"
        if item.dtype == "bool":
            self.set_engineering(item, 1 if word else 0)
            return item.hart
        if item.dtype == "float":
            words = self.current_words(item)
            words[addr - item.reg] = word
            self.word_cache[item.reg] = words
            decoded = words_to_float(words[0], words[1], self.swap_float)
            if not math.isnan(decoded):
                item.value = decoded
                item.setpoint = decoded
            item.hold_until = time.monotonic() + 4.0
            self.refresh_health()
            return item.hart
        self.overlay[addr] = word
        return f"sin mapear {addr}"

    def tick(self) -> None:
        with self.lock:
            if self.auto:
                self._simulate()
            self.refresh_health()

    def _nudge(self, item: Point, toward: float | None = None, decay_to_zero: bool = False) -> None:
        if time.monotonic() < item.hold_until:
            return
        if decay_to_zero:
            item.value = float(item.value) + (0.0 - float(item.value)) * 0.35
            if item.value < 0.05:
                item.value = 0.0
        else:
            target = item.setpoint if toward is None else toward
            item.value = float(item.value) + (target - float(item.value)) * 0.18
            if item.noise:
                item.value = float(item.value) + random.uniform(-item.noise, item.noise)
        item.value = max(float(item.min), min(float(item.max), float(item.value)))
        self.word_cache.pop(item.reg, None)

    def _simulate(self) -> None:
        producing = self.producing()
        oil = self.point("FLOW-SMV", "PV")
        gas = self.point("FLOW-SMV", "SV")
        water = self.point("FLOW-SMV", "TV")
        for item in (oil, gas, water, self.point("ESP-VFD", "PV"), self.point("ESP-VFD", "SV")):
            self._nudge(item, decay_to_zero=not producing)
        tank = self.point("TNK-3308", "PV")
        if time.monotonic() >= tank.hold_until:
            delta = -0.015
            if producing:
                delta += (float(oil.value) + float(water.value)) / 22000.0
            tank.value = max(0.0, min(100.0, float(tank.value) + delta))
            self.word_cache.pop(tank.reg, None)
        if producing and time.monotonic() >= oil.hold_until:
            choke = float(self.point("CHK-DVC", "PV").value) / 100.0
            whp = float(self.point("WHP-3051", "PV").value)
            desired = max(0.0, choke * (whp / 1800.0) * 1400.0)
            oil.setpoint += (desired - float(oil.setpoint)) * 0.02
            if time.monotonic() >= gas.hold_until:
                gas.setpoint += (float(oil.value) * 0.78 - float(gas.setpoint)) * 0.02
            if time.monotonic() >= water.hold_until:
                water.setpoint += (float(oil.value) * 0.25 - float(water.setpoint)) * 0.02
        for item in self.points:
            if item.kind != "process" or item.tag == "CALC":
                continue
            if item.hart in ("FLOW-SMV.PV", "FLOW-SMV.SV", "FLOW-SMV.TV", "TNK-3308.PV", "ESP-VFD.PV", "ESP-VFD.SV"):
                continue
            self._nudge(item)
        if time.monotonic() >= self.point("CALC", "WATERCUT").hold_until:
            liquid = float(oil.value) + float(water.value)
            cut = (float(water.value) / liquid * 100.0) if liquid > 1 else 0.0
            gor = (float(gas.value) * 1000.0 / float(oil.value)) if float(oil.value) > 1 else 0.0
            self.point("CALC", "WATERCUT").value = cut
            self.point("CALC", "GOR").value = gor
            self.word_cache.pop(20042, None)
            self.word_cache.pop(20044, None)

    def log(self, text: str) -> None:
        with self.lock:
            self.log_seq += 1
            self.logs.append({"id": self.log_seq, "t": stamp(), "text": text})
            if len(self.logs) > 500:
                del self.logs[:200]
            self.last_request = time.monotonic()

    def logs_since(self, since: int) -> list[dict]:
        with self.lock:
            if not self.logs:
                return []
            if since <= 0 or since < self.logs[0]["id"] - 1:
                return list(self.logs[-250:])
            return [entry for entry in self.logs if entry["id"] > since]

    def _export(self, item: Point) -> dict:
        published = self.is_published(item)
        words = self.current_words(item) if published else [0] * item.width
        value = item.value
        if item.dtype == "bool":
            shown = bool(value)
        elif item.dtype == "float":
            shown = None if isinstance(value, float) and math.isnan(value) else round(float(value), 3)
        else:
            shown = int(value)
        return {
            "tag": item.tag,
            "param": item.param,
            "hart": item.hart,
            "label": item.label,
            "model": item.model,
            "group": item.group,
            "reg": item.reg,
            "width": item.width,
            "dtype": item.dtype,
            "kind": item.kind,
            "connected": item.connected,
            "published": published,
            "unit": item.unit,
            "value": shown,
            "min": item.min,
            "max": item.max,
            "step": item.step,
            "high": item.high,
            "low": item.low,
            "writable": item.writable,
            "note": item.note,
            "words": words,
            "alarm": self.is_alarm(item) if item.kind == "process" else False,
            "modbusNan": bool(self.error_as_nan and item.kind == "process" and self.bad_comm(item)),
        }

    def snapshot(self) -> dict:
        with self.lock:
            self.refresh_health()
            self.refresh_diag()
            age = None
            if self.last_request is not None:
                age = int((time.monotonic() - self.last_request) * 1000)
            oil = float(self.point("FLOW-SMV", "PV").value)
            water = float(self.point("FLOW-SMV", "TV").value)
            gas = float(self.point("FLOW-SMV", "SV").value)
            liquid = oil + water
            whp = self.point("WHP-3051", "PV")
            words = self.current_words(whp)
            return {
                "gateway": "Emerson Wireless 1410S",
                "antenna": "781S",
                "manual": "00809-0600-4410 Rev AD (febrero 2026)",
                "modbus": {
                    "mode": self.modbus_mode,
                    "running": self.modbus_running,
                    "error": self.modbus_error,
                    "host": HOST,
                    "port": self.modbus_port,
                    "unitId": self.unit_id,
                    "serial": dict(self.serial_config),
                    "availablePorts": list(self.serial_ports),
                },
                "swapFloat": self.swap_float,
                "errorAsNan": self.error_as_nan,
                "auto": self.auto,
                "lastRequestAgeMs": age,
                "connectedSensors": sum(1 for p in self.points if p.kind in ("process", "calc") and p.connected),
                "totalSensors": sum(1 for p in self.points if p.kind in ("process", "calc")),
                "points": [self._export(item) for item in self.points],
                "kpis": {
                    "state": "ESD" if self.point("ESD-702", "PV").value else ("Produciendo" if self.producing() else "Parado"),
                    "esd": bool(self.point("ESD-702", "PV").value),
                    "waterCut": round((water / liquid * 100.0) if liquid > 1 else 0.0, 1),
                    "gor": int(round((gas * 1000.0 / oil) if oil > 1 else 0)),
                    "whpWords": words,
                },
            }


plant = Plant()

FN_NAME = {
    3: "Leer holding",
    4: "Leer input",
    6: "Escribir registro",
    16: "Escribir registros",
}


def exc(fn: int, code: int) -> bytes:
    plant.exc += 1
    return bytes([fn | 0x80, code])


def process_pdu(unit: int, pdu: bytes, peer: tuple) -> bytes | None:
    if not pdu:
        return None
    plant.rx += 1
    fn = pdu[0]
    who = f"{peer[0]}:{peer[1]}"
    if unit != plant.unit_id:
        plant.ignored += 1
        plant.log(f"{who}  uid={unit} ignorado (el simulador está en Device ID {plant.unit_id})")
        return IGNORE

    def log(msg: str) -> None:
        plant.log(f"{who}  {msg}")

    if fn in (1, 2, 5, 15):
        log(f"FC{fn:02d} rechazada: el 1410S mapea booleanos como holding 0/1, no como coils")
        return exc(fn, 1)

    if fn in (3, 4):
        if len(pdu) != 5:
            log(f"FC{fn:02d} trama inválida")
            return exc(fn, 3)
        start, qty = struct.unpack(">HH", pdu[1:5])
        if qty < 1 or qty > 125:
            log(f"FC{fn:02d} cantidad inválida qty={qty}")
            return exc(fn, 3)
        with plant.lock:
            chunk = plant.read_regs(start, qty)
        if chunk is None:
            log(f"FC{fn:02d} dirección inválida addr={start} qty={qty}")
            return exc(fn, 2)
        payload = b"".join(struct.pack(">H", value) for value in chunk)
        shown = ", ".join(str(value) for value in chunk[:8])
        if len(chunk) > 8:
            shown += ", ..."
        via = "" if fn == 3 else " (FC04; el mapa del 1410S se lee por FC03)"
        log(f"FC{fn:02d} {FN_NAME[fn]} addr={start} qty={qty} -> [{shown}]{via}")
        plant.tx += 1
        return bytes([fn, len(payload)]) + payload

    if fn == 6:
        if len(pdu) != 5:
            log("FC06 trama inválida")
            return exc(fn, 3)
        addr, val = struct.unpack(">HH", pdu[1:5])
        with plant.lock:
            name = plant.write_word(addr, val)
        log(f"FC06 Escribir registro addr={addr} ({name}) raw={val}")
        plant.tx += 1
        return pdu

    if fn == 16:
        if len(pdu) < 6:
            log("FC16 trama inválida")
            return exc(fn, 3)
        start, qty, count = struct.unpack(">HHB", pdu[1:6])
        data = pdu[6:]
        if qty < 1 or qty > 123 or count != qty * 2 or len(data) < count:
            log(f"FC16 datos inválidos addr={start} qty={qty}")
            return exc(fn, 3)
        values = list(struct.unpack(">" + "H" * qty, data[:count]))
        with plant.lock:
            if start + qty > 65536:
                log(f"FC16 dirección inválida addr={start} qty={qty}")
                return exc(fn, 2)
            names = [plant.write_word(start + i, values[i]) for i in range(qty)]
        log(f"FC16 Escribir registros addr={start} qty={qty} ({', '.join(names[:4])}) raw={values[:6]}")
        plant.tx += 1
        return struct.pack(">BHH", 16, start, qty)

    log(f"FC{fn:02d} función no soportada")
    return exc(fn, 1)


def recv_exact(conn: socket.socket, size: int) -> bytes | None:
    buf = bytearray()
    while len(buf) < size:
        chunk = conn.recv(size - len(buf))
        if not chunk:
            return None
        buf += chunk
    return bytes(buf)


def normalize_config(data: dict) -> dict:
    """Valida la configuración compartida por la API, el archivo y el arranque."""
    rtu_data = data.get("rtu", {})
    if not isinstance(rtu_data, dict):
        raise ValueError("La configuración RTU debe ser un objeto")
    mode = str(data.get("mode", "rtu")).lower()
    if mode not in ("rtu", "tcp"):
        raise ValueError("El modo debe ser RTU o TCP")
    try:
        unit_id = int(data.get("unitId", 1))
        baudrate = int(rtu_data.get("baudrate", 9600))
        bytesize = int(rtu_data.get("bytesize", 8))
        stopbits = int(rtu_data.get("stopbits", 1))
    except (TypeError, ValueError) as err:
        raise ValueError("Parámetros Modbus numéricos inválidos") from err
    port_value = str(rtu_data.get("port", "COM6")).strip()
    port = port_value.upper() if port_value.upper().startswith("COM") else port_value
    parity = str(rtu_data.get("parity", "N")).strip().upper()
    if not 1 <= unit_id <= 247:
        raise ValueError("Device ID debe estar entre 1 y 247")
    if not port or len(port) > 64:
        raise ValueError("Indicá un puerto serie válido, por ejemplo COM6")
    if baudrate not in (1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200):
        raise ValueError("Velocidad serie no soportada")
    if bytesize not in (7, 8):
        raise ValueError("Bits de datos debe ser 7 u 8")
    if parity not in ("N", "E", "O"):
        raise ValueError("Paridad debe ser N, E u O")
    if stopbits not in (1, 2):
        raise ValueError("Bits de parada debe ser 1 o 2")
    return {
        "mode": mode,
        "unitId": unit_id,
        "rtu": {
            "port": port,
            "baudrate": baudrate,
            "bytesize": bytesize,
            "parity": parity,
            "stopbits": stopbits,
        },
    }


def load_config() -> dict:
    try:
        data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
        if not isinstance(data, dict):
            raise ValueError("configuración inválida")
        return normalize_config(data)
    except (OSError, ValueError, TypeError, json.JSONDecodeError):
        return deepcopy(DEFAULT_CONFIG)


def save_config(config: dict) -> None:
    temp = CONFIG_PATH.with_suffix(".tmp")
    temp.write_text(json.dumps(config, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    temp.replace(CONFIG_PATH)


def available_serial_ports() -> list[str]:
    try:
        return sorted(port.device for port in list_ports.comports())
    except (OSError, serial.SerialException):
        return []


def make_rtu_frame(unit: int, pdu: bytes) -> bytes:
    body = bytes([unit]) + pdu
    return body + FramerRTU.compute_CRC(body).to_bytes(2, "big")


def rtu_response(frame: bytes, source: tuple[str, str]) -> bytes | None:
    """Decodifica una trama RTU y devuelve la respuesta lista para el puerto."""
    if len(frame) < 4 or len(frame) > 256:
        plant.corrupt += 1
        plant.log(f"{source[0]}:{source[1]}  trama RTU inválida ({len(frame)} bytes)")
        return None
    body, crc_bytes = frame[:-2], frame[-2:]
    received_crc = int.from_bytes(crc_bytes, "big")
    if not FramerRTU.check_CRC(body, received_crc):
        plant.corrupt += 1
        plant.log(f"{source[0]}:{source[1]}  CRC inválido; trama descartada ({frame.hex(' ').upper()})")
        return None
    unit, pdu = body[0], body[1:]
    response = process_pdu(unit, pdu, source)
    if response is None or response == IGNORE:
        return None
    return make_rtu_frame(unit, response)


class RtuServer:
    def __init__(self, config: dict) -> None:
        self.config = config
        self.serial_port: serial.Serial | None = None
        self.stop_event = threading.Event()
        self.thread: threading.Thread | None = None
        bits_per_char = 1 + config["bytesize"] + (config["parity"] != "N") + config["stopbits"]
        self.frame_gap = 0.00175 if config["baudrate"] > 19200 else 3.5 * bits_per_char / config["baudrate"]

    def start(self) -> None:
        self.serial_port = serial.serial_for_url(
            self.config["port"],
            baudrate=self.config["baudrate"],
            bytesize=self.config["bytesize"],
            parity=self.config["parity"],
            stopbits=self.config["stopbits"],
            timeout=self.frame_gap,
            write_timeout=2,
            exclusive=True,
        )
        self.serial_port.reset_input_buffer()
        self.serial_port.reset_output_buffer()
        self.thread = threading.Thread(target=self._run, name="modbus-rtu", daemon=True)
        self.thread.start()

    def _run(self) -> None:
        assert self.serial_port is not None
        while not self.stop_event.is_set():
            try:
                first = self.serial_port.read(1)
                if not first:
                    continue
                frame = bytearray(first)
                while len(frame) < 256 and not self.stop_event.is_set():
                    waiting = self.serial_port.in_waiting
                    chunk = self.serial_port.read(min(256 - len(frame), max(1, waiting)))
                    if not chunk:
                        break
                    frame.extend(chunk)
                response = rtu_response(bytes(frame), (self.config["port"], "RTU"))
                if response is not None and not self.stop_event.is_set():
                    self.serial_port.write(response)
                    self.serial_port.flush()
            except (serial.SerialException, OSError, AttributeError) as err:
                if not self.stop_event.is_set():
                    message = f"RTU {self.config['port']} desconectado: {err}"
                    with plant.lock:
                        plant.modbus_running = False
                        plant.modbus_error = message
                    plant.log(message)
                break

    def stop(self) -> None:
        self.stop_event.set()
        if self.serial_port is not None:
            try:
                self.serial_port.close()
            except (serial.SerialException, OSError):
                pass
        if self.thread is not None and self.thread is not threading.current_thread():
            self.thread.join(timeout=2)


class TcpServer:
    def __init__(self) -> None:
        self.socket: socket.socket | None = None
        self.port: int | None = None
        self.stop_event = threading.Event()
        self.thread: threading.Thread | None = None
        self.clients: set[socket.socket] = set()
        self.clients_lock = threading.Lock()

    def start(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        if os.name != "nt":
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        last: OSError | None = None
        for port in (502, 1502):
            try:
                srv.bind((BIND_HOST, port))
                self.port = port
                break
            except OSError as err:
                last = err
        if self.port is None:
            srv.close()
            raise OSError(f"No pude abrir Modbus TCP en {BIND_HOST}:502 ni :1502 ({last})")
        srv.listen(16)
        self.socket = srv
        self.thread = threading.Thread(target=self._run, name="modbus-tcp", daemon=True)
        self.thread.start()

    def _run(self) -> None:
        assert self.socket is not None
        while not self.stop_event.is_set():
            try:
                conn, peer = self.socket.accept()
            except OSError:
                break
            with self.clients_lock:
                self.clients.add(conn)
            threading.Thread(target=self._handle_client, args=(conn, peer), daemon=True).start()

    def _handle_client(self, conn: socket.socket, peer: tuple) -> None:
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            while not self.stop_event.is_set():
                header = recv_exact(conn, 7)
                if header is None:
                    break
                tid, proto, length, unit = struct.unpack(">HHHB", header)
                if proto != 0 or length < 2 or length > 260:
                    plant.corrupt += 1
                    plant.log(f"{peer[0]}:{peer[1]}  MBAP inválido proto={proto} len={length}")
                    break
                pdu = recv_exact(conn, length - 1)
                if pdu is None:
                    break
                resp = process_pdu(unit, pdu, peer)
                if resp is None:
                    break
                if resp == IGNORE:
                    continue
                conn.sendall(struct.pack(">HHHB", tid, 0, len(resp) + 1, unit) + resp)
        except (ConnectionError, TimeoutError, OSError):
            pass
        finally:
            with self.clients_lock:
                self.clients.discard(conn)
            conn.close()

    def stop(self) -> None:
        self.stop_event.set()
        if self.socket is not None:
            try:
                self.socket.close()
            except OSError:
                pass
        with self.clients_lock:
            clients = list(self.clients)
        for conn in clients:
            try:
                conn.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            conn.close()
        if self.thread is not None and self.thread is not threading.current_thread():
            self.thread.join(timeout=2)


class ModbusManager:
    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.server: RtuServer | TcpServer | None = None

    def configure(self, data: dict, persist: bool = True) -> dict:
        config = normalize_config(data)
        with self.lock:
            self.stop()
            ports = available_serial_ports()
            with plant.lock:
                plant.modbus_mode = config["mode"]
                plant.modbus_running = False
                plant.modbus_error = None
                plant.modbus_port = None
                plant.unit_id = config["unitId"]
                plant.serial_config = deepcopy(config["rtu"])
                plant.serial_ports = ports
            try:
                if config["mode"] == "rtu":
                    server: RtuServer | TcpServer = RtuServer(config["rtu"])
                    server.start()
                    endpoint = f"RTU {config['rtu']['port']}, {config['rtu']['baudrate']} baudios"
                else:
                    server = TcpServer()
                    server.start()
                    assert isinstance(server, TcpServer)
                    endpoint = f"TCP {HOST}:{server.port}"
                    with plant.lock:
                        plant.modbus_port = server.port
                self.server = server
                with plant.lock:
                    plant.modbus_running = True
                    plant.modbus_error = None
                if persist:
                    save_config(config)
                plant.log(f"sistema  Modbus {endpoint} activo; Device ID {config['unitId']}")
                return plant.snapshot()
            except (OSError, ValueError, serial.SerialException) as err:
                message = str(err)
                with plant.lock:
                    plant.modbus_running = False
                    plant.modbus_error = message
                plant.log(f"sistema  No se pudo iniciar Modbus {config['mode'].upper()}: {message}")
                raise ValueError(message) from err

    def stop(self) -> None:
        server, self.server = self.server, None
        if server is not None:
            server.stop()
        with plant.lock:
            plant.modbus_running = False


modbus_manager = ModbusManager()


def sim_loop() -> None:
    while True:
        time.sleep(0.5)
        plant.tick()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt: str, *args) -> None:
        return

    def _send(self, code: int, body: bytes, content_type: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, code: int, payload: dict) -> None:
        self._send(code, json.dumps(payload).encode("utf-8"), "application/json; charset=utf-8")

    def _read_json(self) -> dict:
        length = int(self.headers.get("Content-Length", "0") or 0)
        if length > 100_000:
            raise ValueError("body")
        raw = self.rfile.read(length) if length else b"{}"
        data = json.loads(raw.decode("utf-8") or "{}")
        if not isinstance(data, dict):
            raise ValueError("object")
        return data

    def do_GET(self) -> None:
        path = urlparse(self.path)
        if path.path == "/":
            self._send(200, (ROOT / "web" / "index.html").read_bytes(), "text/html; charset=utf-8")
            return
        if path.path == "/api/state":
            self._json(200, plant.snapshot())
            return
        if path.path == "/api/logs":
            since = int(parse_qs(path.query).get("since", ["0"])[0] or 0)
            self._json(200, {"entries": plant.logs_since(since)})
            return
        self._send(404, b"no", "text/plain; charset=utf-8")

    def do_POST(self) -> None:
        path = urlparse(self.path).path
        try:
            data = self._read_json()
        except (ValueError, json.JSONDecodeError):
            self._json(400, {"error": "JSON inválido"})
            return
        if path == "/api/modbus":
            try:
                snapshot = modbus_manager.configure(data)
            except ValueError as err:
                self._json(400, {"error": str(err), "state": plant.snapshot()})
                return
            self._json(200, snapshot)
            return
        if path == "/api/connect":
            try:
                reg = int(data["reg"])
                connected = bool(data["connected"])
            except (KeyError, TypeError, ValueError):
                self._json(400, {"error": "reg y connected son obligatorios"})
                return
            with plant.lock:
                item = plant.point_at(reg)
                if item is None or item.reg != reg or item.kind not in ("process", "calc"):
                    self._json(404, {"error": "sensor desconocido"})
                    return
                plant.set_connected(item, connected)
                label = item.hart
            plant.log(f"web  {label} {'conectado al mapa Modbus' if connected else 'desconectado; sus registros quedan sin mapear'}")
            self._json(200, plant.snapshot())
            return
        if path == "/api/sensor":
            try:
                reg = int(data["reg"])
                value = float(data["value"])
            except (KeyError, TypeError, ValueError):
                self._json(400, {"error": "reg y value son obligatorios"})
                return
            with plant.lock:
                item = plant.point_at(reg)
                if item is None or item.reg != reg or not item.connected or not item.writable or item.dtype == "bool":
                    self._json(404, {"error": "punto no conectado o no escribible"})
                    return
                plant.set_engineering(item, value)
                label = f"{item.label} = {float(item.value):.2f} {item.unit}"
            plant.log(f"web  fijó {label}")
            self._json(200, plant.snapshot())
            return
        if path == "/api/bool":
            try:
                reg = int(data["reg"])
                value = bool(data["value"])
            except (KeyError, TypeError, ValueError):
                self._json(400, {"error": "reg y value son obligatorios"})
                return
            with plant.lock:
                item = plant.point_at(reg)
                if item is None or item.dtype != "bool" or item.kind not in ("command", "health"):
                    self._json(404, {"error": "booleano desconocido"})
                    return
                plant.set_engineering(item, 1 if value else 0)
                label = f"{item.hart} -> {'ON' if item.value else 'OFF'}"
            plant.log(f"web  {label}")
            self._json(200, plant.snapshot())
            return
        if path == "/api/auto":
            with plant.lock:
                plant.auto = bool(data.get("value", True))
                auto = plant.auto
            plant.log(f"web  simulación {'activa' if auto else 'en pausa'}")
            self._json(200, plant.snapshot())
            return
        if path == "/api/swap":
            with plant.lock:
                plant.swap_float = bool(data.get("value", False))
                plant.word_cache.clear()
                swap = plant.swap_float
            plant.log(f"web  float {'invertido (LSW primero)' if swap else 'estándar (MSW primero)'}")
            self._json(200, plant.snapshot())
            return
        if path == "/api/nan":
            with plant.lock:
                plant.error_as_nan = bool(data.get("value", False))
                plant.word_cache.clear()
                enabled = plant.error_as_nan
            plant.log(f"web  NaN en falla {'activo' if enabled else 'apagado'}")
            self._json(200, plant.snapshot())
            return
        if path == "/api/reset":
            plant.reset()
            plant.log("web  mapa del pozo reiniciado")
            self._json(200, plant.snapshot())
            return
        self._send(404, b"no", "text/plain; charset=utf-8")


def self_test() -> None:
    def transact(sock: socket.socket, pdu: bytes, tid: int = 7) -> bytes:
        sock.sendall(struct.pack(">HHHB", tid, 0, len(pdu) + 1, plant.unit_id) + pdu)
        header = recv_exact(sock, 7)
        if header is None:
            raise RuntimeError("sin respuesta")
        _, _, length, _ = struct.unpack(">HHHB", header)
        body = recv_exact(sock, length - 1)
        if body is None:
            raise RuntimeError("respuesta cortada")
        return body

    cases = []
    sock = socket.create_connection((HOST, plant.modbus_port), timeout=3)
    try:
        body = transact(sock, struct.pack(">BHH", 3, 49012, 2))
        expect = float_to_words(12345.0, False)
        got = struct.unpack(">HH", body[2:6]) if len(body) >= 6 else ()
        cases.append(("float 12345.0 en 49012", body[0] == 3 and got == expect))
        body = transact(sock, struct.pack(">BHH", 3, 49001, 1))
        year = struct.unpack(">H", body[2:4])[0] if len(body) >= 4 else 0
        cases.append(("año en 49001", year == datetime.now().year))
        payload = struct.pack(">HH", *float_to_words(2222.0, False))
        body = transact(sock, struct.pack(">BHHB", 16, 20000, 2, 4) + payload)
        cases.append(("FC16 presión", body == struct.pack(">BHH", 16, 20000, 2)))
        body = transact(sock, struct.pack(">BHH", 3, 20000, 2))
        back = struct.unpack(">HH", body[2:6]) if len(body) >= 6 else ()
        cases.append(("readback 2222.0", back == float_to_words(2222.0, False)))
        body = transact(sock, struct.pack(">BHH", 3, 21000, 1))
        cases.append(("sin mapear = 0", body[0] == 3 and struct.unpack(">H", body[2:4])[0] == 0))
        body = transact(sock, struct.pack(">BHH", 1, 0, 1))
        cases.append(("coils rechazadas", body == bytes([0x81, 1])))
        body = transact(sock, bytes([0x07]))
        cases.append(("función ilegal", body[0] == 0x87))
    finally:
        sock.close()
    with plant.lock:
        plant.set_engineering(plant.point("WHP-3051", "PV"), 1850, hold_s=0)
        plant.overlay.clear()
        plant.word_cache.clear()
    bad = [name for name, ok in cases if not ok]
    if bad:
        print("Autoprueba con fallas: " + ", ".join(bad), flush=True)
    else:
        print(f"Autoprueba 1410S OK ({len(cases)} casos)", flush=True)


def rtu_self_test() -> None:
    """Prueba el mismo codificador/decodificador RTU sin escribir al puerto físico."""
    cases = []
    request = make_rtu_frame(plant.unit_id, struct.pack(">BHH", 3, 49012, 2))
    response = rtu_response(request, ("autoprueba", "RTU"))
    if response and len(response) == 9:
        words = struct.unpack(">HH", response[3:7])
        cases.append(("trama y float 12345.0", response[1] == 3 and words == float_to_words(12345.0, False)))
        cases.append(("CRC de respuesta", FramerRTU.check_CRC(response[:-2], int.from_bytes(response[-2:], "big"))))
    else:
        cases.append(("respuesta RTU", False))
    corrupt = bytearray(request)
    corrupt[-1] ^= 0xFF
    cases.append(("CRC inválido descartado", rtu_response(bytes(corrupt), ("autoprueba", "RTU")) is None))
    other_unit = (plant.unit_id % 247) + 1
    wrong_unit = make_rtu_frame(other_unit, struct.pack(">BHH", 3, 49012, 2))
    cases.append(("otro esclavo ignorado", rtu_response(wrong_unit, ("autoprueba", "RTU")) is None))
    bad = [name for name, ok in cases if not ok]
    if bad:
        print("Autoprueba RTU con fallas: " + ", ".join(bad), flush=True)
    else:
        print(f"Autoprueba RTU OK ({len(cases)} casos)", flush=True)


def main() -> None:
    global HOST, BIND_HOST, WEB_PORT
    parser = argparse.ArgumentParser(description="Simulador local Modbus RTU/TCP Emerson 1410S")
    parser.add_argument("--host", default="0.0.0.0", help="Interfaz de red para los servidores")
    parser.add_argument("--port", type=int, default=8080, help="Puerto de la interfaz web")
    parser.add_argument("--no-browser", action="store_true", help="No abrir el navegador automáticamente")
    args = parser.parse_args()
    BIND_HOST = args.host
    HOST = "127.0.0.1" if args.host in ("0.0.0.0", "::") else args.host
    WEB_PORT = args.port
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    config = load_config()
    try:
        modbus_manager.configure(config, persist=False)
    except ValueError as err:
        print(f"Aviso: {err}. La interfaz web seguirá disponible para cambiar la configuración.", flush=True)
    threading.Thread(target=sim_loop, daemon=True).start()
    if plant.modbus_running:
        try:
            if plant.modbus_mode == "tcp":
                self_test()
            else:
                rtu_self_test()
        except Exception as err:
            print(f"Autoprueba no pasó: {err}", flush=True)
    try:
        httpd = ThreadingHTTPServer((BIND_HOST, WEB_PORT), Handler)
    except OSError as err:
        print(f"No pude abrir la web en {BIND_HOST}:{WEB_PORT} ({err})", flush=True)
        modbus_manager.stop()
        sys.exit(1)
    url = f"http://{HOST}:{WEB_PORT}"
    print(f"Interfaz web {url}", flush=True)
    if plant.modbus_running:
        if plant.modbus_mode == "rtu":
            rtu = plant.serial_config
            print(f"Modbus RTU: {rtu['port']} · {rtu['baudrate']} · {rtu['bytesize']}{rtu['parity']}{rtu['stopbits']} · Device ID {plant.unit_id}", flush=True)
        else:
            print(f"Modbus TCP: {HOST}:{plant.modbus_port} · Device ID {plant.unit_id}", flush=True)
        print("Lectura inicial: FC03 addr 20000 len 2 (float)", flush=True)
    print("Ctrl+C para detener", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nDetenido", flush=True)
    finally:
        modbus_manager.stop()
        httpd.server_close()


if __name__ == "__main__":
    main()

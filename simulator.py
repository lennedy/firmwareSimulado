#!/usr/bin/env python3
"""MQTT simulator for the current SensorNivel/DispositivoBase firmware."""

import json
import logging
import math
import os
import re
import signal
import threading
import time
from pathlib import Path
import random

import paho.mqtt.client as mqtt



LOG = logging.getLogger("sensorbase-virtual")
SOURCE_DIR = Path(os.getenv("SOURCE_DIR", "/sensorbase"))
STOP = threading.Event()


def text(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8")
    except OSError:
        return ""


def main_source() -> str:
    return text(SOURCE_DIR / "src" / "main.cpp")


def data_header() -> Path:
    main = main_source()
    for name in re.findall(r'#include\s+"([^"]+\.h)"', main):
        candidate = SOURCE_DIR / "include" / name
        if "DadosMqtt" in name and candidate.exists():
            return candidate
    return SOURCE_DIR / "include" / "DadosMqtt.h"


def env_or_define(env_name: str, define: str, fallback: str = "") -> str:
    value = os.getenv(env_name, "").strip()
    if value:
        return value
    source = text(data_header())
    match = re.search(rf'^\s*#define\s+{re.escape(define)}\s+"([^"]*)"', source, re.M)
    return match.group(1).strip() if match else fallback


def env_or_assignment(env_name: str, assignment: str, fallback: str) -> str:
    value = os.getenv(env_name, "").strip()
    if value:
        return value
    match = re.search(rf'\b{re.escape(assignment)}\s*=\s*"([^"]*)"', main_source())
    return match.group(1).strip() if match and match.group(1).strip() else fallback


def numeric_setting(env_name: str, pattern: str, source: str, fallback: float) -> float:
    value = os.getenv(env_name, "").strip()
    if not value:
        match = re.search(pattern, source, re.M)
        value = match.group(1).strip() if match else ""
    try:
        return float(value) if value else fallback
    except ValueError:
        LOG.warning("Valor inválido em %s; usando %s", env_name, fallback)
        return fallback


def boolean_setting(env_name: str, pattern: str, source: str, fallback: bool) -> bool:
    value = os.getenv(env_name, "").strip().lower()
    if not value:
        match = re.search(pattern, source, re.M)
        value = match.group(1).lower() if match else ""
    if value in ("1", "true", "yes", "on"):
        return True
    if value in ("0", "false", "no", "off"):
        return False
    return fallback


def interval_seconds(env_name: str, firmware_pattern: str, firmware_source: str, fallback_ms: float) -> float:
    configured = os.getenv(env_name, "").strip()
    if configured:
        try:
            return max(1.0, float(configured))
        except ValueError:
            LOG.warning("Valor inválido em %s; usando padrão do firmware", env_name)
    firmware_value = numeric_setting("", firmware_pattern, firmware_source, fallback_ms)
    return max(1.0, firmware_value / 1000)


def firmware_sources() -> tuple[str, str, str, str]:
    main = main_source()
    header_name = next(iter(re.findall(r'#include\s+"([^"]+\.h)"', main)), "SensorNivel.h")
    # Select the first project header that declares a DispositivoBase child.
    headers = [SOURCE_DIR / "include" / name for name in re.findall(r'#include\s+"([^"]+\.h)"', main)]
    child_header = next((p for p in headers if " : public DispositivoBase" in text(p)), SOURCE_DIR / "include" / header_name)
    class_match = re.search(r'class\s+(\w+)\s*:\s*public\s+DispositivoBase', text(child_header))
    class_name = class_match.group(1) if class_match else "SensorNivel"
    child_cpp = text(SOURCE_DIR / "src" / f"{class_name}.cpp")
    base_header = text(SOURCE_DIR / "lib" / "DispositivoBase" / "src" / "DispositivoBase.h")
    return class_name, text(child_header), child_cpp, base_header


def parse_sensor_parameters(child_cpp: str, header: str) -> dict:
    # Match the simulated sensor's constructor in the live firmware source.
    params = (105.0, 90.0, 120000.0, 0.0, 1.0)
    match = re.search(r'_simulador\s*\{([^}]+)\}', header + "\n" + child_cpp)
    if match:
        try:
            parsed = [float(part.strip().rstrip("fF")) for part in match.group(1).split(",")]
            params = tuple((parsed + list(params[len(parsed):]))[:5])
        except ValueError:
            LOG.warning("Parâmetros de SimuladorSenoide não reconhecidos; usando defaults")
    window_match = re.search(r'#define\s+JANELA_FILTRO\s+(\d+)', header)
    interval_match = re.search(r'cfg\.intervaloSensorMs\s*=\s*(\d+)', main_source())
    return {
        "mean": params[0], "amplitude": params[1], "period_ms": max(1.0, params[2]),
        "phase": params[3], "noise": max(0.0, params[4]),
        "window": int(window_match.group(1)) if window_match else 10,
        "sample_ms": int(interval_match.group(1)) if interval_match else 5000,
    }


class SensorNivelModel:
    """Port of SensorNivel's simulated sine wave, validation and moving window."""

    def __init__(self, params: dict):
        self.params = params
        self.started = time.monotonic()
        self.seed = 12345
        self.value = 0.0
        self.mean = 0.0
        self.sensor_failed = True
        self.mean_invalid = False
        self.total_samples = 0
        self.valid_samples = []

    def sample(self) -> None:
        elapsed_ms = int((time.monotonic() - self.started) * 1000)
        period = int(self.params["period_ms"])
        cycle = (elapsed_ms % period) / period
        self.value = self.params["mean"] + self.params["amplitude"] * math.sin(2 * math.pi * cycle + self.params["phase"])
        if self.params["noise"] > 0:
            self.seed = (self.seed * 1664525 + 1013904223) & 0xFFFFFFFF
            noise = (self.seed >> 8) / 8388607.5 - 1
            self.value += self.params["noise"] * noise

        failed = self.value > 210 or self.value == 0
        if not failed:
            self.valid_samples.append(self.value)
        self.total_samples += 1
        self.sensor_failed = failed
        if self.total_samples >= self.params["window"]:
            if self.total_samples != len(self.valid_samples):
                if self.valid_samples:
                    self.mean = sum(self.valid_samples) / len(self.valid_samples)
                else:
                    self.mean = 0
                    self.mean_invalid = True
                self.sensor_failed = True
            else:
                self.mean = sum(self.valid_samples) / self.params["window"]
                self.sensor_failed = False
            self.total_samples = 0
            self.valid_samples.clear()

    def measurements(self, child_cpp: str) -> list[dict]:
        start = child_cpp.find("::montarMedicao(")
        if start < 0:
            return []
        body = child_cpp[start:]
        end = body.find("\n}")
        if end >= 0:
            body = body[:end]
        declarations = re.findall(r'JsonObject\s+(\w+)\s*=\s*\w+\.add\s*<\s*JsonObject\s*>\s*\(\s*\)', body)
        result = []
        for object_name in declarations:
            item = {}
            for assignment in re.finditer(rf'{re.escape(object_name)}\[\s*"([^"]+)"\s*\]\s*=\s*([^;,]+)', body):
                key, expression = assignment.group(1), assignment.group(2).strip()
                value = self.resolve_value(expression)
                # SensorNivel stores a boolean for "all samples invalid", while
                # the monitoring API expects the invalid sample count.
                if key == "erros" and expression == "_mediaInvalida":
                    value = self.params["window"] if value else 0
                item[key] = value
            if item:
                result.append(item)
        return result

    def resolve_value(self, expression: str):
        values = {
            "_valor": round(self.value, 3), "_valorMedia": round(self.mean, 3),
            "_sensorFalhou": self.sensor_failed, "_mediaInvalida": self.mean_invalid,
            "JANELA_FILTRO": self.params["window"], "horarioEpoch()": int(time.time()),
        }
        if expression in values:
            return values[expression]
        if len(expression) >= 2 and expression[0] == expression[-1] == '"':
            return expression[1:-1]
        if expression.lower() in ("true", "false"):
            return expression.lower() == "true"
        try:
            return float(expression) if any(c in expression.lower() for c in ".e") else int(expression)
        except ValueError:
            return expression


class MessageIdCounter:
    """Persistent per-device sequence used by the MQTT consumer for deduplication."""

    def __init__(self, device_name: str):
        self.device_name = device_name
        # self.path = Path(os.getenv("MESSAGE_ID_FILE", "/data/message_sequence"))
        # self.lock = threading.Lock()
        # try:
        #     self.sequence = int(self.path.read_text(encoding="utf-8").strip())
        # except (OSError, ValueError):
        self.sequence = 0
        self.section = random.randint(1, 100000)

    def next(self) -> str:
        # with self.lock:
        self.sequence += 1
        # try:
        #     self.path.parent.mkdir(parents=True, exist_ok=True)
        #     self.path.write_text(f"{self.sequence}\n", encoding="utf-8")
        # except OSError as exc:
        #     LOG.warning("Não foi possível persistir a sequência de mensagens: %s", exc)
        return f"{self.device_name}-{self.section}-{self.sequence:06d}"


def main() -> None:
    logging.basicConfig(level=os.getenv("LOG_LEVEL", "INFO"), format="%(asctime)s %(levelname)s %(message)s")
    _class_name, sensor_header, child_cpp, base_config_source = firmware_sources()
    params = parse_sensor_parameters(child_cpp, sensor_header)

    host = env_or_define("MQTT_HOST", "ENDERECO_IP_BROKER", "host.docker.internal")
    port = int(numeric_setting("MQTT_PORT", r'^\s*#define\s+PORTA_BROKER\s+(\d+)', text(data_header()), 1883))
    username = env_or_define("MQTT_USERNAME", "LOGIN_BROKER")
    password = os.getenv("MQTT_PASSWORD", "") or env_or_define("MQTT_PASSWORD", "SENHA_BROKER")
    device_name = env_or_define("DEVICE_NAME", "NOME_CLIENTE", "sensor-nivel-virtual")
    base_topic = env_or_define("BASE_TOPIC", "NOME_TOPICO", "cm/medidor_nivel")
    virtual_mac = os.getenv("VIRTUAL_MAC", "02:00:00:00:00:01").replace(":", "").lower()
    append_mac = boolean_setting("APPEND_MAC", r'anexarMac\s*=\s*(true|false)', base_config_source, True)
    short_mac = boolean_setting("SHORT_MAC", r'macCurto\s*=\s*(true|false)', base_config_source, False)
    if short_mac:
        virtual_mac = virtual_mac[-6:]
    client_id = f"{device_name}-{virtual_mac}" if append_mac and device_name else device_name
    if not client_id:
        client_id = f"sensor-nivel-virtual-{virtual_mac}"
    device_name = client_id
    base_topic = base_topic or "cm/medidor_nivel"
    device_topic = f"{base_topic.rstrip('/')}/{device_name}"
    state_topic = device_topic
    measurement_topic = f"{device_topic}/medicao"
    command_topic = f"{device_topic}/cmd"
    availability_topic = f"{device_topic}/available"
    state_interval = interval_seconds("STATE_INTERVAL_SECONDS", r'intervaloEstadoMs\s*=\s*(\d+)', base_config_source, 20000)
    availability_interval = interval_seconds("AVAILABILITY_INTERVAL_SECONDS", r'intervaloDisponibilidadeMs\s*=\s*(\d+)', base_config_source, 60000)
    measurement_interval = max(1.0, numeric_setting("MEASUREMENT_INTERVAL_SECONDS", r'MEASUREMENT_INTERVAL_SECONDS\s*=\s*(\d+(?:\.\d+)?)', "", 60))
    model = os.getenv("DEVICE_MODEL", "ESP8266")
    manufacturer = os.getenv("DEVICE_MANUFACTURER", "")
    software_version = env_or_assignment("DEVICE_SW_VERSION", "cfg.versaoSw", "1.0.0")
    ha_name = env_or_assignment("DEVICE_HA_NAME", "cfg.nomeHA", device_name)
    ha_enabled = os.getenv("HOME_ASSISTANT_ENABLED", "true").lower() in ("1", "true", "yes", "on")
    ha_prefix = os.getenv("HOME_ASSISTANT_PREFIX", "homeassistant").strip("/") or "homeassistant"
    rssi = int(os.getenv("SIMULATED_RSSI", "-45"))
    model_sensor = SensorNivelModel(params)
    message_ids = MessageIdCounter(device_name)
    start_time = time.monotonic()
    stop = threading.Event()

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=device_name, clean_session=True)
    if username:
        client.username_pw_set(username, password)
    client.will_set(availability_topic, "offline", qos=1, retain=True)

    def publish(topic: str, payload, retain: bool = False, qos: int = 0) -> None:
        body = payload if isinstance(payload, str) else json.dumps(payload, separators=(",", ":"))
        client.publish(topic, body, qos=qos, retain=retain)

    def publish_discovery() -> None:
        # SensorNivel does not override configurarHomeAssistant; only the base
        # firmware's retained RSSI entity is announced.
        topic = f"{ha_prefix}/sensor/{device_name}/rssi/config"
        if not ha_enabled:
            publish(topic, "", retain=True, qos=1)
            return
        doc = {
            "name": "Sinal Wi-Fi", "uniq_id": f"{device_name}_rssi",
            "stat_t": state_topic, "val_tpl": "{{ value_json.RSSI }}",
            "dev_cla": "signal_strength", "unit_of_meas": "dBm",
            "stat_cla": "measurement", "ent_cat": "diagnostic",
            "avty_t": availability_topic, "pl_avail": "online", "pl_not_avail": "offline",
            "dev": {"ids": device_name, "name": ha_name, "mdl": model, "sw": software_version, "hw": "1.0"},
        }
        if manufacturer:
            doc["dev"]["mf"] = manufacturer
        publish(topic, doc, retain=True, qos=1)

    def publish_status() -> None:
        state = {
            "id": device_name,
            "health": {"RSSI": rssi, "heap": 32768, "stack": 4096,
                       "uptime": int(time.monotonic() - start_time)},
        }
        publish(state_topic, state)
        LOG.info("Status publicado em %s", state_topic)

    def publish_measurements() -> None:
        _, current_header, current_cpp, _ = firmware_sources()
        model_sensor.params = parse_sensor_parameters(current_cpp, current_header)
        items = model_sensor.measurements(current_cpp)
        if not items:
            LOG.warning("Nenhuma medição encontrada em SensorNivel::montarMedicao(); publicação ignorada")
            return
        message_id = message_ids.next()
        envelope = {"id": message_id, "measurements": items}
        publish(measurement_topic, envelope)
        codes = ", ".join(str(item.get("code", "sem código")) for item in items)
        LOG.info("Publicadas %d medições (%s) em %s com id=%s", len(items), codes, measurement_topic, message_id)

    def on_connect(mqtt_client, _userdata, _flags, reason_code, _properties):
        nonlocal next_measurement
        if reason_code.is_failure:
            LOG.error("Falha ao conectar ao broker %s:%s: %s", host, port, reason_code)
            return
        LOG.info("Conectado ao broker MQTT %s:%s como %s", host, port, device_name)
        mqtt_client.subscribe(command_topic, qos=0)
        publish(availability_topic, "online", retain=True, qos=1)
        publish_discovery()
        publish_status()
        publish_measurements()
        next_measurement = time.monotonic() + measurement_interval

    def on_message(_client, _userdata, message):
        payload = message.payload[:512].decode("utf-8", errors="replace")
        if len(message.payload) > 512:
            LOG.warning("Comando descartado: excede limite de 512 bytes")
            return
        LOG.info("Comando recebido em %s: %s", message.topic, payload)
        # SensorNivel::atuador() is intentionally empty in the real firmware.

    client.on_connect = on_connect
    client.on_message = on_message
    sample_interval = max(0.01, params["sample_ms"] / 1000)
    next_sample = time.monotonic()
    next_state = time.monotonic() + state_interval
    next_measurement = time.monotonic() + measurement_interval
    next_availability = time.monotonic() + availability_interval
    LOG.info("Intervalo de publicação MQTT: medições=%.1fs, status=%.1fs", measurement_interval, state_interval)
    client.connect_async(host, port, keepalive=30)
    client.loop_start()

    def shutdown(_signum, _frame):
        stop.set()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    try:
        while not stop.wait(0.01):
            now = time.monotonic()
            if now >= next_sample:
                model_sensor.sample()
                next_sample = now + sample_interval
            if client.is_connected() and now >= next_state:
                publish_status()
                next_state = now + state_interval
            if client.is_connected() and now >= next_measurement:
                publish_measurements()
                next_measurement = now + measurement_interval
            if client.is_connected() and now >= next_availability:
                publish(availability_topic, "online", retain=True, qos=1)
                next_availability = now + availability_interval
    finally:
        if client.is_connected():
            publish(availability_topic, "offline", retain=True, qos=1)
        client.disconnect()
        client.loop_stop()


if __name__ == "__main__":
    main()

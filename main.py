"""MicroPython firmware for the MVHR monitor and relay controller.

Running on a Raspberry Pi Pico 2 W with HW-617 multiplexer and SHT45 sensors.
"""

import asyncio
import json
import math
import os
import time
import sys
import socket
import machine
import network
import secrets
import ugit
from ubinascii import hexlify

try:
    from simple import MQTTClient
except ImportError:
    from umqtt.simple import MQTTException, MQTTClient

try:
    from typing import Any, Dict, List, Optional, Tuple
except ImportError:
    Any = object
    Dict = dict
    List = list
    Optional = object
    Tuple = tuple

app_version: str = "1.9.6"

# ==========================================
# 1. CONFIGURATION
# ==========================================
client_id: str = "mvhr_monitor"
sensor_interval_secs: int = 10
heartbeat_interval_secs: int = 300
sensor_change_threshold_t: float = 0.2  # Degrees Celsius
sensor_change_threshold_h: float = 1.0  # Percentage Relative Humidity
efficiency_min_delta_c: float = 2.0  # Minimum |extract - intake| delta in °C
efficiency_change_threshold_pct: float = 0.5  # Percentage points
condensation_change_threshold_gm3: float = 0.1  # g/m³ change threshold

# SHT45 Integrated Heater Settings (N TBC: 168.0 weekly, 24.0 daily, 0.0 manual only)
heater_interval_hours: float = 24.0
heater_command: bytes = b"\x39"  # 200 mW high power, one-second pulse at 3.3 V
heater_pulse_wait_ms: int = 1100  # Margin above the one-second pulse duration
heater_cooldown_secs: int = 60  # Seconds to pause duct publishing while cooling

# Hardware and Network Timing
watchdog_timeout_ms: int = 8000
mqtt_keepalive_grace_secs: int = 20
initial_backoff_secs: float = 1.0
max_backoff_secs: float = 60.0
max_failed_attempts: int = 20

# Hardware Pin Assignments
i2c_scl_pin: int = 6
i2c_sda_pin: int = 4
mux_reset_pin_num: int = 10
relay_pin_num: int = 9

# I2C Addresses
mux_address: int = 0x70
sht_address: int = 0x44

# Channel mapping to MVHR ducts (four active channels)
active_ducts: Dict[int, Dict[str, Any]] = {
    2: {
        "id": "intake",
        "name": "Intake",
        "curr_temp": -999.0,
        "curr_hum": -999.0,
        "last_temp": -999.0,
        "last_hum": -999.0,
        "last_avail": "unknown",
        "history_t": [],
        "history_h": [],
        "fail_count": 0,
    },
    3: {
        "id": "supply",
        "name": "Supply",
        "curr_temp": -999.0,
        "curr_hum": -999.0,
        "last_temp": -999.0,
        "last_hum": -999.0,
        "last_avail": "unknown",
        "history_t": [],
        "history_h": [],
        "fail_count": 0,
    },
    4: {
        "id": "extract",
        "name": "Extract",
        "curr_temp": -999.0,
        "curr_hum": -999.0,
        "last_temp": -999.0,
        "last_hum": -999.0,
        "last_avail": "unknown",
        "history_t": [],
        "history_h": [],
        "fail_count": 0,
    },
    5: {
        "id": "exhaust",
        "name": "Exhaust",
        "curr_temp": -999.0,
        "curr_hum": -999.0,
        "last_temp": -999.0,
        "last_hum": -999.0,
        "last_avail": "unknown",
        "history_t": [],
        "history_h": [],
        "fail_count": 0,
    },
}

# --- System Internals ---
system_start_time_secs: float = time.time()
watchdog: Optional[machine.WDT] = None
onboard_led: machine.Pin = machine.Pin("LED", machine.Pin.OUT, value=1)
internal_temp_sensor: machine.ADC = machine.ADC(4)
device_serial: str = hexlify(machine.unique_id()).decode()

system_status: str = "nominal - starting"
last_published_status: str = ""
force_sensor_publish: bool = False
heater_requested: bool = False
heater_active: bool = False


def check_fatal_crash_log() -> str:
    """Read fatal crash log without deleting until published."""
    try:
        with open("/fatal_crash.log", "r") as crash_file:
            log_content: str = crash_file.read().strip()
        return log_content[:250] if log_content else "Empty Crash Log"
    except OSError:
        return ""


last_crash_log: str = check_fatal_crash_log()


class MultiplexerError(Exception):
    """Raised when the I2C multiplexer bus communications fail."""
    pass


class SensorReadError(Exception):
    """Raised when an individual SHT45 sensor read fails."""
    pass


def get_reset_cause() -> str:
    """Determine reset cause prioritizing crash dumps and OTA updates."""
    if last_crash_log:
        return f"Fatal Crash: {last_crash_log}"

    try:
        with open("/ugit_log.txt", "r") as log_file:
            log_data: str = log_file.read()
        if "OTA Interrupted" in log_data:
            os.remove("/ugit_log.txt")
            return "OTA Interrupted - Rolled Back"
        if "/main.py updated" in log_data:
            os.remove("/ugit_log.txt")
            return "Firmware Upgrade"
    except OSError:
        pass

    cause: int = machine.reset_cause()
    if cause == machine.PWRON_RESET:
        return "Power On"
    if cause == machine.WDT_RESET:
        return "Watchdog Timer"
    if cause == machine.SOFT_RESET:
        return "Software Reset"
    return "Unknown"


last_reset_reason: str = get_reset_cause()


def get_rssi() -> int:
    """Safely fetch RSSI to prevent OSErrors during transient drops."""
    try:
        return network.WLAN(network.STA_IF).status("rssi")
    except OSError:
        return -99


def feed_sleep(seconds: int) -> None:
    """Sleep synchronously in short steps while feeding the watchdog."""
    # Step in 200 ms increments so the eight-second watchdog stays fed during OTA waits
    for _ in range(seconds * 5):
        if watchdog is not None:
            watchdog.feed()
        time.sleep_ms(200)


def calculate_mvhr_efficiency(
    supply_temp: Optional[float],
    extract_temp: Optional[float],
    intake_temp: Optional[float],
    min_delta_c: float = efficiency_min_delta_c,
) -> Optional[float]:
    """Calculate MVHR heat exchanger thermal efficiency as a percentage.

    Handles sub-zero intake temperatures natively and guards against
    divide-by-zero and noise amplification when extract and intake are close.
    """
    # Check explicitly for None so a reading of 0.0°C is treated as valid
    if supply_temp is None or extract_temp is None or intake_temp is None:
        return None

    # Ignore uninitialised startup sentinel values
    if (
        supply_temp == -999.0
        or extract_temp == -999.0
        or intake_temp == -999.0
    ):
        return None

    # Compute temperature difference between extract and outside intake air
    temp_delta: float = extract_temp - intake_temp

    # Return None if absolute delta is too small (covers heating and cooling)
    if abs(temp_delta) < min_delta_c:
        return None

    # Compute sensible supply temperature efficiency rounded to one decimal place
    efficiency: float = ((supply_temp - intake_temp) / temp_delta) * 100.0
    return round(efficiency, 1)


def calculate_mvhr_extract_efficiency(
    extract_temp: Optional[float],
    exhaust_temp: Optional[float],
    intake_temp: Optional[float],
    min_delta_c: float = efficiency_min_delta_c,
) -> Optional[float]:
    """Calculate extract-side heat exchanger efficiency as a percentage.

    Mirrors supply efficiency using the exhaust duct temperature to help
    spot condensation warming, fan heat gain or airflow imbalance.
    """
    # Check explicitly for None so zero degrees is treated as a valid reading
    if extract_temp is None or exhaust_temp is None or intake_temp is None:
        return None

    # Ignore uninitialised startup sentinel values
    if (
        extract_temp == -999.0
        or exhaust_temp == -999.0
        or intake_temp == -999.0
    ):
        return None

    # Compute temperature difference between extract and outside intake air
    temp_delta: float = extract_temp - intake_temp

    # Guard against division by zero and noise amplification on tiny deltas
    if abs(temp_delta) < min_delta_c:
        return None

    # Compute extract-side sensible efficiency rounded to one decimal place
    extract_eff: float = ((extract_temp - exhaust_temp) / temp_delta) * 100.0
    return round(extract_eff, 1)


def calculate_absolute_humidity(
    temp_c: Optional[float], rel_hum: Optional[float]
) -> Optional[float]:
    """Convert temperature (°C) and relative humidity (%) to g/m³.

    Uses the Magnus-Tetens saturation vapour pressure approximation
    combined with the ideal gas law.
    """
    # Return None if either sensor input is missing
    if temp_c is None or rel_hum is None:
        return None

    # Ignore startup sentinel values and impossible physical ranges
    if temp_c == -999.0 or rel_hum == -999.0:
        return None
    if temp_c <= -243.5 or rel_hum < 0.0:
        return None

    # Saturation vapour pressure in hPa using Magnus-Tetens constants
    sat_vapour_hpa: float = 6.112 * math.exp(
        (17.67 * temp_c) / (temp_c + 243.5)
    )
    # Absolute humidity in grams of water vapour per cubic metre of air
    return (sat_vapour_hpa * rel_hum * 2.1674) / (273.15 + temp_c)


def calculate_condensation_drop(
    extract_temp: Optional[float],
    extract_hum: Optional[float],
    exhaust_temp: Optional[float],
    exhaust_hum: Optional[float],
) -> Optional[float]:
    """Calculate moisture removed inside the core per m³ of extract air.

    Adjusts exhaust absolute humidity back to extract-air volume using the
    Kelvin temperature ratio to remove cooling contraction bias. Positive
    values (g/m³) indicate active condensation releasing latent heat.
    Slightly negative values can still occur from sensor noise or drift.
    """
    # Compute absolute humidity for both extract and exhaust ducts
    ah_extract: Optional[float] = calculate_absolute_humidity(
        extract_temp, extract_hum
    )
    ah_exhaust: Optional[float] = calculate_absolute_humidity(
        exhaust_temp, exhaust_hum
    )

    # Return None if either duct calculation could not be completed
    if ah_extract is None or ah_exhaust is None:
        return None

    # Guard explicitly for static type narrowing before Kelvin ratio calculation
    if extract_temp is None or exhaust_temp is None:
        return None

    # Reference exhaust moisture density back to extract-air volume (ideal gas law)
    volume_ratio: float = (273.15 + exhaust_temp) / (273.15 + extract_temp)
    ah_exhaust_adjusted: float = ah_exhaust * volume_ratio

    # Round moisture drop to two decimal places for smooth threshold detection
    return round(ah_extract - ah_exhaust_adjusted, 2)


for i in range(10, 0, -1):
    onboard_led.toggle()
    time.sleep(0.2)


class I2CMultiplexer:
    """Controls a PCA9548A / TCA9548A I2C multiplexer."""

    def __init__(
        self, i2c_bus: machine.SoftI2C, address: int = mux_address
    ) -> None:
        self.i2c: machine.SoftI2C = i2c_bus
        self.address: int = address

    def select_channel(self, channel: int) -> None:
        """Enables exactly one of the eight I2C channels."""
        if not 0 <= channel <= 7:
            raise ValueError("Channel must be between zero and seven")

        try:
            self.i2c.writeto(self.address, bytes([1 << channel]))
        except OSError as e:
            raise MultiplexerError(
                f"Failed to switch to multiplexer channel {channel}"
            ) from e


class SHT45:
    """Driver for the Sensirion SHT45 temperature and humidity sensor."""

    def __init__(
        self, i2c_bus: machine.SoftI2C, address: int = sht_address
    ) -> None:
        self.i2c: machine.SoftI2C = i2c_bus
        self.address: int = address

    @staticmethod
    def crc8_sht4x(data: bytes) -> int:
        """Compute Sensirion SHT4x CRC-8 checksum (poly 0x31, init 0xFF)."""
        crc: int = 0xFF
        for byte in data:
            crc ^= byte
            # Process all eight bits from most significant to least significant
            for _ in range(8):
                if crc & 0x80:
                    crc = ((crc << 1) ^ 0x31) & 0xFF
                else:
                    crc = (crc << 1) & 0xFF
        return crc

    def _validate_frame(self, data: bytes) -> None:
        """Verify SHT45 six-byte response length and both CRC-8 bytes."""
        if len(data) != 6:
            raise SensorReadError(
                f"Expected six bytes from SHT45, received {len(data)}"
            )
        # First CRC byte (index two) covers temperature bytes zero and one
        if self.crc8_sht4x(data[0:2]) != data[2]:
            raise SensorReadError("SHT45 temperature CRC mismatch")
        # Second CRC byte (index five) covers humidity bytes three and four
        if self.crc8_sht4x(data[3:5]) != data[5]:
            raise SensorReadError("SHT45 humidity CRC mismatch")

    async def read_temp_humidity(self) -> Tuple[float, float]:
        """Triggers a high-precision measurement and returns temperature and humidity."""
        try:
            self.i2c.writeto(self.address, b"\xFD")
        except OSError as e:
            raise SensorReadError(
                "Failed to send measurement command to SHT45"
            ) from e

        await asyncio.sleep_ms(10)

        try:
            data: bytes = self.i2c.readfrom(self.address, 6)
        except OSError as e:
            raise SensorReadError(
                "Failed to read data bytes from SHT45"
            ) from e

        # Reject corrupted temperature or humidity frames before conversion
        self._validate_frame(data)

        t_ticks: int = (data[0] << 8) | data[1]
        rh_ticks: int = (data[3] << 8) | data[4]

        temperature: float = -45.0 + (175.0 * t_ticks / 65535.0)
        humidity: float = -6.0 + (125.0 * rh_ticks / 65535.0)
        # Clamp relative humidity to valid physical range (0.0% to 100.0%)
        humidity = max(0.0, min(100.0, humidity))

        return round(temperature, 2), round(humidity, 1)

    async def run_heater(
        self,
        command: bytes = heater_command,
        wait_ms: int = heater_pulse_wait_ms,
    ) -> Tuple[float, float]:
        """Activate the integrated SHT45 heater and return the heated reading.

        Default command 0x39 runs the heater at 200 mW for one second at 3.3 V.
        Returned values reflect the heated die rather than duct air.
        """
        # Map each of the six valid heater commands to a minimum wait in ms
        valid_commands: Dict[bytes, int] = {
            b"\x39": 1100,  # 200 mW, one second
            b"\x32": 110,  # 200 mW, 0.1 seconds
            b"\x2F": 1100,  # 110 mW, one second
            b"\x24": 110,  # 110 mW, 0.1 seconds
            b"\x1E": 1100,  # 20 mW, one second
            b"\x15": 110,  # 20 mW, 0.1 seconds
        }
        if command not in valid_commands:
            raise ValueError("Unsupported SHT45 heater command byte")

        # Guarantee we wait past the end of the selected heater pulse
        sleep_ms: int = max(wait_ms, valid_commands[command])

        try:
            self.i2c.writeto(self.address, command)
        except OSError as e:
            raise SensorReadError(
                "Failed to send heater command to SHT45"
            ) from e

        # Yield asynchronously while the heater runs and shuts off automatically
        await asyncio.sleep_ms(sleep_ms)

        try:
            data: bytes = self.i2c.readfrom(self.address, 6)
        except OSError as e:
            raise SensorReadError(
                "Failed to read heated data from SHT45"
            ) from e

        # Verify both CRC bytes on the post-heater frame as well
        self._validate_frame(data)

        t_ticks: int = (data[0] << 8) | data[1]
        rh_ticks: int = (data[3] << 8) | data[4]

        temperature: float = -45.0 + (175.0 * t_ticks / 65535.0)
        humidity: float = -6.0 + (125.0 * rh_ticks / 65535.0)
        # Clamp relative humidity to valid physical range (0.0% to 100.0%)
        humidity = max(0.0, min(100.0, humidity))

        return round(temperature, 2), round(humidity, 1)


async def reset_multiplexer(reset_pin: machine.Pin) -> None:
    """Pulls the HW-617 reset pin low briefly to reset the device."""
    reset_pin.value(0)
    await asyncio.sleep_ms(10)
    reset_pin.value(1)
    await asyncio.sleep_ms(10)


async def flash_led(led_pin: machine.Pin) -> None:
    """Briefly flashes the onboard LED on successful read."""
    led_pin.value(1)
    await asyncio.sleep_ms(50)
    led_pin.value(0)


# ==========================================
# 2. THE NETWORK MANAGER
# ==========================================
class NetworkManager:
    """Manages WiFi connectivity, MQTT communication, exponential backoff and discovery payloads."""

    def __init__(
        self, client_id: str, broker: str, user: str, password: str
    ) -> None:
        self.client_id: str = client_id
        self.broker: str = broker
        self.user: str = user
        self.password: str = password
        self.client: Optional[MQTTClient] = None
        self.failed_attempts: int = 0
        self.reconnects: int = 0
        self.current_backoff: float = initial_backoff_secs
        self.last_disconnect_reason: str = ""

        self.master_avail_topic: str = (
            f"homeassistant/sensor/{self.client_id}/availability"
        )
        self.relay_state_topic: str = (
            f"homeassistant/switch/{self.client_id}_relay/state"
        )
        self.relay_cmd_topic: str = (
            f"homeassistant/switch/{self.client_id}_relay/set"
        )
        self.ota_cmd_topic: str = (
            f"homeassistant/button/{self.client_id}_ota/set"
        )
        self.heater_cmd_topic: str = (
            f"homeassistant/button/{self.client_id}_heater/set"
        )
        self.efficiency_state_topic: str = (
            f"homeassistant/sensor/{self.client_id}_efficiency/state"
        )
        self.efficiency_avail_topic: str = (
            f"homeassistant/sensor/{self.client_id}_efficiency/availability"
        )
        self.extract_efficiency_state_topic: str = (
            f"homeassistant/sensor/{self.client_id}_extract_efficiency/state"
        )
        self.extract_efficiency_avail_topic: str = (
            f"homeassistant/sensor/{self.client_id}_extract_efficiency/availability"
        )
        self.condensation_state_topic: str = (
            f"homeassistant/sensor/{self.client_id}_condensation/state"
        )
        self.condensation_avail_topic: str = (
            f"homeassistant/sensor/{self.client_id}_condensation/availability"
        )

    def _close_client(self) -> None:
        """Safely close the underlying MQTT socket before clearing the client."""
        if self.client is not None:
            # Close the underlying socket if present to avoid leaking lwIP descriptors
            if hasattr(self.client, "sock") and self.client.sock is not None:
                try:
                    self.client.sock.close()
                except OSError:
                    pass
            self.client = None

    def _parse_oserror(self, err: Exception) -> str:
        """Map OS exception codes to human readable disconnection reasons."""
        if isinstance(err, OSError) and len(err.args) > 0:
            err_code = err.args[0]
            if err_code == 104:
                return "TCP Connection Reset (Broker Shutdown)"
            elif err_code == 110:
                return "TCP Timeout"
            elif err_code == 113:
                return "No Route to Host"
            elif err_code == 32:
                return "Broken Pipe"
            elif err_code == -1:
                return "Socket Connect Failed"
            else:
                return f"OSError {err_code}"
        return f"{type(err).__name__}: {err}"

    async def maintain_connection(self) -> bool:
        """Maintain robust network and MQTT connectivity using exponential backoff."""
        global system_status, last_reset_reason
        wlan: network.WLAN = network.WLAN(network.STA_IF)
        wlan.active(True)

        if wlan.isconnected() and self.client is not None:
            return True

        if not system_status.startswith("recovered"):
            system_status = "nominal - connecting wifi"

        if not wlan.isconnected():
            wlan.connect(secrets.wifiSsid, secrets.wifiPassword)
            for _ in range(10):
                if wlan.isconnected():
                    break
                if watchdog is not None:
                    watchdog.feed()
                await asyncio.sleep(1)

            if not wlan.isconnected():
                self.last_disconnect_reason = "WiFi association timeout"

        if wlan.isconnected():
            try:
                if not system_status.startswith("recovered"):
                    system_status = "nominal - connecting mqtt"

                unique_id: str = self.client_id + "_" + device_serial
                self.client = MQTTClient(
                    unique_id,
                    self.broker,
                    user=self.user,
                    password=self.password,
                    keepalive=heartbeat_interval_secs
                    + mqtt_keepalive_grace_secs,
                )

                lwt_topic_bytes: bytes = self.master_avail_topic.encode(
                    "utf-8"
                )
                self.client.set_last_will(
                    lwt_topic_bytes, b"offline", retain=True
                )

                pre_sock: socket.socket = socket.socket(
                    socket.AF_INET, socket.SOCK_STREAM
                )
                pre_sock.settimeout(5.0)
                try:
                    addr: Tuple = socket.getaddrinfo(self.broker, 1883)[0][-1]
                    pre_sock.connect(addr)
                except OSError as pre_flight_err:
                    self.last_disconnect_reason = (
                        f"Pre-flight: {self._parse_oserror(pre_flight_err)}"
                    )
                    raise MQTTException(
                        "Broker unreachable during TCP pre-flight check"
                    ) from pre_flight_err
                finally:
                    pre_sock.close()

                self.client.connect()

                if (
                    hasattr(self.client, "sock")
                    and self.client.sock is not None
                ):
                    self.client.sock.settimeout(5.0)

                # Treat a failed online publish as a failed connection attempt
                if not self.publish(
                    self.master_avail_topic, "online", retain=True
                ):
                    raise MQTTException(
                        "Failed to publish master availability"
                    )

                self.reconnects += 1
                self.failed_attempts = 0
                self.current_backoff = initial_backoff_secs

                if self.last_disconnect_reason:
                    # Overload the global last_reset_reason with the disconnect cause
                    last_reset_reason = self.last_disconnect_reason
                    system_status = f"recovered - {self.last_disconnect_reason}"
                    self.last_disconnect_reason = ""
                else:
                    system_status = "nominal - mainloop"

                return True
            except (OSError, MQTTException) as err:
                if not self.last_disconnect_reason:
                    self.last_disconnect_reason = (
                        f"Connect: {self._parse_oserror(err)}"
                    )
                print(f"MQTT connection failed: {err}")
                self._close_client()

        self.failed_attempts += 1
        if not system_status.startswith("recovered"):
            system_status = (
                f"error - network ({self.failed_attempts}/{max_failed_attempts})"
            )

        sleep_steps: int = int(self.current_backoff)
        for _ in range(max(1, sleep_steps)):
            if watchdog is not None:
                watchdog.feed()
            await asyncio.sleep(1)

        self.current_backoff = min(
            self.current_backoff * 2.0, max_backoff_secs
        )

        if self.failed_attempts >= max_failed_attempts:
            system_status = "error - max network retries, rebooting"
            print(system_status)
            time.sleep(1)
            machine.reset()

        return False

    def publish(
        self, topic: str, payload_data: Any, retain: bool = True
    ) -> bool:
        """Publish data payload to specified MQTT topic."""
        if self.client is None:
            return False
        try:
            t_bytes: bytes = topic.encode("utf-8")
            p_bytes: bytes = (
                json.dumps(payload_data).encode("utf-8")
                if isinstance(payload_data, dict)
                else str(payload_data).encode("utf-8")
            )
            self.client.publish(t_bytes, p_bytes, retain=retain)
            return True
        except (OSError, MQTTException) as err:
            self.last_disconnect_reason = (
                f"Publish Drop: {self._parse_oserror(err)}"
            )
            print(
                f"MQTT publish error to {topic}: {self.last_disconnect_reason}"
            )
            self._close_client()
            return False

    def check_messages(self) -> None:
        """Check for incoming MQTT messages."""
        if self.client:
            try:
                self.client.check_msg()
            except (OSError, MQTTException) as err:
                self.last_disconnect_reason = (
                    f"Receive Drop: {self._parse_oserror(err)}"
                )
                print(f"MQTT check_msg error: {self.last_disconnect_reason}")
                self._close_client()

    def send_discovery(self) -> bool:
        """Send Home Assistant MQTT discovery configuration.

        Returns False immediately if any publish fails so discovery retries
        cleanly on the next reconnect.
        """
        try:
            device_info: Dict[str, Any] = {
                "identifiers": [self.client_id, device_serial],
                "name": "MVHR Monitor",
                "model": "Raspberry Pi Pico 2 W",
                "sw_version": app_version,
                "serial_number": device_serial,
            }

            switch_config_topic: str = (
                f"homeassistant/switch/{self.client_id}_relay/config"
            )
            switch_payload: Dict[str, Any] = {
                "name": "Boost",
                "unique_id": f"{self.client_id}_{device_serial}_relay",
                "command_topic": self.relay_cmd_topic,
                "state_topic": self.relay_state_topic,
                "availability_topic": self.master_avail_topic,
                "device": device_info,
            }
            if not self.publish(switch_config_topic, switch_payload):
                return False
            time.sleep(0.1)

            ota_config_topic: str = (
                f"homeassistant/button/{self.client_id}_ota/config"
            )
            ota_payload: Dict[str, Any] = {
                "name": "Update Firmware",
                "unique_id": f"{self.client_id}_{device_serial}_ota",
                "command_topic": self.ota_cmd_topic,
                "device_class": "update",
                "availability_topic": self.master_avail_topic,
                "device": device_info,
            }
            if not self.publish(ota_config_topic, ota_payload):
                return False
            time.sleep(0.1)

            heater_config_topic: str = (
                f"homeassistant/button/{self.client_id}_heater/config"
            )
            heater_payload: Dict[str, Any] = {
                "name": "Heat Sensors",
                "unique_id": f"{self.client_id}_{device_serial}_heater",
                "command_topic": self.heater_cmd_topic,
                "availability_topic": self.master_avail_topic,
                "device": device_info,
            }
            if not self.publish(heater_config_topic, heater_payload):
                return False
            time.sleep(0.1)

            for channel, info in active_ducts.items():
                duct_id: str = info["id"]
                duct_name: str = info["name"]

                for measure_type, d_class, unit in [
                    ("temperature", "temperature", "°C"),
                    ("humidity", "humidity", "%"),
                ]:
                    key_suffix: str = (
                        "T" if measure_type == "temperature" else "H"
                    )
                    config_topic: str = (
                        f"homeassistant/sensor/{self.client_id}_{duct_id}_{key_suffix}/config"
                    )
                    payload: Dict[str, Any] = {
                        "name": f"{duct_name} {'Temperature' if measure_type == 'temperature' else 'Humidity'}",
                        "unique_id": f"{self.client_id}_{device_serial}_{duct_id}_{key_suffix}",
                        "state_topic": f"homeassistant/sensor/{self.client_id}_{duct_id}/state",
                        "availability": [
                            {"topic": self.master_avail_topic},
                            {
                                "topic": f"homeassistant/sensor/{self.client_id}_{duct_id}/availability"
                            },
                        ],
                        "availability_mode": "all",
                        "value_template": f"{{{{ value_json.{measure_type} }}}}",
                        "device_class": d_class,
                        "unit_of_measurement": unit,
                        "state_class": "measurement",
                        "device": device_info,
                    }
                    if not self.publish(config_topic, payload):
                        return False
                    time.sleep(0.1)

            # Register Heat Exchanger Efficiency Sensor (supply side)
            eff_config_topic: str = (
                f"homeassistant/sensor/{self.client_id}_efficiency/config"
            )
            eff_payload: Dict[str, Any] = {
                "name": "Heat Exchanger Efficiency",
                "unique_id": f"{self.client_id}_{device_serial}_efficiency",
                "state_topic": self.efficiency_state_topic,
                "availability": [
                    {"topic": self.master_avail_topic},
                    {"topic": self.efficiency_avail_topic},
                ],
                "availability_mode": "all",
                "value_template": "{{ value_json.efficiency }}",
                "unit_of_measurement": "%",
                "state_class": "measurement",
                "device": device_info,
            }
            if not self.publish(eff_config_topic, eff_payload):
                return False
            time.sleep(0.1)

            # Register Extract Heat Exchanger Efficiency Sensor
            ext_eff_config_topic: str = (
                f"homeassistant/sensor/{self.client_id}_extract_efficiency/config"
            )
            ext_eff_payload: Dict[str, Any] = {
                "name": "Extract Heat Exchanger Efficiency",
                "unique_id": f"{self.client_id}_{device_serial}_extract_efficiency",
                "state_topic": self.extract_efficiency_state_topic,
                "availability": [
                    {"topic": self.master_avail_topic},
                    {"topic": self.extract_efficiency_avail_topic},
                ],
                "availability_mode": "all",
                "value_template": "{{ value_json.extract_efficiency }}",
                "unit_of_measurement": "%",
                "state_class": "measurement",
                "device": device_info,
            }
            if not self.publish(ext_eff_config_topic, ext_eff_payload):
                return False
            time.sleep(0.1)

            # Register Condensation Drop Sensor (no device_class because deltas can go negative)
            cond_config_topic: str = (
                f"homeassistant/sensor/{self.client_id}_condensation/config"
            )
            cond_payload: Dict[str, Any] = {
                "name": "Condensation Drop",
                "unique_id": f"{self.client_id}_{device_serial}_condensation",
                "state_topic": self.condensation_state_topic,
                "availability": [
                    {"topic": self.master_avail_topic},
                    {"topic": self.condensation_avail_topic},
                ],
                "availability_mode": "all",
                "value_template": "{{ value_json.condensation_drop }}",
                "unit_of_measurement": "g/m³",
                "state_class": "measurement",
                "device": device_info,
            }
            if not self.publish(cond_config_topic, cond_payload):
                return False
            time.sleep(0.1)

            sys_sensors: List[Tuple] = [
                (
                    "pico_temp",
                    "Internal CPU Temp",
                    "temperature",
                    "°C",
                    "measurement",
                ),
                (
                    "rssi",
                    "Signal Strength",
                    "signal_strength",
                    "dBm",
                    "measurement",
                ),
                ("uptime", "Uptime", "duration", "s", None),
                ("version", "Firmware Version", None, None, None),
                ("reconnects", "Reconnect Count", None, None, None),
                ("last_reset", "Last Reset Reason", None, None, None),
                ("crash_log", "Crash Log", None, None, None),
                ("status", "System Status", None, None, None),
            ]

            for key, name, d_class, unit, s_class in sys_sensors:
                topic = f"homeassistant/sensor/{self.client_id}_{key}/config"
                payload = {
                    "name": name,
                    "unique_id": f"{self.client_id}_{device_serial}_{key}",
                    "state_topic": f"homeassistant/sensor/{self.client_id}_sys/state",
                    "availability_topic": self.master_avail_topic,
                    "value_template": f"{{{{ value_json.{key} }}}}",
                    "entity_category": "diagnostic",
                    "device": device_info,
                }
                if d_class:
                    payload["device_class"] = d_class
                if unit:
                    payload["unit_of_measurement"] = unit
                if s_class:
                    payload["state_class"] = s_class
                if not self.publish(topic, payload):
                    return False
                time.sleep(0.1)

            return True
        except (OSError, ValueError) as err:
            print(f"Discovery error: {err}")
            return False


# ==========================================
# 3. THE MAIN LOOP & ASYNC TASKS
# ==========================================
def _build_sys_payload(network_controller: NetworkManager) -> Dict[str, Any]:
    """Build standard system telemetry payload for heater status updates."""
    internal_volts: float = internal_temp_sensor.read_u16() * (3.3 / 65535)
    pico_temp_c: float = round(27 - (internal_volts - 0.706) / 0.001721, 1)
    return {
        "pico_temp": pico_temp_c,
        "rssi": get_rssi(),
        "uptime": time.time() - system_start_time_secs,
        "version": app_version,
        "reconnects": network_controller.reconnects,
        "last_reset": last_reset_reason,
        "crash_log": last_crash_log,
        "status": system_status,
    }


async def run_heater_cycle(
    mux: I2CMultiplexer,
    sensor: SHT45,
    network_controller: NetworkManager,
) -> bool:
    """Heat all active SHT45 sensors sequentially and pause duct publishing."""
    global system_status, last_published_status, heater_requested, heater_active

    # Block re-entrant button presses while heating or cooling down
    heater_active = True
    heater_requested = False
    failed_ducts: List[str] = []
    sys_topic: str = f"homeassistant/sensor/{client_id}_sys/state"

    try:
        system_status = "nominal - heating sensors"
        print(system_status)
        if network_controller.publish(
            sys_topic, _build_sys_payload(network_controller)
        ):
            last_published_status = system_status

        # Pulse one multiplexer channel at a time to stay inside WDT margins
        for channel, info in active_ducts.items():
            if watchdog is not None:
                watchdog.feed()
            duct_name: str = info["name"]
            try:
                mux.select_channel(channel)
                heated_t, heated_h = await sensor.run_heater(
                    command=heater_command,
                    wait_ms=heater_pulse_wait_ms,
                )
                print(
                    f"Heated {duct_name}: {heated_t} C, {heated_h}% RH (discarded)"
                )
                # Clear median buffers so post-cooldown reads publish fresh
                info["history_t"].clear()
                info["history_h"].clear()
            except (MultiplexerError, SensorReadError, OSError, ValueError) as err:
                failed_ducts.append(duct_name)
                print(f"Heater failed for {duct_name}: {err}")

            if watchdog is not None:
                watchdog.feed()
            await asyncio.sleep_ms(100)

        # Pause duct and derived reads/publishing while sensors cool to duct air temp
        system_status = f"nominal - heater cooldown ({heater_cooldown_secs}s)"
        print(system_status)
        if network_controller.publish(
            sys_topic, _build_sys_payload(network_controller)
        ):
            last_published_status = system_status

        for _ in range(max(0, heater_cooldown_secs)):
            if watchdog is not None:
                watchdog.feed()
            # Keep MQTT alive and handle Boost relay commands during cooldown
            network_controller.check_messages()
            await asyncio.sleep(1)

        if failed_ducts:
            system_status = f"error - heater failed: {', '.join(failed_ducts)}"
            print(system_status)
            if network_controller.publish(
                sys_topic, _build_sys_payload(network_controller)
            ):
                last_published_status = system_status
            return False

        system_status = "nominal - heater complete"
        print(system_status)
        if network_controller.publish(
            sys_topic, _build_sys_payload(network_controller)
        ):
            last_published_status = system_status
        return True
    finally:
        heater_active = False
        heater_requested = False


async def main() -> None:
    global system_status, last_published_status, force_sensor_publish, watchdog, last_crash_log

    watchdog = machine.WDT(timeout=watchdog_timeout_ms)

    i2c = machine.SoftI2C(
        scl=machine.Pin(i2c_scl_pin),
        sda=machine.Pin(i2c_sda_pin),
        freq=400000,
    )

    reset_pin: machine.Pin = machine.Pin(mux_reset_pin_num, machine.Pin.OUT)
    relay_pin: machine.Pin = machine.Pin(relay_pin_num, machine.Pin.OUT)
    led_pin: machine.Pin = machine.Pin("LED", machine.Pin.OUT)

    relay_pin.value(0)
    led_pin.value(0)

    await reset_multiplexer(reset_pin)

    mux: I2CMultiplexer = I2CMultiplexer(i2c)
    sensor: SHT45 = SHT45(i2c)
    network_controller: NetworkManager = NetworkManager(
        client_id, secrets.mqttBroker, secrets.mqttUser, secrets.mqttPassword
    )

    def sub_cb(topic: bytes, msg: bytes) -> None:
        global system_status, heater_requested
        topic_str: str = topic.decode("utf-8")
        msg_str: str = msg.decode("utf-8")

        if topic_str == network_controller.relay_cmd_topic:
            if msg_str.upper() == "ON":
                relay_pin.value(1)
                network_controller.publish(
                    network_controller.relay_state_topic, "ON", retain=True
                )
            elif msg_str.upper() == "OFF":
                relay_pin.value(0)
                network_controller.publish(
                    network_controller.relay_state_topic, "OFF", retain=True
                )

        elif topic_str == network_controller.ota_cmd_topic:
            if msg_str.upper() == "PRESS":
                try:
                    internal_volts = internal_temp_sensor.read_u16() * (
                        3.3 / 65535
                    )
                    pico_temp_c = round(
                        27 - (internal_volts - 0.706) / 0.001721, 1
                    )
                    sys_data: Dict[str, Any] = {
                        "pico_temp": pico_temp_c,
                        "rssi": get_rssi(),
                        "uptime": time.time() - system_start_time_secs,
                        "version": app_version,
                        "reconnects": network_controller.reconnects,
                        "last_reset": last_reset_reason,
                        "crash_log": last_crash_log,
                    }

                    system_status = "nominal - ota initiating"
                    sys_data["status"] = system_status
                    network_controller.publish(
                        f"homeassistant/sensor/{client_id}_sys/state", sys_data
                    )

                    # Flag OTA so boot.py rolls back if the new main.py fails on startup
                    with open("/ota_pending.flag", "w") as f:
                        f.write("pending")

                    try:
                        os.remove("/main_backup.py")
                    except OSError:
                        pass

                    os.rename("/main.py", "/main_backup.py")

                    system_status = "nominal - ota downloading"
                    sys_data["status"] = system_status
                    network_controller.publish(
                        f"homeassistant/sensor/{client_id}_sys/state", sys_data
                    )

                    # Feed watchdog immediately before blocking OTA HTTP downloads
                    if watchdog is not None:
                        watchdog.feed()

                    # Explicit ignore list overrides config.json in ugit v2.1.0
                    ugit.pull_all(
                        isconnected=True,
                        ignore=[
                            "/README.md",
                            "/haAlert.yaml",
                            "/mvhr-trigger.yaml",
                            "/mvhr-efficiency-alert.yaml",
                            "/mvhrShowerBoost.yaml",
                            "/humidity-review.csv",
                            "/secrets.py",
                            "/secrets_example.py",
                            "/config.json",
                            "/main_backup.py",
                            "/ota_pending.flag",
                            "/fatal_crash.log",
                            "/LICENSE",
                            "/.gitignore",
                        ],
                    )

                    try:
                        with open("/ugit_log.txt", "r") as log_file:
                            log_lines: List[str] = log_file.readlines()

                        updated_files: List[str] = []
                        for line in log_lines:
                            clean_line: str = line.strip()
                            if (
                                "updated" in clean_line
                                or "downloaded" in clean_line
                            ):
                                parts: List[str] = clean_line.split(" ")
                                if parts:
                                    file_name: str = parts[0].lstrip("/")
                                    if file_name not in updated_files:
                                        updated_files.append(file_name)

                        if updated_files:
                            system_status = f"nominal - ota files: {', '.join(updated_files)}"
                        else:
                            system_status = "nominal - ota no files changed"

                        sys_data["status"] = system_status
                        network_controller.publish(
                            f"homeassistant/sensor/{client_id}_sys/state",
                            sys_data,
                        )
                        feed_sleep(2)

                    except OSError:
                        pass

                    # Keep /ota_pending.flag on disk until the new firmware confirms boot
                    system_status = "nominal - ota complete, rebooting"
                    sys_data["status"] = system_status
                    network_controller.publish(
                        f"homeassistant/sensor/{client_id}_sys/state", sys_data
                    )
                    feed_sleep(1)
                    machine.reset()

                except Exception as e:
                    system_status = f"error - ota failed: {e}"
                    sys_data["status"] = system_status
                    network_controller.publish(
                        f"homeassistant/sensor/{client_id}_sys/state", sys_data
                    )
                    try:
                        os.rename("/main_backup.py", "/main.py")
                        os.remove("/ota_pending.flag")
                    except OSError:
                        pass
                    feed_sleep(2)
                    machine.reset()

        elif topic_str == network_controller.heater_cmd_topic:
            if msg_str.upper() == "PRESS":
                # Defer async heating to main loop to avoid blocking MQTT or WDT
                if not heater_active:
                    heater_requested = True
                    print("Manual sensor heater cycle queued")
                else:
                    print("Sensor heater cycle already active; ignoring press")

    discovery_sent: bool = False
    last_discovery_reconnect: int = -1
    ota_flag_cleared: bool = False
    last_heartbeat_time_secs: float = 0
    last_loop_success_secs: float = time.time()
    last_heater_time_secs: float = time.time()
    last_efficiency: float = -999.0
    last_eff_avail: str = "unknown"
    last_extract_efficiency: float = -999.0
    last_extract_eff_avail: str = "unknown"
    last_condensation: float = -999.0
    last_cond_avail: str = "unknown"

    while True:
        if watchdog is not None:
            watchdog.feed()
        now_secs = time.time()

        if network_controller.client is not None and (
            now_secs - last_loop_success_secs > 120
        ):
            system_status = "error - main loop deadlock, forcing reset"
            print(system_status)
            time.sleep(1)
            machine.reset()

        if not await network_controller.maintain_connection():
            discovery_sent = False
            last_loop_success_secs = now_secs
            await asyncio.sleep(2)
            continue

        # Reset discovery whenever maintain_connection creates a new MQTTClient session
        if (
            network_controller.client is not None
            and network_controller.reconnects != last_discovery_reconnect
        ):
            discovery_sent = False

        if network_controller.client and not discovery_sent:
            try:
                network_controller.client.set_callback(sub_cb)

                network_controller.client.subscribe(
                    network_controller.relay_cmd_topic.encode("utf-8")
                )
                network_controller.client.subscribe(
                    network_controller.ota_cmd_topic.encode("utf-8")
                )
                network_controller.client.subscribe(
                    network_controller.heater_cmd_topic.encode("utf-8")
                )
            except (OSError, MQTTException) as err:
                network_controller.last_disconnect_reason = (
                    f"Subscribe Drop: {network_controller._parse_oserror(err)}"
                )
                print(
                    f"MQTT subscribe error: {network_controller.last_disconnect_reason}"
                )
                network_controller._close_client()
                discovery_sent = False
                last_loop_success_secs = now_secs
                await asyncio.sleep(2)
                continue

            if network_controller.send_discovery():
                discovery_sent = True
                last_discovery_reconnect = network_controller.reconnects
                current_state: str = (
                    "ON" if relay_pin.value() == 1 else "OFF"
                )
                network_controller.publish(
                    network_controller.relay_state_topic,
                    current_state,
                    retain=True,
                )
                last_heartbeat_time_secs = now_secs - heartbeat_interval_secs

        network_controller.check_messages()

        force_heartbeat = (
            now_secs - last_heartbeat_time_secs >= heartbeat_interval_secs
        )
        status_changed = system_status != last_published_status

        if (
            force_heartbeat or status_changed
        ) and network_controller.client is not None:
            internal_volts = internal_temp_sensor.read_u16() * (3.3 / 65535)
            pico_temp_c = round(27 - (internal_volts - 0.706) / 0.001721, 1)

            sys_data = {
                "pico_temp": pico_temp_c,
                "rssi": get_rssi(),
                "uptime": time.time() - system_start_time_secs,
                "version": app_version,
                "reconnects": network_controller.reconnects,
                "last_reset": last_reset_reason,
                "crash_log": last_crash_log,
                "status": system_status,
            }

            if network_controller.publish(
                f"homeassistant/sensor/{client_id}_sys/state", sys_data
            ):
                if last_crash_log:
                    try:
                        os.remove("/fatal_crash.log")
                        last_crash_log = ""
                    except OSError:
                        pass

                # Clear OTA rollback flag once discovery and first heartbeat succeed
                if discovery_sent and not ota_flag_cleared:
                    try:
                        os.remove("/ota_pending.flag")
                    except OSError:
                        pass
                    ota_flag_cleared = True

                last_published_status = system_status

                if system_status.startswith("recovered"):
                    system_status = "nominal - mainloop"
                    await asyncio.sleep(
                        2
                    )  # Give HA time to process the logbook entry

            if force_heartbeat:
                force_sensor_publish = True
                last_heartbeat_time_secs = now_secs

        heater_due: bool = (
            heater_interval_hours > 0
            and (now_secs - last_heater_time_secs)
            >= (heater_interval_hours * 3600.0)
        )
        if heater_requested or heater_due:
            await run_heater_cycle(mux, sensor, network_controller)
            now_secs = time.time()
            last_heater_time_secs = now_secs
            last_loop_success_secs = now_secs
            # Force immediate publish of fresh post-cooldown duct and derived readings
            force_sensor_publish = True

        bus_fault_detected: bool = False
        offline_ducts: List[str] = []

        for channel, info in active_ducts.items():
            if watchdog is not None:
                watchdog.feed()
            duct_id: str = info["id"]
            duct_name: str = info["name"]
            try:
                try:
                    mux.select_channel(channel)
                except MultiplexerError:
                    bus_fault_detected = True
                    raise

                try:
                    temp, humidity = await sensor.read_temp_humidity()
                except SensorReadError as err:
                    print(f"Sensor read error on {duct_name}: {err}")
                    info["fail_count"] += 1
                    if (
                        info["fail_count"] >= 3
                        and info["last_avail"] != "offline"
                    ):
                        network_controller.publish(
                            f"homeassistant/sensor/{client_id}_{duct_id}/availability",
                            "offline",
                        )
                        info["last_avail"] = "offline"

                    if info["fail_count"] >= 3:
                        offline_ducts.append(duct_name)
                    continue

                await flash_led(led_pin)
                info["fail_count"] = 0

                info["history_t"].append(temp)
                if len(info["history_t"]) > 3:
                    info["history_t"].pop(0)
                sorted_t = sorted(info["history_t"])
                filtered_t = (
                    sorted_t[1] if len(sorted_t) == 3 else sorted_t[-1]
                )

                info["history_h"].append(humidity)
                if len(info["history_h"]) > 3:
                    info["history_h"].pop(0)
                sorted_h = sorted(info["history_h"])
                filtered_h = (
                    sorted_h[1] if len(sorted_h) == 3 else sorted_h[-1]
                )

                # Store live filtered readings for efficiency and condensation calculations
                info["curr_temp"] = filtered_t
                info["curr_hum"] = filtered_h

                current_avail = "online"

                if (
                    force_sensor_publish
                    or current_avail != info["last_avail"]
                ):
                    network_controller.publish(
                        f"homeassistant/sensor/{client_id}_{duct_id}/availability",
                        current_avail,
                    )
                    info["last_avail"] = current_avail

                if current_avail == "online":
                    t_changed = (
                        abs(filtered_t - info["last_temp"])
                        >= sensor_change_threshold_t
                    )
                    h_changed = (
                        abs(filtered_h - info["last_hum"])
                        >= sensor_change_threshold_h
                    )

                    if force_sensor_publish or t_changed or h_changed:
                        payload: Dict[str, float] = {
                            "temperature": filtered_t,
                            "humidity": filtered_h,
                        }
                        topic: str = (
                            f"homeassistant/sensor/{client_id}_{duct_id}/state"
                        )
                        network_controller.publish(topic, payload)
                        info["last_temp"] = filtered_t
                        info["last_hum"] = filtered_h

            except MultiplexerError:
                pass
            except (SensorReadError, OSError):
                pass

            if info["fail_count"] >= 3 or info["last_avail"] == "offline":
                if duct_name not in offline_ducts:
                    offline_ducts.append(duct_name)

            await asyncio.sleep(0.1)

        intake_info: Dict[str, Any] = active_ducts[2]
        supply_info: Dict[str, Any] = active_ducts[3]
        extract_info: Dict[str, Any] = active_ducts[4]
        exhaust_info: Dict[str, Any] = active_ducts[5]

        # Calculate and publish supply-side heat exchanger efficiency
        if (
            intake_info["last_avail"] == "online"
            and supply_info["last_avail"] == "online"
            and extract_info["last_avail"] == "online"
        ):
            efficiency: Optional[float] = calculate_mvhr_efficiency(
                supply_temp=supply_info["curr_temp"],
                extract_temp=extract_info["curr_temp"],
                intake_temp=intake_info["curr_temp"],
            )
        else:
            efficiency = None

        eff_avail: str = "online" if efficiency is not None else "offline"
        eff_avail_changed: bool = eff_avail != last_eff_avail

        if force_sensor_publish or eff_avail_changed:
            if network_controller.publish(
                network_controller.efficiency_avail_topic,
                eff_avail,
            ):
                last_eff_avail = eff_avail

        if efficiency is not None:
            eff_changed: bool = (
                abs(efficiency - last_efficiency)
                >= efficiency_change_threshold_pct
            )
            if force_sensor_publish or eff_avail_changed or eff_changed:
                eff_payload: Dict[str, float] = {"efficiency": efficiency}
                if network_controller.publish(
                    network_controller.efficiency_state_topic, eff_payload
                ):
                    last_efficiency = efficiency

        # Calculate and publish extract-side heat exchanger efficiency
        if (
            intake_info["last_avail"] == "online"
            and extract_info["last_avail"] == "online"
            and exhaust_info["last_avail"] == "online"
        ):
            extract_efficiency: Optional[float] = (
                calculate_mvhr_extract_efficiency(
                    extract_temp=extract_info["curr_temp"],
                    exhaust_temp=exhaust_info["curr_temp"],
                    intake_temp=intake_info["curr_temp"],
                )
            )
        else:
            extract_efficiency = None

        ext_eff_avail: str = (
            "online" if extract_efficiency is not None else "offline"
        )
        ext_eff_avail_changed: bool = ext_eff_avail != last_extract_eff_avail

        if force_sensor_publish or ext_eff_avail_changed:
            if network_controller.publish(
                network_controller.extract_efficiency_avail_topic,
                ext_eff_avail,
            ):
                last_extract_eff_avail = ext_eff_avail

        if extract_efficiency is not None:
            ext_eff_changed: bool = (
                abs(extract_efficiency - last_extract_efficiency)
                >= efficiency_change_threshold_pct
            )
            if (
                force_sensor_publish
                or ext_eff_avail_changed
                or ext_eff_changed
            ):
                ext_eff_payload: Dict[str, float] = {
                    "extract_efficiency": extract_efficiency
                }
                if network_controller.publish(
                    network_controller.extract_efficiency_state_topic,
                    ext_eff_payload,
                ):
                    last_extract_efficiency = extract_efficiency

        # Calculate and publish condensation drop (g/m³ removed per m³ of extract air)
        if (
            extract_info["last_avail"] == "online"
            and exhaust_info["last_avail"] == "online"
        ):
            condensation_drop: Optional[float] = calculate_condensation_drop(
                extract_temp=extract_info["curr_temp"],
                extract_hum=extract_info["curr_hum"],
                exhaust_temp=exhaust_info["curr_temp"],
                exhaust_hum=exhaust_info["curr_hum"],
            )
        else:
            condensation_drop = None

        cond_avail: str = (
            "online" if condensation_drop is not None else "offline"
        )
        cond_avail_changed: bool = cond_avail != last_cond_avail

        if force_sensor_publish or cond_avail_changed:
            if network_controller.publish(
                network_controller.condensation_avail_topic,
                cond_avail,
            ):
                last_cond_avail = cond_avail

        if condensation_drop is not None:
            cond_changed: bool = (
                abs(condensation_drop - last_condensation)
                >= condensation_change_threshold_gm3
            )
            if force_sensor_publish or cond_avail_changed or cond_changed:
                cond_payload: Dict[str, float] = {
                    "condensation_drop": condensation_drop
                }
                if network_controller.publish(
                    network_controller.condensation_state_topic, cond_payload
                ):
                    last_condensation = condensation_drop

        if bus_fault_detected:
            system_status = "error - i2c multiplexer error"
        elif offline_ducts:
            system_status = f"error - missing: {', '.join(offline_ducts)}"
        else:
            if not system_status.startswith("recovered"):
                system_status = "nominal - mainloop"

        force_sensor_publish = False
        last_loop_success_secs = now_secs

        await asyncio.sleep(2)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        try:
            with open("/fatal_crash.log", "w") as crash_file:
                sys.print_exception(exc, crash_file)
        except OSError:
            pass
        time.sleep(1)
        machine.reset()

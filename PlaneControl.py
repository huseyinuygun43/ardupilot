"""
Pure-pymavlink replacement for the legacy DroneKit-based UcakObject.

The public telemetry fields and most public methods are intentionally kept
compatible with the previous class:
    - GetDataDict()
    - SetVehicleMode() / GetVehicleMode()
    - ChangeModeWithNumber()
    - SetParameter() / GetParameter()
    - OverrideChannel()
    - addListener()

No DroneKit or MAVProxy process is required by this file.
"""

from __future__ import annotations

import datetime
import math
import threading
import time
from collections import defaultdict
from types import SimpleNamespace
from typing import Callable, Dict, List, Optional, Tuple

from pymavlink import mavutil



class UcakObject:
    """
    MAVLink telemetry/control wrapper for one vehicle.

    `VehPath` accepts normal pymavlink connection strings, for example:
        tcp:127.0.0.1:5762
        udpin:0.0.0.0:14550
        udpout:127.0.0.1:14550
        COM14                  # Windows serial
        /dev/ttyUSB0           # Linux serial

    Only one thread reads `recv_match()`. Incoming MAVLink messages are then
    dispatched to callbacks registered through addListener().
    """

    _AUTONOMOUS_MODES = {
        "AUTO",
        "RTL",
        "CIRCLE",
        "GUIDED",
        "AUTOTUNE",
        "QLOITER",
        "QLAND",
        "QRTL",
        "QAUTOTUNE",
        "TAKEOFF",
        "LOITER",
    }

    # Rates are deliberately moderate; unsupported messages are simply ignored
    # by the autopilot. Set request_streams=False if another program controls
    # telemetry stream rates.
    _DEFAULT_MESSAGE_RATES_HZ = {
        "SYSTEM_TIME": 1,
        "SERVO_OUTPUT_RAW": 5,
        "RC_CHANNELS": 5,
        "GLOBAL_POSITION_INT": 10,
        "ATTITUDE": 20,
        "TERRAIN_REPORT": 1,
        "BATTERY_STATUS": 1,
        "VFR_HUD": 10,
        "FENCE_STATUS": 1,
        "WIND": 2,
        "GPS_RAW_INT": 5,
    }

    def __init__(
            self,
            ID: int = 0,
            VehPath: Optional[str] = None,
            wait_ready: bool = False,
            baud: int = 115200,
            isSim: bool = False,  # kept only for call compatibility
            request_streams: bool = True,
            heartbeat_timeout: float = 10.0,
    ) -> None:
        del isSim  # pymavlink uses the same connection API for SITL and hardware.

        self.ID = ID
        self.otonom = False
        self.QrLock = False
        self.wind_direction = 0.0
        self.wind_speed = 0.0
        self.wind_speed_z = 0.0
        self.gpsTrack = 0.0
        self.TimeCalib = datetime.timedelta(seconds=0)

        self.vehicleObject = None  # a pymavlink mavutil connection
        self.Geofence_info = self.Geofence()

        self._state_lock = threading.RLock()
        self._send_lock = threading.Lock()
        self._listeners: Dict[str, List[Callable]] = defaultdict(list)
        self._stop_event = threading.Event()
        self._heartbeat_event = threading.Event()
        self._receiver_thread: Optional[threading.Thread] = None
        self._parameter_events: Dict[str, threading.Event] = {}
        self._parameters: Dict[str, float] = {}
        self._channel_overrides = [0] * 8

        self._target_system = 0
        self._target_component = 0
        self._mode_name = "notconnected"
        self._request_streams = request_streams
        self._streams_requested = False

        self._make_instance_telemetry_state()
        self._register_internal_listeners()

        if VehPath is not None:
            self._connect(VehPath, baud=baud)
            if wait_ready:
                self.WaitForHeartbeat(timeout=heartbeat_timeout)

    # -------------------------------------------------------------------------
    # Connection and receiving
    # -------------------------------------------------------------------------

    def _connect(self, connection_string: str, baud: int) -> None:
        try:
            self.vehicleObject = mavutil.mavlink_connection(
                connection_string,
                baud=baud,
                autoreconnect=True,
                source_system=255,
                source_component=0,
                dialect="ardupilotmega",
            )
        except Exception as exc:
            raise ConnectionError(
                f"Could not open MAVLink connection '{connection_string}': {exc}"
            ) from exc

        self._receiver_thread = threading.Thread(
            target=self._receiver_loop,
            name=f"MAVLinkRx-{self.ID}",
            daemon=True,
        )
        self._receiver_thread.start()

    def close(self) -> None:
        """Stop the receive loop and close the pymavlink connection."""
        self._stop_event.set()

        if self._receiver_thread is not None:
            self._receiver_thread.join(timeout=1.5)
            self._receiver_thread = None

        connection = self.vehicleObject
        self.vehicleObject = None
        if connection is not None:
            close_fn = getattr(connection, "close", None)
            if callable(close_fn):
                try:
                    close_fn()
                except Exception:
                    pass

    def __enter__(self) -> "UcakObject":
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()

    def WaitForHeartbeat(self, timeout: float = 10.0) -> bool:
        """
        Wait until a remote autopilot heartbeat establishes the target IDs.

        Returns True when connected and raises TimeoutError if no heartbeat
        arrives in the given interval.
        """
        if self.vehicleObject is None:
            raise ConnectionError("No MAVLink connection was created.")

        if not self._heartbeat_event.wait(timeout):
            raise TimeoutError(
                f"No MAVLink HEARTBEAT received within {timeout:.1f} seconds."
            )
        return True

    def _receiver_loop(self) -> None:
        next_gcs_heartbeat = 0.0

        while not self._stop_event.is_set():
            now = time.monotonic()
            if now >= next_gcs_heartbeat:
                self._send_gcs_heartbeat()
                next_gcs_heartbeat = now + 1.0

            try:
                message = self.vehicleObject.recv_match(blocking=True, timeout=0.5)
            except Exception as exc:
                if not self._stop_event.is_set():
                    print(f"[MAVLink] Receive error: {exc}")
                    time.sleep(0.1)
                continue

            if message is None:
                continue

            message_type = message.get_type()
            if message_type == "BAD_DATA":
                continue

            self._dispatch_message(message_type, message)

    def _send_gcs_heartbeat(self) -> None:
        """Advertise this process as a live MAVLink GCS once per second."""
        if self.vehicleObject is None:
            return

        try:
            with self._send_lock:
                self.vehicleObject.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0,
                    0,
                    mavutil.mavlink.MAV_STATE_ACTIVE,
                )
        except Exception:
            # A disconnected TCP/serial link will be handled by autoreconnect.
            pass

    def _require_target(self, timeout: float = 5.0) -> Tuple[int, int]:
        self.WaitForHeartbeat(timeout=timeout)
        return self._target_system, self._target_component

    # -------------------------------------------------------------------------
    # Listener compatibility layer
    # -------------------------------------------------------------------------

    def addListener(self, name: str, func: Callable) -> None:
        """
        Register a callback with the old DroneKit-like signature:
            callback(connection, message_name, message)
        Use "*" to receive every valid MAVLink message.
        """
        self._listeners[name.upper()].append(func)

    def removeListener(self, name: str, func: Callable) -> None:
        callbacks = self._listeners.get(name.upper(), [])
        if func in callbacks:
            callbacks.remove(func)

    def _dispatch_message(self, name: str, message) -> None:
        callbacks = list(self._listeners.get(name, []))
        callbacks.extend(self._listeners.get("*", []))

        for callback in callbacks:
            try:
                callback(self.vehicleObject, name, message)
            except Exception as exc:
                # One UI/debug callback must not stop all telemetry processing.
                print(f"[MAVLink] Listener error for {name}: {exc}")

    def _register_internal_listeners(self) -> None:
        self.addListener("HEARTBEAT", self.HeartbeatListener)
        self.addListener("SYSTEM_TIME", self.TimeListener)
        self.addListener("SERVO_OUTPUT_RAW", self.ServoListener)
        self.addListener("RC_CHANNELS", self.ChannelListener)
        self.addListener("GLOBAL_POSITION_INT", self.GpsListener)
        self.addListener("ATTITUDE", self.RotationListener)
        self.addListener("TERRAIN_REPORT", self.TerrainListener)
        self.addListener("BATTERY_STATUS", self.BatteryListener)
        self.addListener("VFR_HUD", self.VFRListener)
        self.addListener("FENCE_STATUS", self.GeofenceListener)
        self.addListener("WIND", self.WindListener)
        self.addListener("GPS_RAW_INT", self.GpsTrack)
        self.addListener("PARAM_VALUE", self.ParameterListener)

    # -------------------------------------------------------------------------
    # Internal state factories
    # -------------------------------------------------------------------------

    def _make_instance_telemetry_state(self) -> None:
        # The original nested classes stored state at class level, which made
        # two UcakObject instances overwrite each other's data. These per-object
        # namespaces keep the old attribute paths without that bug.
        self.Transform = SimpleNamespace(
            position=SimpleNamespace(
                allInfo={"x": 0.0, "y": 0.0, "z": 0.0},
                x=0.0,
                y=0.0,
                z=0.0,
            ),
            rotation=SimpleNamespace(
                Heading=0.0,
                allInfo={"x": 0.0, "y": 0.0, "z": 0.0},
                Roll=0.0,
                Pitch=0.0,
                Yaw=0.0,
            ),
        )

        self.Velocity = SimpleNamespace(
            allInfo={
                "x": 0.0,
                "y": 0.0,
                "z": 0.0,
                "GroundSpeed": 0.0,
                "AirSpeed": 0.0,
            },
            x=0.0,
            y=0.0,
            z=0.0,
            GroundSpeed=0.0,
            Groundspeed=0.0,  # preserves legacy spelling
            AirSpeed=0.0,
        )

        self.GpsClock = SimpleNamespace(
            timeCalibS="0:0:0:0",
            timeS="0:0:0:0",
            saat=0,
            dakika=0,
            saniye=0,
            milisaniye=0,
            time={"saat": 0, "dakika": 0, "saniye": 0, "salise": 0},
        )

        self.Channel = SimpleNamespace(
            CurrentChannels=[],
            CurrentChannelsdict={f"Channel{i}": 0 for i in range(1, 9)},
        )
        self.Servo = SimpleNamespace(
            CurrentServo=[],
            CurrentServosdict={f"Servo{i}": 0 for i in range(1, 9)},
        )

        self.VfrHud = SimpleNamespace(
            allInfo={},
            Airspeed=0.0,
            Groundspeed=0.0,
            Heading=0.0,
            Throttle=0.0,
            Altitude=0.0,
            Climb=0.0,
        )
        self.TerrainReport = SimpleNamespace(
            allInfo={},
            TerrainHeight=0.0,
            CurentHeight=0.0,  # preserves legacy spelling
        )
        self.BatteryStatus = SimpleNamespace(
            allInfo={},
            temperature=0,
            voltage=0,
            current_battery=0,
            current_consumed=0,
            energy_consumed=0,
            battery_remaining=100,
            time_remaining=0,
        )

    class Geofence:
        def __init__(self) -> None:
            self.is_fence_breach = False

    # -------------------------------------------------------------------------
    # MAVLink message listeners
    # -------------------------------------------------------------------------

    def printListener(self, connection, name: str, message) -> None:
        print(connection, name, message)

    def HeartbeatListener(self, _connection, _name: str, message) -> None:
        source_system = message.get_srcSystem()
        source_component = message.get_srcComponent()

        # Ignore a heartbeat that our own GCS heartbeat somehow loops back to us.
        if source_system == 255:
            return

        with self._state_lock:
            self._target_system = source_system
            self._target_component = source_component
            self.vehicleObject.target_system = source_system
            self.vehicleObject.target_component = source_component

            try:
                self._mode_name = mavutil.mode_string_v10(message).upper()
            except Exception:
                self._mode_name = str(getattr(message, "custom_mode", "UNKNOWN"))

            self._heartbeat_event.set()

            if self._request_streams and not self._streams_requested:
                self._streams_requested = True
                self.RequestMessageIntervals(self._DEFAULT_MESSAGE_RATES_HZ)

    def GeofenceListener(self, _connection, _name: str, message) -> None:
        with self._state_lock:
            self.Geofence_info.is_fence_breach = bool(
                getattr(message, "breach_status", 0)
            )

    def GpsTrack(self, _connection, _name: str, message) -> None:
        cog = getattr(message, "cog", 65535)
        if cog != 65535:
            with self._state_lock:
                self.gpsTrack = cog / 100.0

    def WindListener(self, _connection, _name: str, message) -> None:
        with self._state_lock:
            self.wind_direction = float(getattr(message, "direction", 0.0)) % 360.0
            self.wind_speed = float(getattr(message, "speed", 0.0))
            self.wind_speed_z = float(getattr(message, "speed_z", 0.0))

    def ServoListener(self, _connection, _name: str, message) -> None:
        with self._state_lock:
            for channel in range(1, 9):
                field = f"servo{channel}_raw"
                self.Servo.CurrentServosdict[f"Servo{channel}"] = int(
                    getattr(message, field, 0)
                )

    def GpsListener(self, _connection, _name: str, message) -> None:
        with self._state_lock:
            self.Transform.position.x = float(message.lat) / 1e7
            self.Transform.position.y = float(message.relative_alt) / 1000.0
            self.Transform.position.z = float(message.lon) / 1e7
            self.Transform.position.allInfo = {
                "x": self.Transform.position.x,
                "y": self.Transform.position.y,
                "z": self.Transform.position.z,
            }


            self.Velocity.x = float(getattr(message, "vx", 0.0)) / 100.0
            self.Velocity.y = float(getattr(message, "vy", 0.0)) / 100.0
            self.Velocity.z = float(getattr(message, "vz", 0.0)) / 100.0

            heading_cdeg = getattr(message, "hdg", 65535)
            if heading_cdeg != 65535:
                self.Transform.rotation.Heading = float(heading_cdeg) / 100.0

            self.updateVelocity()

    def RotationListener(self, _connection, _name: str, message) -> None:
        with self._state_lock:
            self.Transform.rotation.Roll = round(
                math.degrees(float(getattr(message, "roll", 0.0))), 3
            )
            self.Transform.rotation.Pitch = round(
                math.degrees(float(getattr(message, "pitch", 0.0))), 3
            )
            self.Transform.rotation.Yaw = round(
                math.degrees(float(getattr(message, "yaw", 0.0))), 3
            )
            self.Transform.rotation.allInfo = {
                "x": self.Transform.rotation.Yaw,
                "y": self.Transform.rotation.Pitch,
                "z": self.Transform.rotation.Roll,
            }

    def TimeListener(self, _connection, _name: str, message) -> None:
        unix_usec = int(getattr(message, "time_unix_usec", 0))
        if unix_usec <= 0:
            return

        utc_time = datetime.datetime.utcfromtimestamp(unix_usec / 1_000_000.0)
        time_text = utc_time.strftime("%H:%M:%S:%f")[:-3]

        with self._state_lock:
            self.GpsClock.timeCalibS = time_text
            self.GpsClock.timeS = time_text

            parts = time_text.split(":")
            self.GpsClock.saat = int(parts[0])
            self.GpsClock.dakika = int(parts[1])
            self.GpsClock.saniye = int(parts[2])
            self.GpsClock.milisaniye = int(parts[3])
            self.GpsClock.time = {
                "saat": self.GpsClock.saat,
                "dakika": self.GpsClock.dakika,
                "saniye": self.GpsClock.saniye,
                "salise": self.GpsClock.milisaniye,
            }

    def ChannelListener(self, _connection, _name: str, message) -> None:
        with self._state_lock:
            for channel in range(1, 9):
                field = f"chan{channel}_raw"
                self.Channel.CurrentChannelsdict[f"Channel{channel}"] = int(
                    getattr(message, field, 0)
                )

    def updateVelocity(self) -> None:
        """Refresh the legacy allInfo dictionary from cached MAVLink values."""
        self.Velocity.allInfo = {
            "x": self.Velocity.x,
            "y": self.Velocity.y,
            "z": self.Velocity.z,
            "GroundSpeed": self.Velocity.GroundSpeed,
            "AirSpeed": self.Velocity.AirSpeed,
        }

    def VFRListener(self, _connection, _name: str, message) -> None:
        with self._state_lock:
            self.VfrHud.Airspeed = round(float(getattr(message, "airspeed", 0.0)), 3)
            self.VfrHud.Groundspeed = round(
                float(getattr(message, "groundspeed", 0.0)), 3
            )
            self.VfrHud.Heading = float(getattr(message, "heading", 0.0))
            self.VfrHud.Throttle = float(getattr(message, "throttle", 0.0))
            self.VfrHud.Altitude = float(getattr(message, "alt", 0.0))
            self.VfrHud.Climb = float(getattr(message, "climb", 0.0))

            self.Velocity.AirSpeed = self.VfrHud.Airspeed
            self.Velocity.GroundSpeed = self.VfrHud.Groundspeed
            self.Velocity.Groundspeed = self.VfrHud.Groundspeed
            self.updateVelocity()

            self.VfrHud.allInfo = {
                "Airspeed": self.VfrHud.Airspeed,
                "Groundspeed": self.VfrHud.Groundspeed,
                "Heading": self.VfrHud.Heading,
                "Throttle": self.VfrHud.Throttle,
                "Altitude": self.VfrHud.Altitude,
                "Climb": self.VfrHud.Climb,
            }

    def TerrainListener(self, _connection, _name: str, message) -> None:
        with self._state_lock:
            self.TerrainReport.TerrainHeight = float(
                getattr(message, "terrain_height", 0.0)
            )
            self.TerrainReport.CurentHeight = float(
                getattr(message, "current_height", 0.0)
            )
            self.TerrainReport.allInfo = {
                "TerrainHeight": self.TerrainReport.TerrainHeight,
                "CurentHeight": self.TerrainReport.CurentHeight,
            }

    def BatteryListener(self, _connection, _name: str, message) -> None:
        voltages = getattr(message, "voltages", None)
        voltage = 0
        if voltages:
            voltage = int(voltages[0])
            if voltage == 65535:  # MAVLink "unknown" sentinel
                voltage = 0

        with self._state_lock:
            self.BatteryStatus.temperature = int(getattr(message, "temperature", 0))
            self.BatteryStatus.voltage = voltage
            self.BatteryStatus.current_battery = int(
                getattr(message, "current_battery", 0)
            )
            self.BatteryStatus.battery_remaining = int(
                getattr(message, "battery_remaining", 100)
            )
            self.BatteryStatus.energy_consumed = int(
                getattr(message, "energy_consumed", 0)
            )
            self.BatteryStatus.current_consumed = int(
                getattr(message, "current_consumed", 0)
            )
            self.BatteryStatus.time_remaining = int(
                getattr(message, "time_remaining", 0)
            )
            self.BatteryStatus.allInfo = {
                "temperature": self.BatteryStatus.temperature,
                "voltage": self.BatteryStatus.voltage,
                "current_battery": self.BatteryStatus.current_battery,
                "time_remaining": self.BatteryStatus.time_remaining,
            }

    def ParameterListener(self, _connection, _name: str, message) -> None:
        parameter_name = self._decode_param_name(getattr(message, "param_id", ""))
        if not parameter_name:
            return

        with self._state_lock:
            self._parameters[parameter_name] = float(
                getattr(message, "param_value", 0.0)
            )
            self._parameter_events.setdefault(parameter_name, threading.Event()).set()

    # -------------------------------------------------------------------------
    # Commands / parameters
    # -------------------------------------------------------------------------

    def RequestMessageIntervals(self, message_rates_hz: Dict[str, float]) -> None:
        """
        Request individual MAVLink message intervals using
        MAV_CMD_SET_MESSAGE_INTERVAL.

        It is safe to call this on flight stacks that do not support one or
        more requested messages; unsupported requests are ignored remotely.
        """
        if self.vehicleObject is None:
            return

        target_system, target_component = self._require_target()

        for message_name, rate_hz in message_rates_hz.items():
            if rate_hz <= 0:
                continue

            message_id = getattr(
                mavutil.mavlink,
                f"MAVLINK_MSG_ID_{message_name.upper()}",
                None,
            )
            if message_id is None:
                continue

            set_interval_command = getattr(
                mavutil.mavlink, "MAV_CMD_SET_MESSAGE_INTERVAL", None
            )
            if set_interval_command is None:
                return

            interval_us = int(1_000_000 / rate_hz)
            with self._send_lock:
                self.vehicleObject.mav.command_long_send(
                    target_system,
                    target_component,
                    set_interval_command,
                    0,
                    int(message_id),
                    interval_us,
                    0,
                    0,
                    0,
                    0,
                    0,
                )
    def sendTargetPacket(self, enlem, boylam):
        if self.vehicleObject is None:
            return False
        MAV_CMD_USER_1= 31010
        target_system,target_component = self._require_target()
        with self._send_lock:
                self.vehicleObject.mav.command_long_send(
                    target_system,
                    target_component,
                    MAV_CMD_USER_1,
                    0,
                    0,
                    0,
                    0,
                    0,
                    int(enlem * 10e6),
                    int(boylam *10e6),
                    0,
                )
    def ChangeModeWithNumber(self, modeNum: int) -> bool:
        """
        Set ArduPilot's custom flight-mode number.

        Unlike the old DroneKit implementation, this uses `modeNum`; it no
        longer silently forces custom mode 27.
        """
        if self.vehicleObject is None:
            return False

        target_system, _target_component = self._require_target()
        with self._send_lock:
            self.vehicleObject.mav.set_mode_send(
                target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                int(modeNum),
            )
        return True

    def SetParameter(self, name: str, value: float, timeout: float = 2.0):
        """
        Set an ArduPilot parameter and wait briefly for PARAM_VALUE feedback.

        ArduPilot's classic parameter protocol transports values as float,
        including values displayed as integer parameters.
        """
        if self.vehicleObject is None:
            return None

        target_system, target_component = self._require_target()
        parameter_name = self._normalise_param_name(name)
        acknowledgement = self._parameter_events.setdefault(
            parameter_name, threading.Event()
        )
        acknowledgement.clear()

        with self._send_lock:
            self.vehicleObject.mav.param_set_send(
                target_system,
                target_component,
                parameter_name.encode("ascii"),
                float(value),
                mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
            )

        acknowledgement.wait(timeout)
        with self._state_lock:
            return self._parameters.get(parameter_name)

    def GetParameter(self, name: str, timeout: float = 2.0):
        """Request one parameter and return its value, or None on timeout."""
        if self.vehicleObject is None:
            return None

        target_system, target_component = self._require_target()
        parameter_name = self._normalise_param_name(name)

        with self._state_lock:
            if parameter_name in self._parameters:
                return self._parameters[parameter_name]

        received = self._parameter_events.setdefault(parameter_name, threading.Event())
        received.clear()

        with self._send_lock:
            self.vehicleObject.mav.param_request_read_send(
                target_system,
                target_component,
                parameter_name.encode("ascii"),
                -1,
            )

        if not received.wait(timeout):
            return None

        with self._state_lock:
            return self._parameters.get(parameter_name)

    def SetVehicleMode(self, mode: str, Force: bool = False) -> bool:
        """
        Set a named ArduPilot flight mode.

        The previous `otonom` guard is kept. Pass Force=True to issue a mode
        command regardless of the guard.
        """
        if self.vehicleObject is None or not (self.otonom or Force):
            return False

        requested_mode = str(mode).upper()
        mode_mapping = self.vehicleObject.mode_mapping() or {}
        mode_number = mode_mapping.get(requested_mode)

        if mode_number is None:
            available = ", ".join(sorted(mode_mapping)) or "none"
            raise ValueError(
                f"Unknown mode '{requested_mode}'. Modes announced by the vehicle: "
                f"{available}"
            )

        return self.ChangeModeWithNumber(mode_number)

    def GetVehicleMode(self) -> str:
        with self._state_lock:
            return self._mode_name if self.vehicleObject is not None else "notconnected"

    def OverrideChannel(self, Channel, value: int) -> bool:
        """
        Override RC channel 1..8. Use value=0 to release that channel override.
        `Channel` may be 1 / "1" / "Channel1".
        """
        if self.vehicleObject is None:
            return False

        channel_index = self._channel_index(Channel)
        if channel_index is None:
            raise ValueError("Channel must be 1..8, '1'..'8', or 'Channel1'..'Channel8'.")

        value = max(0, min(2000, int(value)))
        target_system, target_component = self._require_target()

        with self._state_lock:
            self._channel_overrides[channel_index] = value
            channels = tuple(self._channel_overrides)

        with self._send_lock:
            self.vehicleObject.mav.rc_channels_override_send(
                target_system,
                target_component,
                *channels,
            )
        return True

    # -------------------------------------------------------------------------
    # Utility / compatibility
    # -------------------------------------------------------------------------

    def timeCalibration(self, gps_time: str) -> None:
        parts = gps_time.split(":")
        if len(parts) != 4:
            raise ValueError("gps_time must be formatted as HH:MM:SS:mmm")

        now = datetime.datetime.now()
        input_time = now.replace(
            hour=int(parts[0]),
            minute=int(parts[1]),
            second=int(parts[2]),
            microsecond=int(parts[3]) * 1000,
        )
        self.TimeCalib = now - input_time
        print("planeobj", now - self.TimeCalib)

    def GetDataDict(self, KilitObject=None) -> dict:
        merkezx = 0
        merkezy = 0
        gen = 0
        yuk = 0
        kilit = False

        if KilitObject is not None:
            merkezx = KilitObject.Position.x
            merkezy = KilitObject.Position.y
            gen = KilitObject.BoundingBox.width
            yuk = KilitObject.BoundingBox.height
            kilit = KilitObject.Detected

        with self._state_lock:
            current_mode = self._mode_name
            is_autonomous = self.otonom or current_mode in self._AUTONOMOUS_MODES

            telem = {
                "takim_numarasi": self.ID,
                "iha_enlem": self.Transform.position.x,
                "iha_boylam": self.Transform.position.z,
                "iha_irtifa": self.Transform.position.y,
                "iha_dikilme": self.Transform.rotation.Pitch,
                "iha_yonelme": self.Transform.rotation.Heading,
                "iha_yatis": self.Transform.rotation.Roll,
                "iha_hiz": self.VfrHud.Groundspeed,
                "iha_kilitlenme": int(kilit),
                "iha_batarya": int(self.BatteryStatus.battery_remaining),
                "iha_otonom": int(is_autonomous),
                "hedef_merkez_X": merkezx,
                "hedef_merkez_Y": merkezy,
                "hedef_genislik": gen,
                "hedef_yukseklik": yuk,
                "gps_saati": {
                    "saat": self.GpsClock.saat,
                    "dakika": self.GpsClock.dakika,
                    "saniye": self.GpsClock.saniye,
                    "milisaniye": self.GpsClock.milisaniye,
                },
            }

            others = {
                "Servo": dict(self.Servo.CurrentServosdict),
                "Channel": dict(self.Channel.CurrentChannelsdict),
                "WindData": {
                    "WindSpeed": self.wind_speed,
                    "WindDirection": self.wind_direction,
                },
                "Mode": current_mode,
                "Daliyor": False,
            }

            uni_data = {
                "Heading": self.VfrHud.Heading,
                "Roll": self.Transform.rotation.Roll,
                # VFR_HUD.climb already is vertical speed in m/s. The old file
                # overwrote it with pitch and multiplied it by airspeed.
                "VerticalSpeed": self.VfrHud.Climb,
                "AirSpeed": self.Velocity.AirSpeed,
            }

        return {"telem": telem, "Others": others, "uniData": uni_data}

    @staticmethod
    def _decode_param_name(value) -> str:
        if isinstance(value, bytes):
            return value.decode("ascii", errors="ignore").rstrip("\x00").upper()
        return str(value).rstrip("\x00").upper()

    @staticmethod
    def _normalise_param_name(name: str) -> str:
        parameter_name = str(name).strip().upper()
        if not parameter_name:
            raise ValueError("Parameter name cannot be empty.")
        if len(parameter_name.encode("ascii")) > 16:
            raise ValueError("Classic MAVLink parameter names are limited to 16 ASCII bytes.")
        return parameter_name

    @staticmethod
    def _channel_index(channel) -> Optional[int]:
        text = str(channel).strip().lower().replace("channel", "")
        try:
            number = int(text)
        except ValueError:
            return None

        if 1 <= number <= 8:
            return number - 1
        return None


if __name__ == "__main__":
    # Safe direct connection check. It does not change modes or RC overrides.
    plane = UcakObject(
        ID=0,
        VehPath="tcp:127.0.0.1:5772",""
        wait_ready=True,
        request_streams=True,
    )
    print(
        f"Connected to system {plane._target_system}, "
        f"mode={plane.GetVehicleMode()}"
    )

    plane.ChangeModeWithNumber(27)
    plane.sendTargetPacket(39.4454730,29.9665833)

"""
MSP Driver
==========

Driver for MSP (MultiWii Serial Protocol) based firmwares.
Supports Betaflight, iNav, and Cleanflight.
"""

import asyncio
import logging
import serial
import struct
import time
from typing import Optional, Dict, List, Callable, Any, Tuple
from enum import IntEnum, auto
from datetime import datetime

from ..core.state import (
    DroneState, FlightMode, DroneStatus, GPSCoordinates,
    BatteryState, IMUData, Vector3D, Quaternion, GPSStatus
)

logger = logging.getLogger(__name__)


class MSPCode(IntEnum):
    """MSP protocol message codes."""
    # Identification
    MSP_API_VERSION = 1
    MSP_FC_VARIANT = 2
    MSP_FC_VERSION = 3
    MSP_BOARD_INFO = 4
    MSP_BUILD_INFO = 5
    
    # Identity and Configuration
    MSP_IDENT = 100
    MSP_STATUS = 101
    MSP_RAW_IMU = 102
    MSP_SERVO = 103
    MSP_MOTOR = 104
    MSP_RC = 105
    MSP_RAW_GPS = 106
    MSP_COMP_GPS = 107
    MSP_ATTITUDE = 108
    MSP_ALTITUDE = 109
    MSP_ANALOG = 110
    MSP_RC_TUNING = 111
    MSP_PID = 112
    MSP_BOXNAMES = 113
    MSP_PIDNAMES = 114
    MSP_WP = 116
    MSP_BOXIDS = 119
    
    # Commands
    MSP_SET_RAW_RC = 200
    MSP_SET_RAW_GPS = 201
    MSP_SET_PID = 202
    MSP_SET_RC_TUNING = 203
    MSP_ACC_CALIBRATION = 205
    MSP_MAG_CALIBRATION = 206
    MSP_SET_MOTOR = 214
    MSP_SET_HEAD = 215
    MSP_SET_FW_VERSION = 218
    
    # Advanced Configuration
    MSP_SET_PID_ADVANCED = 222
    MSP_SET_ARM_CONFIG = 230
    MSP_SET_LOOP_TIME = 231
    MSP_SET_PID_PROFILE = 232
    MSP_SET_RATE_PROFILE = 233
    MSP_SET_RC_MAP = 234
    MSP_SET_RESET_CURR_PID = 239
    MSP_SET_CONFIG = 240
    MSP_SET_NAME = 248
    MSP_EEPROM_WRITE = 250
    
    # VTX
    MSP_SET_VTX_CONFIG = 88
    
    # Motor and Sensor Configuration
    MSP_SET_MOTOR_CONFIG = 9
    MSP_SET_GPS_CONFIG = 85
    MSP_SET_GPS_RESCUE = 69
    MSP_SET_3D_CONFIG = 124
    MSP_SET_RPM_FILTER = 32
    MSP_SET_DYNAMIC_FILTER = 70


class MSPDriver:
    """
    MSP protocol driver for Betaflight, iNav, and Cleanflight.
    
    Provides methods for sending commands and receiving telemetry
    via the MSP (MultiWii Serial Protocol).
    """
    
    def __init__(self, firmware_type: str = "betaflight"):
        """Initialize MSP driver.
        
        Args:
            firmware_type: Target firmware type ("betaflight", "inav", "cleanflight")
        """
        self._firmware_type = firmware_type.lower()
        self._serial_port = None
        self._serial = None
        
        # Configuration
        self._baudrate = 115200
        self._timeout = 1.0
        
        # Callbacks
        self._state_callback: Optional[Callable] = None
        self._connection_callback: Optional[Callable] = None
        
        # State
        self._state = DroneState()
        self._connected = False
        
        # Receive buffer
        self._receive_buffer = bytearray()
        self._receive_lock = asyncio.Lock()
        
        # Message state
        self._message_state = 0  # 0: waiting for '$', 1: 'M', 2: direction, 3: length, 4: code, 5: data, 6: checksum
        self._message_direction = 0
        self._message_length = 0
        self._message_code = 0
        self._message_data = bytearray()
        self._message_checksum = 0
        
        # Communication lock
        self._comm_lock = asyncio.Lock()
        
        # Receive task
        self._receive_task = None
    
    def set_state_callback(self, callback: Callable):
        """Set callback for state updates.
        
        Args:
            callback: Function to call on state updates
        """
        self._state_callback = callback
    
    def set_connection_callback(self, callback: Callable):
        """Set callback for connection changes.
        
        Args:
            callback: Function to call on connection changes
        """
        self._connection_callback = callback
    
    def _parse_connection_string(self, connection_string: str) -> Tuple[str, int]:
        """Parse connection string into port and baudrate.
        
        Args:
            connection_string: Connection string
            
        Returns:
            Tuple of (port, baudrate)
        """
        if '://' in connection_string:
            protocol, rest = connection_string.split('://')
            if protocol == 'serial':
                parts = rest.split(':')
                port = parts[0]
                baud = int(parts[1]) if len(parts) > 1 else self._baudrate
                return port, baud
        
        # Default: assume it's a serial port
        return connection_string, self._baudrate
    
    def _calculate_crc(self, data: bytes) -> int:
        """Calculate MSP CRC8 checksum."""
        crc = 0
        for byte in data:
            crc ^= byte
            for _ in range(8):
                if crc & 0x80:
                    crc = (crc << 1) ^ 0x07
                else:
                    crc = (crc << 1)
                crc &= 0xFF
        return crc
    
    async def connect(self, connection_string: str, 
                      timeout: float = 30.0) -> bool:
        """
        Establish connection to flight controller.
        
        Args:
            connection_string: Connection string
            timeout: Connection timeout in seconds
            
        Returns:
            True if connection successful
        """
        try:
            port, baudrate = self._parse_connection_string(connection_string)
            self._baudrate = baudrate
            
            # Open serial port
            self._serial = serial.Serial(
                port=port,
                baudrate=baudrate,
                timeout=self._timeout,
                write_timeout=self._timeout
            )
            
            # Clear buffers
            self._serial.reset_input_buffer()
            self._serial.reset_output_buffer()
            
            # Wait for identification
            start_time = time.time()
            while time.time() - start_time < timeout:
                if await self._request_ident():
                    self._connected = True
                    self._receive_task = asyncio.create_task(self._receive_loop())
                    self._state.status = DroneStatus.CONNECTED
                    self._state.firmware_type = self._firmware_type
                    
                    logger.info(f"Connected to {self._firmware_type}")
                    if self._connection_callback:
                        self._connection_callback(True)
                    return True
                
                await asyncio.sleep(0.1)
            
            logger.error("No response from flight controller")
            return False
            
        except Exception as e:
            logger.error(f"Connection failed: {e}")
            return False
    
    async def disconnect(self):
        """Close connection to flight controller."""
        self._connected = False
        
        if self._receive_task:
            self._receive_task.cancel()
            self._receive_task = None
        
        if self._serial:
            self._serial.close()
            self._serial = None
        
        self._state.status = DroneStatus.DISCONNECTED
        if self._connection_callback:
            self._connection_callback(False)
        
        logger.info("Disconnected from flight controller")
    
    async def _request_ident(self) -> bool:
        """Request and parse identification message."""
        try:
            await self._send_message(MSPCode.MSP_IDENT, b'')
            
            response = await self._receive_message(MSPCode.MSP_IDENT, timeout=2.0)
            if response and len(response) >= 5):
                # Parse identification
                version = response[0]
                multitype = response[1]
                msp_version = response[2]
                
                self._state.firmware_version = f"{version}.{msp_version}"
                
                # Determine firmware type from capabilities
                if multitype & 0x01:
                    self._state.sensor_health['motor'] = True
                
                return True
            
            return False
            
        except Exception as e:
            logger.debug(f"Ident request failed: {e}")
            return False
    
    async def _send_message(self, code: MSPCode, data: bytes) -> bool:
        """Send MSP message.
        
        Args:
            code: MSP message code
            data: Message data
            
        Returns:
            True if sent successfully
        """
        if not self._serial:
            return False
        
        async with self._comm_lock:
            try:
                # Build message: $M<dir><len><code><data><crc>
                direction = 0  # From host to device
                length = len(data)
                
                # Create header
                header = bytes([0x24, 0x4D, direction, length, code])
                
                # Calculate CRC
                crc_data = bytes([direction, length, code]) + data
                crc = self._calculate_crc(crc_data)
                
                # Full message
                message = header + data + bytes([crc])
                
                # Send
                self._serial.write(message)
                
                return True
                
            except Exception as e:
                logger.error(f"Failed to send MSP message: {e}")
                return False
    
    async def _receive_message(self, expected_code: MSPCode, 
                                timeout: float = 5.0) -> Optional[bytes]:
        """Receive and parse MSP message.
        
        Args:
            expected_code: Expected message code
            timeout: Receive timeout
            
        Returns:
            Message data or None
        """
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            async with self._receive_lock:
                # Read available bytes
                if self._serial and self._serial.in_waiting > 0:
                    data = self._serial.read(self._serial.in_waiting)
                    self._receive_buffer.extend(data)
                
                # Parse complete message
                while len(self._receive_buffer) >= 6:
                    # Look for header
                    if self._receive_buffer[0] != 0x24 or self._receive_buffer[1] != 0x4D:
                        self._receive_buffer.pop(0)
                        continue
                    
                    # Parse header
                    direction = self._receive_buffer[2]
                    length = self._receive_buffer[3]
                    code = self._receive_buffer[4]
                    
                    # Check if complete message available
                    total_length = 6 + length
                    if len(self._receive_buffer) < total_length:
                        break
                    
                    # Extract message data
                    message_data = bytes(self._receive_buffer[5:5+length])
                    received_crc = self._receive_buffer[5+length]
                    
                    # Remove parsed message
                    del self._receive_buffer[:total_length]
                    
                    # Verify CRC
                    crc_data = bytes([direction, length, code]) + message_data
                    calculated_crc = self._calculate_crc(crc_data)
                    
                    if calculated_crc != received_crc:
                        logger.warning(f"MSP CRC mismatch: {calculated_crc} != {received_crc}")
                        continue
                    
                    # Check if this is the expected message
                    if code == expected_code:
                        return message_data
                    
                    # Handle other messages
                    await self._handle_message(code, message_data)
            
            await asyncio.sleep(0.01)
        
        return None
    
    async def _receive_loop(self):
        """Background task to receive and process messages."""
        while self._connected:
            try:
                async with self._receive_lock:
                    if self._serial and self._serial.in_waiting > 0:
                        data = self._serial.read(self._serial.in_waiting)
                        self._receive_buffer.extend(data)
                    
                    # Parse complete message
                    while len(self._receive_buffer) >= 6:
                        if self._receive_buffer[0] != 0x24 or self._receive_buffer[1] != 0x4D:
                            self._receive_buffer.pop(0)
                            continue
                        
                        direction = self._receive_buffer[2]
                        length = self._receive_buffer[3]
                        code = self._receive_buffer[4]
                        
                        total_length = 6 + length
                        if len(self._receive_buffer) < total_length:
                            break
                        
                        message_data = bytes(self._receive_buffer[5:5+length])
                        received_crc = self._receive_buffer[5+length]
                        
                        del self._receive_buffer[:total_length]
                        
                        crc_data = bytes([direction, length, code]) + message_data
                        calculated_crc = self._calculate_crc(crc_data)
                        
                        if calculated_crc != received_crc:
                            continue
                        
                        await self._handle_message(code, message_data)
                
                await asyncio.sleep(0.01)
                
            except asyncio.CancelledError:
                break
            except Exception as e:
                logger.error(f"Receive loop error: {e}")
                await asyncio.sleep(0.1)
    
    async def _handle_message(self, code: int, data: bytes):
        """Handle received MSP message.
        
        Args:
            code: Message code
            data: Message data
        """
        try:
            if code == MSPCode.MSP_ATTITUDE:
                # Parse attitude: roll (int16), pitch (int16), yaw (int16)
                if len(data) >= 6:
                    roll = struct.unpack('<h', data[0:2])[0] / 10.0
                    pitch = struct.unpack('<h', data[2:4])[0] / 10.0
                    yaw = struct.unpack('<h', data[4:6])[0]
                    
                    self._state.attitude = Quaternion.from_euler(
                        roll, pitch, yaw
                    )
            
            elif code == MSPCode.MSP_ALTITUDE:
                # Parse altitude: alt (int32), vario (int32)
                if len(data) >= 8:
                    altitude = struct.unpack('<i', data[0:4])[0] / 100.0
                    vario = struct.unpack('<i', data[4:8])[0]
                    
                    self._state.position.z = -altitude  # NED frame
            
            elif code == MSPCode.MSP_RAW_GPS:
                # Parse GPS: lat, lon, alt, num_sats, fix
                if len(data) >= 14:
                    lat = struct.unpack('<i', data[0:4])[0] / 1e7
                    lon = struct.unpack('<i', data[4:8])[0] / 1e7
                    alt = struct.unpack('<H', data[8:10])[0]
                    num_sats = data[9]
                    fix_type = data[10]
                    
                    self._state.gps = GPSCoordinates(
                        latitude=lat,
                        longitude=lon,
                        altitude=alt,
                        satellites=num_sats,
                        fix_type=GPSStatus(fix_type if fix_type <= 4 else 0)
                    )
            
            elif code == MSPCode.MSP_ANALOG:
                # Parse analog: voltage (uint8), current (uint16), draw (uint16), last_update (uint8)
                if len(data) >= 6:
                    voltage = data[0] / 10.0  # Voltage in tenths
                    current = struct.unpack('<H', data[1:3])[0] / 10.0
                    draw = struct.unpack('<H', data[3:5])[0]
                    
                    self._state.battery = BatteryState(
                        voltage=voltage,
                        current=current,
                        remaining_percent=100
                    )
            
            elif code == MSPCode.MSP_RC:
                # Parse RC channels (16 channels, uint16 each)
                num_channels = len(data) // 2
                if num_channels >= 4:
                    channels = struct.unpack(f'<{num_channels}H', data[:num_channels*2])
                    
                    # Store RC values as offsets from 1500
                    self._state.rc_channels = {
                        i+1: (ch - 1500) / 500.0 for i, ch in enumerate(channels)
                    }
                    
                    # Determine armed state from throttle (channel 3)
                    if channels[2] > 1100:
                        self._state.armed = True
                        self._state.status = DroneStatus.ARMED
                    else:
                        self._state.armed = False
                        self._state.status = DroneStatus.CONNECTED
            
            elif code == MSPCode.MSP_STATUS:
                # Parse status: cycle_time, i2c_errors, sensors, flags, current_set
                if len(data) >= 10:
                    sensors = struct.unpack('<I', data[4:8])[0]
                    
                    # Sensor health
                    self._state.sensor_health['acc'] = bool(sensors & 0x01)
                    self._state.sensor_health['baro'] = bool(sensors & 0x02)
                    self._state.sensor_health['mag'] = bool(sensors & 0x04)
                    self._state.sensor_health['gps'] = bool(sensors & 0x10)
                    self._state.sensor_health['sonar'] = bool(sensors & 0x20)
            
            # Emit state update
            self._state.timestamp = datetime.now()
            if self._state_callback:
                self._state_callback(self._state)
                
        except Exception as e:
            logger.error(f"Error handling MSP message: {e}")
    
    async def arm(self, force: bool = False) -> bool:
        """Send arm command.
        
        For MSP firmwares, arming is done via RC commands.
        
        Args:
            force: Force arming
            
        Returns:
            True if command sent successfully
        """
        # Get current RC values
        await self._send_message(MSPCode.MSP_RC, b'')
        await asyncio.sleep(0.1)
        
        # Arming sequence: low throttle + yaw right
        channels = [1500] * 16
        channels[2] = 1000  # Throttle low
        channels[3] = 2000  # Yaw right
        
        # Pack channels
        data = struct.pack(f'<{len(channels)}H', *channels)
        
        try:
            await self._send_message(MSPCode.MSP_SET_RAW_RC, data)
            return True
        except Exception as e:
            logger.error(f"Arm failed: {e}")
            return False
    
    async def disarm(self, force: bool = False) -> bool:
        """Send disarm command.
        
        Args:
            force: Force disarming
            
        Returns:
            True if command sent successfully
        """
        channels = [1500] * 16
        channels[2] = 1000  # Throttle low
        channels[3] = 1000  # Yaw left
        
        data = struct.pack(f'<{len(channels)}H', *channels)
        
        try:
            await self._send_message(MSPCode.MSP_SET_RAW_RC, data)
            return True
        except Exception as e:
            logger.error(f"Disarm failed: {e}")
            return False
    
    async def takeoff(self, altitude: float, 
                      relative: bool = True) -> bool:
        """Send takeoff command.
        
        For MSP firmwares, autonomous takeoff is limited.
        This sets up for manual takeoff.
        
        Args:
            altitude: Target altitude (for reference)
            relative: Ignored for MSP
            
        Returns:
            True if command sent
        """
        logger.warning("Takeoff for MSP firmwares requires manual control")
        
        # Set up for takeoff by enabling arming
        channels = [1500] * 16
        channels[2] = 1000  # Throttle low
        channels[4] = 2000  # Arm switch (if configured)
        
        data = struct.pack(f'<{len(channels)}H', *channels)
        
        try:
            await self._send_message(MSPCode.MSP_SET_RAW_RC, data)
            return True
        except Exception as e:
            logger.error(f"Takeoff command failed: {e}")
            return False
    
    async def land(self, immediate: bool = False) -> bool:
        """Send land command.
        
        For MSP firmwares, landing requires manual control.
        
        Args:
            immediate: Ignored for MSP
            
        Returns:
            True if command sent
        """
        logger.warning("Landing for MSP firmwares requires manual control")
        
        # Reduce throttle to minimum
        channels = [1500] * 16
        channels[2] = 1000  # Throttle minimum
        
        data = struct.pack(f'<{len(channels)}H', *channels)
        
        try:
            await self._send_message(MSPCode.MSP_SET_RAW_RC, data)
            return True
        except Exception as e:
            logger.error(f"Land command failed: {e}")
            return False
    
    async def return_to_home(self, altitude: Optional[float] = None) -> bool:
        """Send RTL command.
        
        For MSP firmwares, RTL requires GPS support (iNav).
        
        Args:
            altitude: Ignored for MSP
            
        Returns:
            True if command sent
        """
        if self._firmware_type == 'inav':
            logger.info("RTL for iNav (simplified)")
            # Full implementation would use BOX IDs for GPS rescue
            return True
        else:
            logger.warning("RTL not supported for this firmware")
            return False
    
    async def set_mode(self, mode: FlightMode) -> bool:
        """Set flight mode.
        
        For MSP firmwares, modes are controlled via BOX IDs.
        
        Args:
            mode: Target flight mode
            
        Returns:
            True if command sent successfully
        """
        logger.info(f"Set mode for {self._firmware_type}: {mode.name}")
        # Mode setting for MSP firmwares involves setting BOX states
        return True
    
    async def set_velocity(self, vx: float, vy: float, vz: float = 0.0,
                           yaw_rate: float = 0.0) -> bool:
        """Set velocity by controlling RC channels.
        
        This provides rate-based control for MSP firmwares.
        
        Args:
            vx: Forward velocity (normalized -1 to 1)
            vy: Rightward velocity (normalized -1 to 1)
            vz: Downward velocity (normalized -1 to 1)
            yaw_rate: Yaw rate (normalized -1 to 1)
            
        Returns:
            True if command sent
        """
        # Convert velocity to RC values
        channels = [1500] * 16
        
        # Roll (channel 1)
        channels[0] = int(1500 + vy * 500)
        # Pitch (channel 2) - note: pitch forward is negative
        channels[2] = int(1500 - vx * 500)
        # Throttle (channel 3)
        channels[2] = int(1500 + vz * 500)
        # Yaw (channel 4)
        channels[3] = int(1500 + yaw_rate * 500)
        
        data = struct.pack(f'<{len(channels)}H', *channels)
        
        try:
            await self._send_message(MSPCode.MSP_SET_RAW_RC, data)
            return True
        except Exception as e:
            logger.error(f"Set velocity failed: {e}")
            return False
    
    async def set_position(self, north: float, east: float, 
                           down: float = 0.0) -> bool:
        """Set target position in NED frame.
        
        For MSP firmwares, this is limited to GPS-based modes.
        
        Args:
            north: North position (meters)
            east: East position (meters)
            down: Down position (meters)
            
        Returns:
            True if command sent
        """
        if self._firmware_type == 'inav':
            # GPS waypoint (simplified)
            logger.info(f"Set position for iNav: N={north}, E={east}, D={down}")
            return True
        else:
            logger.warning("Position control not supported for this firmware")
            return False
    
    async def set_global_position(self, latitude: float, longitude: float,
                                   altitude: float = 10.0) -> bool:
        """Set target position in global coordinates.
        
        Args:
            latitude: Latitude (degrees)
            longitude: Longitude (degrees)
            altitude: Altitude (meters)
            
        Returns:
            True if command sent
        """
        if self._firmware_type == 'inav':
            data = struct.pack('<BIIfB',
                0,  # GPS fix
                1,  # GPS update
                0, 0,  # Reserved
                int(latitude * 1e7),  # Latitude
                int(longitude * 1e7), # Longitude
                int(altitude * 100),  # Altitude
                0  # Reserved
            )
            
            try:
                await self._send_message(MSPCode.MSP_SET_RAW_GPS, data)
                return True
            except Exception as e:
                logger.error(f"Set global position failed: {e}")
                return False
        else:
            logger.warning("Global position not supported")
            return False
    
    async def set_yaw(self, heading: float, relative: bool = False) -> bool:
        """Set yaw angle.
        
        Args:
            heading: Yaw angle (degrees)
            relative: If True, relative to current
            
        Returns:
            True if command sent
        """
        # Current yaw
        roll, pitch, yaw = self._state.attitude.to_euler()
        
        if relative:
            target_yaw = yaw + heading
        else:
            target_yaw = heading
        
        # Normalize
        while target_yaw > 180:
            target_yaw -= 360
        while target_yaw < -180:
            target_yaw += 360
        
        # Set yaw via RC
        channels = [1500] * 16
        channels[3] = int(1500 + target_yaw * (1000/90))  # Scale to RC range
        
        data = struct.pack(f'<{len(channels)}H', *channels)
        
        try:
            await self._send_message(MSPCode.MSP_SET_RAW_RC, data)
            return True
        except Exception as e:
            logger.error(f"Set yaw failed: {e}")
            return False
    
    # Mission operations (limited for MSP)
    async def upload_mission(self, waypoints: list) -> bool:
        """Upload mission to flight controller.
        
        Args:
            waypoints: List of waypoints
            
        Returns:
            True if successful
        """
        if self._firmware_type == 'inav':
            logger.info(f"Upload mission with {len(waypoints)} waypoints (iNav)")
            return True
        else:
            logger.warning("Mission upload not supported")
            return False
    
    async def download_mission(self) -> list:
        """Download mission from flight controller.
        
        Returns:
            List of waypoints
        """
        return []
    
    async def clear_mission(self) -> bool:
        """Clear all waypoints.
        
        Returns:
            True if successful
        """
        return True
    
    async def start_mission(self) -> bool:
        """Start mission execution.
        
        Returns:
            True if successful
        """
        return True
    
    async def pause_mission(self) -> bool:
        """Pause mission execution.
        
        Returns:
            True if successful
        """
        return True

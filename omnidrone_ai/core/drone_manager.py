"""
Drone Manager
=============

Main interface for the OmniDrone-AI framework.
Provides unified API for controlling drones across different firmwares.
"""

import asyncio
import logging
from typing import Optional, Dict, List, Callable, Any, Type
from datetime import datetime
import traceback

from .state import (
    DroneState, FlightMode, DroneStatus, FirmwareType,
    Waypoint, Mission, Vector3D, GPSCoordinates, BatteryState
)
from .safety import SafetyMonitor, FailsafeManager, SafetyConfig

logger = logging.getLogger(__name__)


class CommandResult:
    """Result of a drone command."""
    
    def __init__(self, success: bool, message: str = "", data: Any = None):
        self.success = success
        self.message = message
        self.data = data
        self.timestamp = datetime.now()
    
    def __bool__(self):
        return self.success
    
    def __repr__(self):
        return f"CommandResult(success={self.success}, message='{self.message}')"


class DroneManager:
    """
    Main drone management class.
    
    Provides unified interface for all drone operations regardless
    of the underlying firmware or protocol.
    
    Example:
        >>> drone = DroneManager()
        >>> await drone.connect("udp://127.0.0.1:14550", firmware="px4")
        >>> await drone.arm()
        >>> await drone.takeoff(5.0)
        >>> state = drone.get_state()
    """
    
    def __init__(self, config: Optional[Dict] = None):
        """Initialize drone manager.
        
        Args:
            config: Optional configuration dictionary
        """
        self._config = config or {}
        self._driver = None
        self._state = DroneState()
        self._safety_monitor = None
        self._failsafe_manager = None
        self._callbacks: Dict[str, List[Callable]] = {
            'state_update': [],
            'connection': [],
            'disconnection': [],
            'arm': [],
            'disarm': [],
            'takeoff_complete': [],
            'landing_complete': [],
            'waypoint_reached': [],
            'failsafe': [],
            'error': [],
            'battery_warning': [],
            'gps_status_change': [],
        }
        self._command_queue: asyncio.Queue = asyncio.Queue()
        self._running = False
        self._command_task = None
        self._initialized = False
    
    @classmethod
    def create(cls, firmware: str = "px4", **kwargs) -> 'DroneManager':
        """Factory method to create configured drone manager.
        
        Args:
            firmware: Target firmware type
            **kwargs: Additional configuration options
            
        Returns:
            Configured DroneManager instance
        """
        config = {'firmware_type': firmware, **kwargs}
        return cls(config)
    
    async def initialize(self) -> bool:
        """Initialize the drone manager.
        
        Returns:
            True if initialization successful
        """
        if self._initialized:
            return True
        
        try:
            # Initialize safety monitor
            safety_config = SafetyConfig(
                max_altitude=self._config.get('max_altitude', 120),
                max_distance=self._config.get('max_distance', 1000),
                min_battery_percent=self._config.get('min_battery', 20),
                rtl_battery_percent=self._config.get('rtl_battery', 25),
                geofence_enabled=self._config.get('geofence_enabled', True),
                return_on_battery_warning=self._config.get('return_on_battery_warning', True)
            )
            self._safety_monitor = SafetyMonitor(safety_config)
            
            # Initialize failsafe manager
            self._failsafe_manager = FailsafeManager(self)
            
            self._initialized = True
            logger.info("DroneManager initialized")
            return True
            
        except Exception as e:
            logger.error(f"Failed to initialize DroneManager: {e}")
            return False
    
    async def connect(self, connection_string: str, 
                      firmware: str = "px4",
                      timeout: float = 30.0) -> CommandResult:
        """
        Connect to a flight controller.
        
        Args:
            connection_string: Connection string (e.g., "udp://127.0.0.1:14550")
            firmware: Firmware type ("px4", "ardupilot", "betaflight", "inav")
            timeout: Connection timeout in seconds
            
        Returns:
            CommandResult indicating success or failure
        """
        if not self._initialized:
            await self.initialize()
        
        try:
            # Import appropriate driver
            from ..drivers.mavlink_driver import MAVLinkDriver
            from ..drivers.msp_driver import MSPDriver
            
            firmware = firmware.lower()
            
            if firmware in ['px4', 'ardupilot', 'librepilot']:
                self._driver = MAVLinkDriver(firmware_type=firmware)
            elif firmware in ['betaflight', 'inav', 'cleanflight']:
                self._driver = MSPDriver(firmware_type=firmware)
            else:
                return CommandResult(False, f"Unsupported firmware: {firmware}")
            
            # Set connection callback
            self._driver.set_connection_callback(self._on_connection_change)
            self._driver.set_state_callback(self._on_state_update)
            
            # Connect
            success = await self._driver.connect(connection_string, timeout)
            
            if success:
                self._state.status = DroneStatus.CONNECTED
                self._state.firmware_type = FirmwareType(firmware)
                self._emit('connection', {'connected': True})
                logger.info(f"Connected to {firmware} at {connection_string}")
                
                # Start command processing
                self._running = True
                self._command_task = asyncio.create_task(self._process_commands())
                
                return CommandResult(True, f"Connected to {firmware}")
            else:
                return CommandResult(False, "Connection failed")
                
        except Exception as e:
            logger.error(f"Connection error: {e}")
            traceback.print_exc()
            return CommandResult(False, str(e))
    
    async def disconnect(self):
        """Disconnect from the flight controller."""
        if self._driver:
            await self._driver.disconnect()
            self._driver = None
        
        self._running = False
        if self._command_task:
            self._command_task.cancel()
            self._command_task = None
        
        self._state.status = DroneStatus.DISCONNECTED
        self._emit('disconnection', {})
        logger.info("Disconnected from flight controller")
    
    async def arm(self, force: bool = False) -> CommandResult:
        """
        Arm the motors.
        
        Args:
            force: Force arming even with warnings
            
        Returns:
            CommandResult indicating success or failure
        """
        if not self._driver:
            return CommandResult(False, "Not connected")
        
        # Check safety
        if not force:
            safety_check = self._safety_monitor.pre_arm_check(self._state)
            if not safety_check['passed']:
                return CommandResult(False, f"Pre-arm check failed: {safety_check['failures']}")
        
        try:
            success = await self._driver.arm(force)
            if success:
                self._state.armed = True
                self._state.landed = False
                self._emit('arm', {})
                logger.info("Motors armed")
                return CommandResult(True, "Motors armed")
            else:
                return CommandResult(False, "Arming failed")
        except Exception as e:
            logger.error(f"Arming error: {e}")
            return CommandResult(False, str(e))
    
    async def disarm(self, force: bool = False) -> CommandResult:
        """
        Disarm the motors.
        
        Args:
            force: Force disarming
            
        Returns:
            CommandResult indicating success or failure
        """
        if not self._driver:
            return CommandResult(False, "Not connected")
        
        try:
            success = await self._driver.disarm(force)
            if success:
                self._state.armed = False
                self._state.landed = True
                self._state.status = DroneStatus.CONNECTED
                self._emit('disarm', {})
                logger.info("Motors disarmed")
                return CommandResult(True, "Motors disarmed")
            else:
                return CommandResult(False, "Disarming failed")
        except Exception as e:
            logger.error(f"Disarming error: {e}")
            return CommandResult(False, str(e))
    
    async def takeoff(self, altitude: float = 5.0,
                      relative: bool = True) -> CommandResult:
        """
        Initiate takeoff.
        
        Args:
            altitude: Target altitude in meters
            relative: If True, altitude is relative to home position
            
        Returns:
            CommandResult indicating success or failure
        """
        if not self._driver:
            return CommandResult(False, "Not connected")
        
        if not self._state.armed:
            await self.arm()
        
        try:
            success = await self._driver.takeoff(altitude, relative)
            if success:
                logger.info(f"Takeoff initiated to {altitude}m")
                return CommandResult(True, f"Takeoff to {altitude}m initiated")
            else:
                return CommandResult(False, "Takeoff command failed")
        except Exception as e:
            logger.error(f"Takeoff error: {e}")
            return CommandResult(False, str(e))
    
    async def land(self, immediate: bool = False) -> CommandResult:
        """
        Initiate landing.
        
        Args:
            immediate: If True, descend immediately
            
        Returns:
            CommandResult indicating success or failure
        """
        if not self._driver:
            return CommandResult(False, "Not connected")
        
        try:
            success = await self._driver.land(immediate)
            if success:
                logger.info("Landing initiated")
                return CommandResult(True, "Landing initiated")
            else:
                return CommandResult(False, "Landing command failed")
        except Exception as e:
            logger.error(f"Landing error: {e}")
            return CommandResult(False, str(e))
    
    async def return_to_home(self, 
                             altitude: Optional[float] = None) -> CommandResult:
        """
        Return to home position.
        
        Args:
            altitude: Optional RTL altitude override
            
        Returns:
            CommandResult indicating success or failure
        """
        if not self._driver:
            return CommandResult(False, "Not connected")
        
        try:
            success = await self._driver.return_to_home(altitude)
            if success:
                logger.info("RTL initiated")
                return CommandResult(True, "Return to home initiated")
            else:
                return CommandResult(False, "RTL command failed")
        except Exception as e:
            logger.error(f"RTL error: {e}")
            return CommandResult(False, str(e))
    
    async def set_mode(self, mode: FlightMode) -> CommandResult:
        """
        Set flight mode.
        
        Args:
            mode: Target flight mode
            
        Returns:
            CommandResult indicating success or failure
        """
        if not self._driver:
            return CommandResult(False, "Not connected")
        
        try:
            success = await self._driver.set_mode(mode)
            if success:
                self._state.flight_mode = mode
                logger.info(f"Flight mode set to {mode.name}")
                return CommandResult(True, f"Mode set to {mode.name}")
            else:
                return CommandResult(False, "Mode change failed")
        except Exception as e:
            logger.error(f"Mode change error: {e}")
            return CommandResult(False, str(e))
    
    async def hold_position(self) -> CommandResult:
        """Hold current position."""
        return await self.set_mode(FlightMode.POSHOLD)
    
    async def set_velocity(self, vx: float, vy: float, vz: float = 0.0,
                           yaw_rate: float = 0.0) -> CommandResult:
        """
        Set velocity in body frame.
        
        Args:
            vx: Forward velocity (m/s)
            vy: Rightward velocity (m/s)
            vz: Downward velocity (m/s, positive = down)
            yaw_rate: Yaw rate (rad/s)
            
        Returns:
            CommandResult indicating success or failure
        """
        if not self._driver:
            return CommandResult(False, "Not connected")
        
        try:
            success = await self._driver.set_velocity(vx, vy, vz, yaw_rate)
            return CommandResult(success, "Velocity set" if success else "Failed")
        except Exception as e:
            logger.error(f"Velocity control error: {e}")
            return CommandResult(False, str(e))
    
    async def set_position_ned(self, north: float, east: float, 
                               down: float = 0.0) -> CommandResult:
        """
        Set target position in NED frame.
        
        Args:
            north: North position (meters)
            east: East position (meters)
            down: Down position (meters, positive = down)
            
        Returns:
            CommandResult indicating success or failure
        """
        if not self._driver:
            return CommandResult(False, "Not connected")
        
        try:
            success = await self._driver.set_position(north, east, down)
            return CommandResult(success, "Position set" if success else "Failed")
        except Exception as e:
            logger.error(f"Position control error: {e}")
            return CommandResult(False, str(e))
    
    async def set_position_global(self, latitude: float, longitude: float,
                                  altitude: float = 10.0) -> CommandResult:
        """
        Set target position in global coordinates.
        
        Args:
            latitude: Latitude (degrees)
            longitude: Longitude (degrees)
            altitude: Altitude (meters)
            
        Returns:
            CommandResult indicating success or failure
        """
        if not self._driver:
            return CommandResult(False, "Not connected")
        
        try:
            success = await self._driver.set_global_position(latitude, longitude, altitude)
            return CommandResult(success, "Position set" if success else "Failed")
        except Exception as e:
            logger.error(f"Global position error: {e}")
            return CommandResult(False, str(e))
    
    async def set_yaw(self, heading: float, relative: bool = False) -> CommandResult:
        """
        Set yaw angle.
        
        Args:
            heading: Yaw angle (degrees)
            relative: If True, heading is relative to current
            
        Returns:
            CommandResult indicating success or failure
        """
        if not self._driver:
            return CommandResult(False, "Not connected")
        
        try:
            success = await self._driver.set_yaw(heading, relative)
            return CommandResult(success, "Yaw set" if success else "Failed")
        except Exception as e:
            logger.error(f"Yaw control error: {e}")
            return CommandResult(False, str(e))
    
    # Mission management
    async def upload_mission(self, waypoints: List[Dict]) -> CommandResult:
        """
        Upload mission to flight controller.
        
        Args:
            waypoints: List of waypoint dictionaries
            
        Returns:
            CommandResult indicating success or failure
        """
        if not self._driver:
            return CommandResult(False, "Not connected")
        
        try:
            # Convert dictionaries to Waypoint objects
            mission_waypoints = []
            for wp_data in waypoints:
                wp = Waypoint(
                    latitude=wp_data.get('lat', wp_data.get('latitude', 0)),
                    longitude=wp_data.get('lon', wp_data.get('longitude', 0)),
                    altitude=wp_data.get('alt', wp_data.get('altitude', 10)),
                    hold_time=wp_data.get('hold_time', 0),
                    acceptance_radius=wp_data.get('radius', 3),
                    yaw=wp_data.get('yaw', 0)
                )
                mission_waypoints.append(wp)
            
            success = await self._driver.upload_mission(mission_waypoints)
            if success:
                logger.info(f"Mission uploaded with {len(mission_waypoints)} waypoints")
                return CommandResult(True, f"Mission uploaded ({len(mission_waypoints)} waypoints)")
            else:
                return CommandResult(False, "Mission upload failed")
        except Exception as e:
            logger.error(f"Mission upload error: {e}")
            return CommandResult(False, str(e))
    
    async def download_mission(self) -> List[Waypoint]:
        """Download mission from flight controller."""
        if not self._driver:
            return []
        
        return await self._driver.download_mission()
    
    async def clear_mission(self) -> CommandResult:
        """Clear all waypoints from flight controller."""
        if not self._driver:
            return CommandResult(False, "Not connected")
        
        try:
            success = await self._driver.clear_mission()
            if success:
                return CommandResult(True, "Mission cleared")
            return CommandResult(False, "Failed to clear mission")
        except Exception as e:
            logger.error(f"Mission clear error: {e}")
            return CommandResult(False, str(e))
    
    async def start_mission(self) -> CommandResult:
        """Start executing the uploaded mission."""
        if not self._driver:
            return CommandResult(False, "Not connected")
        
        try:
            success = await self._driver.start_mission()
            if success:
                return CommandResult(True, "Mission started")
            return CommandResult(False, "Failed to start mission")
        except Exception as e:
            logger.error(f"Mission start error: {e}")
            return CommandResult(False, str(e))
    
    async def pause_mission(self) -> CommandResult:
        """Pause mission execution."""
        if not self._driver:
            return CommandResult(False, "Not connected")
        
        try:
            success = await self._driver.pause_mission()
            if success:
                return CommandResult(True, "Mission paused")
            return CommandResult(False, "Failed to pause mission")
        except Exception as e:
            logger.error(f"Mission pause error: {e}")
            return CommandResult(False, str(e))
    
    # State access
    def get_state(self) -> DroneState:
        """Get current drone state."""
        return self._state
    
    def get_position(self) -> Vector3D:
        """Get current position (NED)."""
        return self._state.position
    
    def get_velocity(self) -> Vector3D:
        """Get current velocity (NED)."""
        return self._state.velocity
    
    def get_attitude(self) -> tuple:
        """Get current attitude as (roll, pitch, yaw) in degrees."""
        return self._state.get_euler_angles()
    
    def get_battery(self) -> BatteryState:
        """Get battery state."""
        return self._state.battery
    
    def is_connected(self) -> bool:
        """Check if connected to flight controller."""
        return self._state.is_connected()
    
    def is_armed(self) -> bool:
        """Check if motors are armed."""
        return self._state.armed
    
    def is_flying(self) -> bool:
        """Check if drone is in air."""
        return self._state.is_flying()
    
    # Callbacks
    def subscribe(self, event: str, callback: Callable):
        """Subscribe to framework events.
        
        Args:
            event: Event name ('state_update', 'arm', 'disarm', etc.)
            callback: Callback function
        """
        if event in self._callbacks:
            self._callbacks[event].append(callback)
    
    def unsubscribe(self, event: str, callback: Callable):
        """Unsubscribe from framework events."""
        if event in self._callbacks and callback in self._callbacks[event]:
            self._callbacks[event].remove(callback)
    
    def _emit(self, event: str, data: Any = None):
        """Emit event to subscribers."""
        for callback in self._callbacks.get(event, []):
            try:
                if asyncio.iscoroutinefunction(callback):
                    asyncio.create_task(callback(data))
                else:
                    callback(data)
            except Exception as e:
                logger.error(f"Error in event callback: {e}")
    
    def _on_state_update(self, state: DroneState):
        """Handle state update from driver."""
        self._state = state
        self._emit('state_update', state)
        
        # Check failsafe conditions
        if self._failsafe_manager:
            self._failsafe_manager.check(state)
    
    def _on_connection_change(self, connected: bool):
        """Handle connection change."""
        if connected:
            self._state.status = DroneStatus.CONNECTED
            self._emit('connection', {'connected': True})
        else:
            self._state.status = DroneStatus.DISCONNECTED
            self._emit('disconnection', {})
    
    async def _process_commands(self):
        """Process commands from the command queue."""
        while self._running:
            try:
                cmd = await asyncio.wait_for(
                    self._command_queue.get(),
                    timeout=1.0
                )
                await self._execute_command(cmd)
            except asyncio.TimeoutError:
                continue
            except Exception as e:
                logger.error(f"Command processing error: {e}")
    
    async def _execute_command(self, cmd: Dict):
        """Execute a queued command."""
        cmd_type = cmd.get('type')
        args = cmd.get('args', {})
        kwargs = cmd.get('kwargs', {})
        future = cmd.get('future')
        
        try:
            if cmd_type == 'arm':
                result = await self.arm(**kwargs)
            elif cmd_type == 'disarm':
                result = await self.disarm(**kwargs)
            elif cmd_type == 'takeoff':
                result = await self.takeoff(**kwargs)
            elif cmd_type == 'land':
                result = await self.land(**kwargs)
            elif cmd_type == 'rtl':
                result = await self.return_to_home(**kwargs)
            elif cmd_type == 'set_mode':
                result = await self.set_mode(**kwargs)
            elif cmd_type == 'velocity':
                result = await self.set_velocity(**kwargs)
            elif cmd_type == 'position':
                result = await self.set_position_ned(**kwargs)
            elif cmd_type == 'yaw':
                result = await self.set_yaw(**kwargs)
            else:
                result = CommandResult(False, f"Unknown command: {cmd_type}")
            
            if future:
                future.set_result(result)
                
        except Exception as e:
            logger.error(f"Command execution error: {e}")
            if future:
                future.set_exception(e)
    
    async def queue_command(self, cmd_type: str, 
                            timeout: float = 10.0, **kwargs) -> CommandResult:
        """Queue a command for execution.
        
        Args:
            cmd_type: Command type
            timeout: Timeout for command completion
            **kwargs: Command arguments
            
        Returns:
            CommandResult
        """
        loop = asyncio.get_event_loop()
        future = loop.create_future()
        
        await self._command_queue.put({
            'type': cmd_type,
            'kwargs': kwargs,
            'future': future
        })
        
        try:
            return await asyncio.wait_for(future, timeout)
        except asyncio.TimeoutError:
            return CommandResult(False, "Command timeout")
    
    def __del__(self):
        """Cleanup on deletion."""
        if self._running:
            asyncio.create_task(self.disconnect())


async def create_drone(firmware: str = "px4", 
                       connection: Optional[str] = None,
                       **kwargs) -> DroneManager:
    """
    Factory function to create and optionally connect a drone.
    
    Args:
        firmware: Target firmware type
        connection: Optional connection string
        **kwargs: Additional configuration
        
    Returns:
        Connected DroneManager instance
    """
    drone = DroneManager.create(firmware, **kwargs)
    
    if connection:
        await drone.connect(connection, firmware)
    
    return drone

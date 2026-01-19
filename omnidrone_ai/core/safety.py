"""
Safety Monitor and Failsafe Manager
===================================

Provides safety monitoring, geofencing, and automatic failsafe
responses for the OmniDrone-AI framework.
"""

import logging
from typing import Dict, List, Optional, Tuple, Callable
from dataclasses import dataclass, field
from enum import Enum, auto
from datetime import datetime
import math

from .state import DroneState, GPSCoordinates, FlightMode, haversine_distance

logger = logging.getLogger(__name__)


class FailsafeAction(Enum):
    """Failsafe actions."""
    WARNING = auto()
    HOLD = auto()
    RTL = auto()
    LAND = auto()
    EMERGENCY_LAND = auto()
    TERMINATE = auto()


@dataclass
class SafetyConfig:
    """Safety configuration."""
    # Altitude limits
    max_altitude: float = 120.0      # Maximum altitude (meters)
    min_altitude: float = 1.0        # Minimum operating altitude (meters)
    
    # Distance limits
    max_distance: float = 1000.0     # Maximum distance from home (meters)
    
    # Battery limits
    min_battery_percent: int = 20    # Minimum battery to arm
    rtl_battery_percent: int = 25    # Battery level to trigger RTL
    critical_battery_percent: int = 15  # Battery level for emergency
    
    # Geofence
    geofence_enabled: bool = True
    geofence_radius: float = 500.0   # Geofence radius (meters)
    geofence_altitude: float = 100.0 # Geofence ceiling (meters)
    
    # Return on warning
    return_on_battery_warning: bool = True
    return_on_gps_loss: bool = True
    
    # Timeouts
    heartbeat_timeout: float = 2.0   # Heartbeat timeout (seconds)
    rc_loss_timeout: float = 1.0     # RC loss timeout (seconds)


@dataclass
class Geofence:
    """Geofence definition."""
    center: GPSCoordinates
    radius: float  # meters
    ceiling: float  # meters above center
    floor: float = 0.0  # meters above center (0 = ground)
    
    def is_inside(self, position: GPSCoordinates) -> bool:
        """Check if position is inside geofence."""
        # Check horizontal bounds
        distance = haversine_distance(
            self.center.latitude, self.center.longitude,
            position.latitude, position.longitude
        )
        if distance > self.radius:
            return False
        
        # Check vertical bounds
        altitude = position.relative_alt
        if altitude > self.ceiling or altitude < self.floor:
            return False
        
        return True
    
    def get_boundary_distance(self, position: GPSCoordinates) -> float:
        """Get distance to geofence boundary (negative = outside)."""
        # Horizontal distance
        distance = haversine_distance(
            self.center.latitude, self.center.longitude,
            position.latitude, position.longitude
        )
        h_dist = self.radius - distance
        
        # Vertical distance
        v_top = self.ceiling - position.relative_alt
        v_bottom = position.relative_alt - self.floor
        v_dist = min(v_top, v_bottom)
        
        return min(h_dist, v_dist)


class SafetyCheckResult:
    """Result of a safety check."""
    
    def __init__(self):
        self.passed = True
        self.failures: List[str] = []
        self.warnings: List[str] = []
        self.action: Optional[FailsafeAction] = None
    
    def add_failure(self, message: str):
        """Add a failure reason."""
        self.passed = False
        self.failures.append(message)
    
    def add_warning(self, message: str):
        """Add a warning."""
        self.warnings.append(message)
    
    def set_action(self, action: FailsafeAction):
        """Set required failsafe action."""
        self.action = action
    
    def __bool__(self):
        return self.passed
    
    def __repr__(self):
        if self.passed:
            return f"SafetyCheckResult(passed=True, warnings={len(self.warnings)})"
        return f"SafetyCheckResult(passed=False, failures={self.failures})"


class SafetyMonitor:
    """
    Monitors drone safety conditions and provides warnings.
    
    Performs continuous checks on:
    - Altitude
    - Distance from home
    - Battery level
    - GPS status
    - Geofence boundaries
    - Sensor health
    """
    
    def __init__(self, config: SafetyConfig):
        """Initialize safety monitor.
        
        Args:
            config: Safety configuration
        """
        self._config = config
        self._geofence: Optional[Geofence] = None
        self._home_position: Optional[GPSCoordinates] = None
        self._last_check = datetime.now()
        self._callbacks: Dict[str, List[Callable]] = {
            'warning': [],
            'failsafe_action': [],
            'geofence_breach': [],
        }
    
    def set_home_position(self, position: GPSCoordinates):
        """Set home position for distance calculations."""
        self._home_position = position
        self._geofence = Geofence(
            center=position,
            radius=self._config.geofence_radius,
            ceiling=self._config.geofence_altitude
        )
        logger.info(f"Home position set: {position.latitude}, {position.longitude}")
    
    def pre_arm_check(self, state: DroneState) -> SafetyCheckResult:
        """Perform pre-arm safety checks.
        
        Args:
            state: Current drone state
            
        Returns:
            SafetyCheckResult with pass/fail status
        """
        result = SafetyCheckResult()
        
        # Check battery
        battery = state.battery
        if battery.remaining_percent < self._config.min_battery_percent:
            result.add_failure(
                f"Battery too low: {battery.remaining_percent}% "
                f"(minimum: {self._config.min_battery_percent}%)"
            )
        
        # Check GPS if enabled
        if state.gps:
            if state.gps.fix_type.value < 2:
                result.add_warning(
                    f"GPS fix not optimal: {state.gps.fix_type.name}"
                )
            if state.gps.satellites < 10:
                result.add_warning(
                    f"Low satellite count: {state.gps.satellites}"
                )
        
        # Check sensors
        for sensor, healthy in state.sensor_health.items():
            if not healthy:
                result.add_warning(f"Sensor unhealthy: {sensor}")
        
        # Check system status
        if state.status.value >= 6:  # EMERGENCY or ERROR
            result.add_failure(f"System in error state: {state.status.name}")
        
        return result
    
    def check(self, state: DroneState) -> SafetyCheckResult:
        """Perform continuous safety checks during flight.
        
        Args:
            state: Current drone state
            
        Returns:
            SafetyCheckResult with any required actions
        """
        result = SafetyCheckResult()
        self._last_check = datetime.now()
        
        # Check altitude
        altitude = state.gps.relative_alt if state.gps else -state.position.z
        if altitude > self._config.max_altitude:
            result.add_failure(
                f"Altitude exceeded: {altitude:.1f}m "
                f"(maximum: {self._config.max_altitude}m)"
            )
            result.set_action(FailsafeAction.RTL)
        
        # Check distance from home
        if state.gps and self._home_position:
            distance = haversine_distance(
                self._home_position.latitude, self._home_position.longitude,
                state.gps.latitude, state.gps.longitude
            )
            if distance > self._config.max_distance:
                result.add_failure(
                    f"Distance exceeded: {distance:.0f}m "
                    f"(maximum: {self._config.max_distance}m)"
                )
                result.set_action(FailsafeAction.RTL)
            
            # Check geofence
            if self._config.geofence_enabled and self._geofence:
                if not self._geofence.is_inside(state.gps):
                    dist = self._geofence.get_boundary_distance(state.gps)
                    result.add_failure(f"Geofence breach: {dist:.1f}m outside")
                    result.set_action(FailsafeAction.RTL)
                    self._emit('geofence_breach', {'distance': dist})
        
        # Check battery
        battery = state.battery
        if battery.remaining_percent <= self._config.critical_battery_percent:
            result.add_failure(
                f"Critical battery: {battery.remaining_percent}%"
            )
            result.set_action(FailsafeAction.EMERGENCY_LAND)
        elif battery.remaining_percent <= self._config.rtl_battery_percent:
            result.add_warning(
                f"Low battery: {battery.remaining_percent}%"
            )
            if self._config.return_on_battery_warning:
                result.set_action(FailsafeAction.RTL)
        
        # Check GPS loss
        if state.gps and state.gps.fix_type.value == 0:
            result.add_warning("GPS signal lost")
            if self._config.return_on_gps_loss:
                result.set_action(FailsafeAction.HOLD)
        
        # Check for sensor failures
        if not state.sensor_health.get('imu', True):
            result.add_failure("IMU failure")
            result.set_action(FailsafeAction.LAND)
        
        # Emit warnings
        for warning in result.warnings:
            self._emit('warning', {'message': warning})
        
        # Emit failsafe action
        if result.action:
            self._emit('failsafe_action', {
                'action': result.action,
                'reason': result.failures
            })
        
        return result
    
    def get_distance_to_home(self, state: DroneState) -> float:
        """Get distance from current position to home.
        
        Args:
            state: Current drone state
            
        Returns:
            Distance in meters
        """
        if not state.gps or not self._home_position:
            return 0.0
        
        return haversine_distance(
            self._home_position.latitude, self._home_position.longitude,
            state.gps.latitude, state.gps.longitude
        )
    
    def estimate_flight_time(self, state: DroneState) -> float:
        """Estimate remaining flight time based on battery.
        
        Args:
            state: Current drone state
            
        Returns:
            Estimated flight time in seconds
        """
        battery = state.battery
        velocity = state.velocity
        
        if battery.current <= 0:
            return float('inf')
        
        # Calculate current drain rate
        drain_rate = battery.current  # Amperes
        
        # Estimate based on velocity (higher speed = more drain)
        speed = velocity.magnitude()
        base_current = 10.0  # Base current at hover (amps)
        speed_factor = 1.0 + (speed / 10.0)  # More power at higher speeds
        adjusted_drain = drain_rate * speed_factor
        
        if adjusted_drain <= 0:
            return float('inf')
        
        # Calculate remaining capacity
        remaining_ah = (battery.remaining_percent / 100.0) * 5.0  # Assuming 5Ah battery
        remaining_time = (remaining_ah / adjusted_drain) * 3600  # Convert to seconds
        
        return remaining_time
    
    def subscribe(self, event: str, callback: Callable):
        """Subscribe to safety events."""
        if event in self._callbacks:
            self._callbacks[event].append(callback)
    
    def _emit(self, event: str, data: any):
        """Emit event to subscribers."""
        for callback in self._callbacks.get(event, []):
            try:
                if asyncio.iscoroutinefunction(callback):
                    asyncio.create_task(callback(data))
                else:
                    callback(data)
            except Exception as e:
                logger.error(f"Safety callback error: {e}")


class FailsafeManager:
    """
    Manages automatic failsafe responses.
    
    Monitors safety conditions and triggers appropriate
    failsafe actions based on configuration.
    """
    
    def __init__(self, drone_manager):
        """Initialize failsafe manager.
        
        Args:
            drone_manager: Reference to DroneManager
        """
        self._drone = drone_manager
        self._config = SafetyConfig()
        self._last_heartbeat = 0.0
        self._last_rc_update = 0.0
        self._active_failsafe: Optional[FailsafeAction] = None
        self._failsafe_triggers: Dict[FailsafeAction, List[Callable]] = {}
    
    def update_config(self, config: SafetyConfig):
        """Update safety configuration.
        
        Args:
            config: New safety configuration
        """
        self._config = config
        logger.info("Safety configuration updated")
    
    def check(self, state: DroneState):
        """Check for failsafe conditions.
        
        Args:
            state: Current drone state
        """
        current_time = datetime.now().timestamp()
        
        # Check heartbeat
        if state.last_heartbeat > 0:
            heartbeat_age = current_time - state.last_heartbeat
            if heartbeat_age > self._config.heartbeat_timeout:
                self._trigger_failsafe(
                    FailsafeAction.RTL,
                    "Heartbeat timeout"
                )
                return
        
        # Check RC signal
        rc_channels = state.rc_channels
        if rc_channels:
            # Assume channel 4 (yaw) is indicator of valid RC
            if 4 in rc_channels:
                # RC signal present
                pass
        
        # Run safety monitor checks
        if self._drone._safety_monitor:
            result = self._drone._safety_monitor.check(state)
            if result.action:
                self._trigger_failsafe(result.action, result.failures)
    
    def _trigger_failsafe(self, action: FailsafeAction, reason: str):
        """Trigger failsafe action.
        
        Args:
            action: Failsafe action to take
            reason: Reason for failsafe
        """
        # Don't repeat same failsafe
        if self._active_failsafe == action:
            return
        
        logger.warning(f"Failsafe triggered: {action.name} - {reason}")
        self._active_failsafe = action
        
        # Execute appropriate action
        if action == FailsafeAction.RTL:
            asyncio.create_task(self._execute_rtl())
        elif action == FailsafeAction.LAND:
            asyncio.create_task(self._execute_land())
        elif action == FailsafeAction.EMERGENCY_LAND:
            asyncio.create_task(self._execute_emergency_land())
        elif action == FailsafeAction.HOLD:
            asyncio.create_task(self._execute_hold())
        
        # Notify subscribers
        for callback in self._failsafe_triggers.get(action, []):
            callback(action, reason)
    
    async def _execute_rtl(self):
        """Execute return to home."""
        try:
            await self._drone.return_to_home()
        except Exception as e:
            logger.error(f"RTL failsafe failed: {e}")
    
    async def _execute_land(self):
        """Execute landing."""
        try:
            await self._drone.land()
        except Exception as e:
            logger.error(f"Landing failsafe failed: {e}")
    
    async def _execute_emergency_land(self):
        """Execute emergency landing."""
        try:
            # Rapid descent
            await self._drone.set_velocity(0, 0, 2.0)
            await asyncio.sleep(2)
            await self._drone.land(immediate=True)
        except Exception as e:
            logger.error(f"Emergency landing failsafe failed: {e}")
    
    async def _execute_hold(self):
        """Execute position hold."""
        try:
            await self._drone.hold_position()
        except Exception as e:
            logger.error(f"Hold failsafe failed: {e}")
    
    def subscribe_failsafe(self, action: FailsafeAction, callback: Callable):
        """Subscribe to failsafe triggers.
        
        Args:
            action: Failsafe action to subscribe to
            callback: Callback function
        """
        if action not in self._failsafe_triggers:
            self._failsafe_triggers[action] = []
        self._failsafe_triggers[action].append(callback)
    
    def reset_failsafe(self):
        """Reset active failsafe (e.g., after regaining signal)."""
        if self._active_failsafe:
            logger.info(f"Failsafe reset: {self._active_failsafe.name}")
            self._active_failsafe = None

"""
Core Module
===========

Core drone management, state management, and safety monitoring.
"""

from .state import (
    DroneState, FlightMode, DroneStatus, FirmwareType, ProtocolType,
    GPSStatus, BatteryStatus, Vector3D, Quaternion, GPSCoordinates,
    BatteryState, IMUData, Waypoint, Mission, haversine_distance
)
from .drone_manager import DroneManager, CommandResult, create_drone
from .safety import SafetyMonitor, FailsafeManager, SafetyConfig, FailsafeAction

__all__ = [
    # State
    'DroneState',
    'FlightMode',
    'DroneStatus',
    'FirmwareType',
    'ProtocolType',
    'GPSStatus',
    'BatteryStatus',
    'Vector3D',
    'Quaternion',
    'GPSCoordinates',
    'BatteryState',
    'IMUData',
    'Waypoint',
    'Mission',
    'haversine_distance',
    # Manager
    'DroneManager',
    'CommandResult',
    'create_drone',
    # Safety
    'SafetyMonitor',
    'FailsafeManager',
    'SafetyConfig',
    'FailsafeAction',
]

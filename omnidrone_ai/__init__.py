"""
OmniDrone-AI: Unified Autonomous Flight Framework
=================================================

A comprehensive framework integrating multiple open-source drone firmwares
with advanced AI capabilities for autonomous flight, computer vision,
and intelligent navigation.

Supported Firmwares:
- PX4 (MAVLink)
- ArduPilot (MAVLink)
- Betaflight (MSP)
- iNav (MSP)
- Cleanflight (MSP)
- Librepilot (MAVLink)

AI Capabilities:
- Computer Vision (YOLO, OpenCV)
- Obstacle Avoidance
- Path Planning (A*, RRT)
- Visual Servoing
- Autonomous Navigation

Author: MiniMax Agent
Version: 1.0.0
"""

from .core.drone_manager import DroneManager, create_drone
from .core.state import DroneState, FlightMode, DroneStatus
from .core.safety import SafetyMonitor, FailsafeManager

__version__ = "1.0.0"
__author__ = "MiniMax Agent"

__all__ = [
    'DroneManager',
    'create_drone',
    'DroneState',
    'FlightMode',
    'DroneStatus',
    'SafetyMonitor',
    'FailsafeManager',
]

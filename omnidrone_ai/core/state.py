"""
Drone State Definitions
=======================

Defines all state enumerations, data structures, and types
used throughout the OmniDrone-AI framework.
"""

from enum import Enum, auto
from dataclasses import dataclass, field
from typing import Optional, Dict, List, Tuple
from datetime import datetime
import math


class FlightMode(Enum):
    """Flight mode enumerations normalized across all firmwares."""
    # Manual modes
    STABILIZE = auto()
    ACRO = auto()
    ALTHOLD = auto()
    SPORT = auto()
    
    # Autonomous modes
    AUTO = auto()
    GUIDED = auto()
    RTL = auto()
    LAND = auto()
    TAKEOFF = auto()
    FOLLOW_ME = auto()
    POSHOLD = auto()
    CIRCLE = auto()
    
    # Service modes
    BRAKE = auto()
    THROW = auto()
    AVOID = auto()


class DroneStatus(Enum):
    """Overall drone status."""
    DISCONNECTED = auto()
    CONNECTING = auto()
    CONNECTED = auto()
    ARMED = auto()
    IN_AIR = auto()
    LANDING = auto()
    RTL_MODE = auto()
    EMERGENCY = auto()
    ERROR = auto()


class FirmwareType(Enum):
    """Supported firmware types."""
    PX4 = "px4"
    ARDUPILOT = "ardupilot"
    BETAFLIGHT = "betaflight"
    INAV = "inav"
    CLEANFLIGHT = "cleanflight"
    LIBREPILOT = "librepilot"
    PAPARAZZI = "paparazzi"
    UNKNOWN = "unknown"


class ProtocolType(Enum):
    """Communication protocol types."""
    MAVLINK = "mavlink"
    MSP = "msp"
    PPRZLINK = "pprzlink"
    UDB = "udb"


class GPSStatus(Enum):
    """GPS fix status."""
    NO_FIX = 0
    FIX_2D = 1
    FIX_3D = 2
    RTK_FLOAT = 3
    RTK_FIXED = 4


class BatteryStatus(Enum):
    """Battery status indicators."""
    NORMAL = auto()
    WARNING = auto()
    CRITICAL = auto()
    EMPTY = auto()
    ERROR = auto()


@dataclass
class Vector3D:
    """3D vector representation."""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    
    def __add__(self, other: 'Vector3D') -> 'Vector3D':
        return Vector3D(self.x + other.x, self.y + other.y, self.z + other.z)
    
    def __sub__(self, other: 'Vector3D') -> 'Vector3D':
        return Vector3D(self.x - other.x, self.y - other.y, self.z - other.z)
    
    def __mul__(self, scalar: float) -> 'Vector3D':
        return Vector3D(self.x * scalar, self.y * scalar, self.z * scalar)
    
    def magnitude(self) -> float:
        return math.sqrt(self.x**2 + self.y**2 + self.z**2)
    
    def normalize(self) -> 'Vector3D':
        mag = self.magnitude()
        if mag > 0:
            return Vector3D(self.x/mag, self.y/mag, self.z/mag)
        return Vector3D()
    
    def to_list(self) -> List[float]:
        return [self.x, self.y, self.z]
    
    @classmethod
    def from_list(cls, data: List[float]) -> 'Vector3D':
        return cls(x=data[0] if len(data) > 0 else 0,
                   y=data[1] if len(data) > 1 else 0,
                   z=data[2] if len(data) > 2 else 0)


@dataclass
class Quaternion:
    """Quaternion for attitude representation."""
    w: float = 1.0
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    
    def to_euler(self) -> Tuple[float, float, float]:
        """Convert quaternion to Euler angles (roll, pitch, yaw)."""
        roll = math.atan2(2 * (self.w * self.x + self.y * self.z),
                          1 - 2 * (self.x**2 + self.y**2))
        pitch = math.asin(2 * (self.w * self.y - self.z * self.x))
        yaw = math.atan2(2 * (self.w * self.z + self.x * self.y),
                         1 - 2 * (self.y**2 + self.z**2))
        return (roll, pitch, yaw)
    
    @classmethod
    def from_euler(cls, roll: float, pitch: float, yaw: float) -> 'Quaternion':
        """Create quaternion from Euler angles."""
        cr = math.cos(roll / 2)
        sr = math.sin(roll / 2)
        cp = math.cos(pitch / 2)
        sp = math.sin(pitch / 2)
        cy = math.cos(yaw / 2)
        sy = math.sin(yaw / 2)
        
        return cls(
            w=cr * cp * cy + sr * sp * sy,
            x=sr * cp * cy - cr * sp * sy,
            y=cr * sp * cy + sr * cp * sy,
            z=cr * cp * sy - sr * sp * cy
        )
    
    def to_rotation_matrix(self) -> List[List[float]]:
        """Convert quaternion to rotation matrix."""
        w, x, y, z = self.w, self.x, self.y, self.z
        return [
            [1 - 2*(y**2 + z**2), 2*(x*y - w*z), 2*(x*z + w*y)],
            [2*(x*y + w*z), 1 - 2*(x**2 + z**2), 2*(y*z - w*x)],
            [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x**2 + y**2)]
        ]


@dataclass
class GPSCoordinates:
    """GPS coordinates."""
    latitude: float = 0.0      # Degrees
    longitude: float = 0.0     # Degrees
    altitude: float = 0.0      # Meters (AMSL)
    relative_alt: float = 0.0  # Meters (relative to home)
    hdop: float = 0.0          # Horizontal dilution of precision
    satellites: int = 0        # Number of satellites
    fix_type: GPSStatus = GPSStatus.NO_FIX
    
    def to_lla(self) -> Tuple[float, float, float]:
        """Return as (latitude, longitude, altitude) tuple."""
        return (self.latitude, self.longitude, self.altitude)


@dataclass
class BatteryState:
    """Battery state information."""
    voltage: float = 0.0           # Volts
    current: float = 0.0           # Amperes
    remaining_percent: int = 100   # Percentage
    remaining_time: int = 0        # Seconds estimated
    status: BatteryStatus = BatteryStatus.NORMAL
    cell_count: int = 0
    full_voltage: float = 0.0
    empty_voltage: float = 0.0
    
    def capacity_remaining_wh(self, capacity_wh: float) -> float:
        """Calculate remaining capacity in watt-hours."""
        return capacity_wh * (self.remaining_percent / 100.0)


@dataclass
class IMUData:
    """IMU sensor data."""
    accelerometer: Vector3D = field(default_factory=Vector3D)
    gyroscope: Vector3D = field(default_factory=Vector3D)
    magnetometer: Vector3D = field(default_factory=Vector3D)
    temperature: float = 0.0  # Celsius


@dataclass
class DroneState:
    """
    Complete drone state representation.
    Normalized across all supported firmwares.
    """
    # Identity
    system_id: int = 0
    component_id: int = 0
    firmware_type: FirmwareType = FirmwareType.UNKNOWN
    
    # Position (NED frame, meters)
    position: Vector3D = field(default_factory=Vector3D)
    
    # Velocity (NED frame, m/s)
    velocity: Vector3D = field(default_factory=Vector3D)
    
    # Global position (if GPS available)
    gps: Optional[GPSCoordinates] = None
    
    # Attitude
    attitude: Quaternion = field(default_factory=Quaternion)
    
    # Angular rates (rad/s)
    angular_velocity: Vector3D = field(default_factory=Vector3D)
    
    # Battery
    battery: BatteryState = field(default_factory=BatteryState)
    
    # Flight status
    armed: bool = False
    landed: bool = True
    flight_mode: FlightMode = FlightMode.STABILIZE
    status: DroneStatus = DroneStatus.DISCONNECTED
    
    # RC input
    rc_channels: Dict[int, float] = field(default_factory=dict)
    
    # IMU data
    imu: IMUData = field(default_factory=IMUData)
    
    # System health
    sensor_health: Dict[str, bool] = field(default_factory=dict)
    error_count: int = 0
    warnings: List[str] = field(default_factory=list)
    
    # Timing
    timestamp: datetime = field(default_factory=datetime.now)
    last_heartbeat: float = 0.0
    
    # Version info
    firmware_version: str = ""
    framework_version: str = "1.0.0"
    
    def get_euler_angles(self) -> Tuple[float, float, float]:
        """Get Euler angles in degrees."""
        roll, pitch, yaw = self.attitude.to_euler()
        return (
            math.degrees(roll),
            math.degrees(pitch),
            math.degrees(yaw)
        )
    
    def altitude_agl(self) -> float:
        """Get altitude above ground level."""
        if self.gps:
            return self.gps.relative_alt
        return -self.position.z  # NED: z is down
    
    def is_flying(self) -> bool:
        """Check if drone is in air."""
        return self.status in (DroneStatus.IN_AIR, DroneStatus.LANDING, 
                               DroneStatus.RTL_MODE)
    
    def is_connected(self) -> bool:
        """Check if drone is connected."""
        return self.status not in (DroneStatus.DISCONNECTED, DroneStatus.ERROR)


@dataclass
class Waypoint:
    """Mission waypoint."""
    latitude: float = 0.0
    longitude: float = 0.0
    altitude: float = 0.0  # Meters
    hold_time: float = 0.0  # Seconds
    acceptance_radius: float = 3.0  # Meters
    pass_radius: float = 0.0  # Meters
    yaw: float = 0.0  # Degrees
    auto_continue: bool = True
    command: int = 16  # MAVLink NAV_WAYPOINT
    frame: int = 3  # MAV_FRAME_GLOBAL_RELATIVE_ALT
    
    def to_dict(self) -> Dict:
        return {
            'latitude': self.latitude,
            'longitude': self.longitude,
            'altitude': self.altitude,
            'hold_time': self.hold_time,
            'acceptance_radius': self.acceptance_radius,
            'yaw': self.yaw,
            'auto_continue': self.auto_continue
        }


@dataclass
class Mission:
    """Flight mission."""
    waypoints: List[Waypoint] = field(default_factory=list)
    current_waypoint: int = 0
    mission_planned: bool = False
    last_upload: Optional[datetime] = None
    
    def add_waypoint(self, wp: Waypoint):
        """Add a waypoint to the mission."""
        self.waypoints.append(wp)
    
    def clear(self):
        """Clear all waypoints."""
        self.waypoints.clear()
        self.current_waypoint = 0
        self.mission_planned = False
    
    def total_distance(self) -> float:
        """Calculate total mission distance."""
        if len(self.waypoints) < 2:
            return 0.0
        
        total = 0.0
        for i in range(1, len(self.waypoints)):
            wp1 = self.waypoints[i-1]
            wp2 = self.waypoints[i]
            dist = haversine_distance(
                wp1.latitude, wp1.longitude,
                wp2.latitude, wp2.longitude
            )
            total += dist
        
        # Add vertical distance
        alt_diff = abs(self.waypoints[-1].altitude - self.waypoints[0].altitude)
        return total + alt_diff


def haversine_distance(lat1: float, lon1: float, 
                       lat2: float, lon2: float) -> float:
    """Calculate distance between two GPS coordinates in meters."""
    R = 6371000  # Earth radius in meters
    
    lat1_rad = math.radians(lat1)
    lat2_rad = math.radians(lat2)
    delta_lat = math.radians(lat2 - lat1)
    delta_lon = math.radians(lon2 - lon1)
    
    a = (math.sin(delta_lat/2)**2 + 
         math.cos(lat1_rad) * math.cos(lat2_rad) * math.sin(delta_lon/2)**2)
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
    
    return R * c

"""
Utilities Module
================

Utility functions and classes for the OmniDrone-AI framework.
Includes PID controllers, geometric calculations, and helper functions.
"""

import math
import logging
from typing import Tuple, List, Optional
from dataclasses import dataclass

logger = logging.getLogger(__name__)


@dataclass
class PIDConfig:
    """PID controller configuration."""
    kp: float = 1.0  # Proportional gain
    ki: float = 0.0  # Integral gain
    kd: float = 0.0  # Derivative gain
    output_min: float = -1.0  # Minimum output
    output_max: float = 1.0  # Maximum output
    integral_min: float = -1.0  # Integral windup limit
    integral_max: float = 1.0
    derivative_filter: float = 0.0  # Derivative filter coefficient


class PIDController:
    """
    PID (Proportional-Integral-Derivative) Controller.
    
    Standard PID controller with anti-windup and derivative filtering.
    """
    
    def __init__(self, config: Optional[PIDConfig] = None):
        """Initialize PID controller.
        
        Args:
            config: PID configuration
        """
        self._config = config or PIDConfig()
        
        # State
        self._integral = 0.0
        self._prev_error = 0.0
        self._prev_measurement = 0.0
        self._prev_output = 0.0
        self._last_time = 0.0
    
    def reset(self):
        """Reset controller state."""
        self._integral = 0.0
        self._prev_error = 0.0
        self._prev_measurement = 0.0
        self._prev_output = 0.0
    
    def compute(self, setpoint: float, measurement: float, 
                dt: float, feedforward: float = 0.0) -> float:
        """
        Compute PID output.
        
        Args:
            setpoint: Target value
            measurement: Current measured value
            dt: Time step in seconds
            feedforward: Feedforward term
            
        Returns:
            Control output
        """
        if dt <= 0:
            return self._prev_output
        
        # Calculate error
        error = setpoint - measurement
        
        # Proportional term
        proportional = self._config.kp * error
        
        # Integral term
        self._integral += self._config.ki * error * dt
        self._integral = max(self._config.integral_min, 
                            min(self._config.integral_max, self._integral))
        integral = self._integral
        
        # Derivative term (on measurement to avoid derivative kick)
        derivative = 0.0
        if self._config.kd > 0 and dt > 0:
            if self._config.derivative_filter > 0:
                # Filtered derivative
                alpha = self._config.derivative_filter
                d_measurement = (measurement - self._prev_measurement) / dt
                derivative = self._config.kd * alpha * d_measurement + \
                            (1 - alpha) * self._prev_error
            else:
                derivative = self._config.kd * (error - self._prev_error) / dt
        
        # Compute output
        output = proportional + integral + derivative + feedforward
        
        # Clamp output
        output = max(self._config.output_min, 
                    min(self._config.output_max, output))
        
        # Store state
        self._prev_error = error
        self._prev_measurement = measurement
        self._prev_output = output
        self._last_time = dt
        
        return output
    
    def compute_2d(self, setpoint: Tuple[float, float],
                   measurement: Tuple[float, float],
                   dt: float) -> Tuple[float, float]:
        """
        Compute PID output for 2D vector.
        
        Args:
            setpoint: Target (x, y)
            measurement: Current (x, y)
            dt: Time step
            
        Returns:
            Control output (x, y)
        """
        return (
            self.compute(setpoint[0], measurement[0], dt),
            self.compute(setpoint[1], measurement[1], dt)
        )
    
    def compute_3d(self, setpoint: Tuple[float, float, float],
                   measurement: Tuple[float, float, float],
                   dt: float) -> Tuple[float, float, float]:
        """
        Compute PID output for 3D vector.
        
        Args:
            setpoint: Target (x, y, z)
            measurement: Current (x, y, z)
            dt: Time step
            
        Returns:
            Control output (x, y, z)
        """
        return (
            self.compute(setpoint[0], measurement[0], dt),
            self.compute(setpoint[1], measurement[1], dt),
            self.compute(setpoint[2], measurement[2], dt)
        )


class CascadedPID:
    """
    Cascaded PID controller for multi-axis control.
    
    Provides outer loop (position) and inner loop (rate) control.
    """
    
    def __init__(self, position_config: PIDConfig, rate_config: PIDConfig):
        """Initialize cascaded PID.
        
        Args:
            position_config: Position loop configuration
            rate_config: Rate loop configuration
        """
        self._position_pid = PIDController(position_config)
        self._rate_pid = PIDController(rate_config)
    
    def reset(self):
        """Reset all controllers."""
        self._position_pid.reset()
        self._rate_pid.reset()
    
    def compute(self, position_setpoint: float, rate_setpoint: float,
                position_measurement: float, rate_measurement: float,
                dt: float) -> float:
        """
        Compute cascaded PID output.
        
        Args:
            position_setpoint: Target position
            rate_setpoint: Target rate (feedforward)
            position_measurement: Current position
            rate_measurement: Current rate
            dt: Time step
            
        Returns:
            Control output
        """
        # Outer loop: position error -> rate setpoint
        rate_cmd = self._position_pid.compute(
            position_setpoint, position_measurement, dt, rate_setpoint
        )
        
        # Inner loop: rate error -> output
        output = self._rate_pid.compute(
            rate_cmd, rate_measurement, dt
        )
        
        return output
    
    def compute_3d(self, pos_setpoint: Tuple[float, float, float],
                   rate_setpoint: Tuple[float, float, float],
                   pos_measurement: Tuple[float, float, float],
                   rate_measurement: Tuple[float, float, float],
                   dt: float) -> Tuple[float, float, float]:
        """Compute 3D cascaded PID."""
        return (
            self.compute(pos_setpoint[0], rate_setpoint[0],
                        pos_measurement[0], rate_measurement[0], dt),
            self.compute(pos_setpoint[1], rate_setpoint[1],
                        pos_measurement[1], rate_measurement[1], dt),
            self.compute(pos_setpoint[2], rate_setpoint[2],
                        pos_measurement[2], rate_measurement[2], dt)
        )


def euler_to_quaternion(roll: float, pitch: float, 
                        yaw: float) -> Tuple[float, float, float, float]:
    """
    Convert Euler angles to quaternion.
    
    Args:
        roll: Roll angle in radians
        pitch: Pitch angle in radians
        yaw: Yaw angle in radians
        
    Returns:
        Quaternion (w, x, y, z)
    """
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    
    return (w, x, y, z)


def quaternion_to_euler(w: float, x: float, y: float, 
                        z: float) -> Tuple[float, float, float]:
    """
    Convert quaternion to Euler angles.
    
    Args:
        Quaternion components (w, x, y, z)
        
    Returns:
        Euler angles (roll, pitch, yaw) in radians
    """
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x**2 + y**2))
    pitch = math.asin(2 * (w * y - z * x))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y**2 + z**2))
    
    return (roll, pitch, yaw)


def quaternion_multiply(q1: Tuple[float, float, float, float],
                        q2: Tuple[float, float, float, float]
                        ) -> Tuple[float, float, float, float]:
    """
    Multiply two quaternions.
    
    Args:
        q1: First quaternion
        q2: Second quaternion
        
        Returns:
            Product quaternion
    """
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    
    w = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2
    x = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2
    y = w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2
    z = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2
    
    return (w, x, y, z)


def rotate_vector_by_quaternion(v: Tuple[float, float, float],
                                 q: Tuple[float, float, float, float]
                                 ) -> Tuple[float, float, float]:
    """
    Rotate a vector by a quaternion.
    
    Args:
        v: Vector to rotate
        q: Rotation quaternion
        
    Returns:
        Rotated vector
    """
    # Convert vector to pure quaternion
    v_quat = (0, v[0], v[1], v[2])
    
    # Rotate: v' = q * v * q_inv
    q_inv = (q[0], -q[1], -q[2], -q[3])
    result = quaternion_multiply(quaternion_multiply(q, v_quat), q_inv)
    
    return (result[1], result[2], result[3])


def ned_to_enu(position: Tuple[float, float, float]
               ) -> Tuple[float, float, float]:
    """
    Convert NED position to ENU.
    
    Args:
        position: NED position (x, y, z)
        
    Returns:
        ENU position
    """
    return (position[1], position[0], -position[2])


def enu_to_ned(position: Tuple[float, float, float]
               ) -> Tuple[float, float, float]:
    """
    Convert ENU position to NED.
    
    Args:
        position: ENU position (x, y, z)
        
    Returns:
        NED position
    """
    return (position[1], position[0], -position[2])


def lla_to_ecef(lat: float, lon: float, alt: float
                ) -> Tuple[float, float, float]:
    """
    Convert LLA (Latitude, Longitude, Altitude) to ECEF coordinates.
    
    Args:
        lat: Latitude in degrees
        lon: Longitude in degrees
        alt: Altitude in meters
        
    Returns:
        ECEF coordinates (x, y, z) in meters
    """
    # WGS84 parameters
    a = 6378137.0  # Semi-major axis
    e = 8.181919e-2  # First eccentricity
    
    # Convert to radians
    lat_rad = math.radians(lat)
    lon_rad = math.radians(lon)
    
    # Prime vertical radius of curvature
    N = a / math.sqrt(1 - e**2 * math.sin(lat_rad)**2)
    
    # ECEF coordinates
    x = (N + alt) * math.cos(lat_rad) * math.cos(lon_rad)
    y = (N + alt) * math.cos(lat_rad) * math.sin(lon_rad)
    z = (N * (1 - e**2) + alt) * math.sin(lat_rad)
    
    return (x, y, z)


def ecef_to_lla(x: float, y: float, z: float
                ) -> Tuple[float, float, float]:
    """
    Convert ECEF coordinates to LLA.
    
    Args:
        ECEF coordinates (x, y, z) in meters
        
    Returns:
        LLA (latitude, longitude, altitude) in degrees/meters
    """
    # WGS84 parameters
    a = 6378137.0
    e = 8.181919e-2
    e2 = e**2
    
    # Calculate longitude
    lon = math.atan2(y, x)
    
    # Calculate latitude using iterative method
    p = math.sqrt(x**2 + y**2)
    lat = math.atan2(z, p * (1 - e2))
    
    for _ in range(10):
        N = a / math.sqrt(1 - e2 * math.sin(lat)**2)
        lat = math.atan2(z + e2 * N * math.sin(lat), p)
    
    # Calculate altitude
    N = a / math.sqrt(1 - e2 * math.sin(lat)**2)
    alt = p / math.cos(lat) - N
    
    return (math.degrees(lat), math.degrees(lon), alt)


def calculate_distance_3d(p1: Tuple[float, float, float],
                          p2: Tuple[float, float, float]) -> float:
    """
    Calculate Euclidean distance between two 3D points.
    
    Args:
        p1: First point
        p2: Second point
        
    Returns:
        Distance
    """
    return math.sqrt(
        (p2[0] - p1[0])**2 +
        (p2[1] - p1[1])**2 +
        (p2[2] - p1[2])**2
    )


def normalize_vector(v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """
    Normalize a 3D vector.
    
    Args:
        v: Vector to normalize
        
    Returns:
        Normalized vector
    """
    magnitude = math.sqrt(v[0]**2 + v[1]**2 + v[2]**2)
    if magnitude > 0:
        return (v[0] / magnitude, v[1] / magnitude, v[2] / magnitude)
    return (0.0, 0.0, 0.0)


def cross_product(a: Tuple[float, float, float],
                  b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """
    Calculate cross product of two 3D vectors.
    
    Args:
        a: First vector
        b: Second vector
        
    Returns:
        Cross product
    """
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0]
    )


def dot_product(a: Tuple[float, float, float],
                b: Tuple[float, float, float]) -> float:
    """
    Calculate dot product of two 3D vectors.
    
    Args:
        a: First vector
        b: Second vector
        
    Returns:
        Dot product
    """
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def smooth_trajectory(points: List[Tuple[float, float, float]],
                      num_points: int = 100
                      ) -> List[Tuple[float, float, float]]:
    """
    Smooth a trajectory using interpolation.
    
    Args:
        points: List of waypoints
        num_points: Number of points in smoothed trajectory
        
    Returns:
        Smoothed trajectory
    """
    if len(points) < 2:
        return points
    
    # Simple linear interpolation
    smoothed = []
    total_length = 0
    lengths = [0]
    
    for i in range(1, len(points)):
        dist = calculate_distance_3d(points[i-1], points[i])
        total_length += dist
        lengths.append(total_length)
    
    for i in range(num_points):
        target_dist = total_length * i / (num_points - 1)
        
        # Find segment
        for j in range(len(lengths) - 1):
            if lengths[j] <= target_dist <= lengths[j + 1]:
                segment_start = points[j]
                segment_end = points[j + 1]
                segment_length = lengths[j + 1] - lengths[j]
                t = (target_dist - lengths[j]) / segment_length if segment_length > 0 else 0
                
                point = (
                    segment_start[0] + t * (segment_end[0] - segment_start[0]),
                    segment_start[1] + t * (segment_end[1] - segment_start[1]),
                    segment_start[2] + t * (segment_end[2] - segment_start[2])
                )
                smoothed.append(point)
                break
    
    return smoothed

"""
Utilities Module
================

Utility functions and helper classes for the OmniDrone-AI framework.
"""

from .geometry import (
    PIDController,
    PIDConfig,
    CascadedPID,
    euler_to_quaternion,
    quaternion_to_euler,
    quaternion_multiply,
    rotate_vector_by_quaternion,
    ned_to_enu,
    enu_to_ned,
    lla_to_ecef,
    ecef_to_lla,
    calculate_distance_3d,
    normalize_vector,
    cross_product,
    dot_product,
    smooth_trajectory,
)

__all__ = [
    # PID Controllers
    'PIDController',
    'PIDConfig',
    'CascadedPID',
    # Geometry
    'euler_to_quaternion',
    'quaternion_to_euler',
    'quaternion_multiply',
    'rotate_vector_by_quaternion',
    'ned_to_enu',
    'enu_to_ned',
    'lla_to_ecef',
    'ecef_to_lla',
    'calculate_distance_3d',
    'normalize_vector',
    'cross_product',
    'dot_product',
    'smooth_trajectory',
]

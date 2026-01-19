"""
AI Module
=========

Artificial intelligence and machine learning capabilities
for the OmniDrone-AI framework.
"""

from .vision import (
    VisionEngine,
    VisionConfig,
    CameraSource,
    USBCamera,
    RTSPCamera,
    ObjectDetector,
    YOLODetector,
    ColorDetector,
    ObjectTracker,
    VisualServoController,
    DetectionClass,
    DetectedObject,
    BoundingBox,
)

from .navigation import (
    NavigationEngine,
    OccupancyGrid,
    AStarPlanner,
    RRTPlanner,
    PlannerType,
    Pose,
    WaypointPath,
)

from .obstacle_avoidance import (
    ObstacleAvoidanceEngine,
    AvoidanceConfig,
    VectorFieldHistogram,
    PotentialFieldAvoidance,
    DepthCameraProcessor,
    Obstacle,
    AvoidanceVector,
    SensorType,
)

__all__ = [
    # Vision
    'VisionEngine',
    'VisionConfig',
    'CameraSource',
    'USBCamera',
    'RTSPCamera',
    'ObjectDetector',
    'YOLODetector',
    'ColorDetector',
    'ObjectTracker',
    'VisualServoController',
    'DetectionClass',
    'DetectedObject',
    'BoundingBox',
    # Navigation
    'NavigationEngine',
    'OccupancyGrid',
    'AStarPlanner',
    'RRTPlanner',
    'PlannerType',
    'Pose',
    'WaypointPath',
    # Obstacle Avoidance
    'ObstacleAvoidanceEngine',
    'AvoidanceConfig',
    'VectorFieldHistogram',
    'PotentialFieldAvoidance',
    'DepthCameraProcessor',
    'Obstacle',
    'AvoidanceVector',
    'SensorType',
]

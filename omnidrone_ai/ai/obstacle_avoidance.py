"""
AI Obstacle Avoidance Module
============================

Obstacle detection and avoidance using various sensor inputs
including lidar, depth cameras, and computer vision.
"""

import asyncio
import logging
import math
from typing import Optional, Dict, List, Callable, Tuple, Any
from dataclasses import dataclass, field
from enum import Enum, auto
import numpy as np

from ..core.state import Vector3D

logger = logging.getLogger(__name__)


class SensorType(Enum):
    """Types of obstacle detection sensors."""
    LIDAR = "lidar"
    ULTRASONIC = "ultrasonic"
    STEREO_CAMERA = "stereo_camera"
    DEPTH_CAMERA = "depth_camera"
    MONO_CAMERA = "mono_camera"
    RADAR = "radar"


@dataclass
class Obstacle:
    """Obstacle detected by sensors."""
    position: Tuple[float, float, float]  # Relative position (body frame)
    distance: float  # Distance to obstacle in meters
    size: Tuple[float, float, float]  # Approximate size
    type: str = "unknown"
    confidence: float = 1.0
    timestamp: float = 0.0
    source: SensorType = SensorType.MONO_CAMERA


@dataclass
class AvoidanceVector:
    """Avoidance velocity vector."""
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    yaw_rate: float = 0.0
    confidence: float = 1.0
    reason: str = ""


@dataclass
class AvoidanceConfig:
    """Obstacle avoidance configuration."""
    # Detection
    min_obstacle_distance: float = 1.0  # Minimum distance to obstacle
    max_obstacle_distance: float = 10.0  # Maximum detection range
    
    # Avoidance
    avoidance_speed: float = 1.0  # Speed during avoidance
    avoidance_gain: float = 1.0  # Gain for avoidance response
    
    # Reactive zone
    reactive_angle: float = 45.0  # Reactive zone angle in degrees
    side_avoidance_weight: float = 0.5  # Weight for side avoidance
    
    # Algorithm
    algorithm: str = "vector_field"  # "vector_field", "potential_field", "vfh"
    
    # Emergency
    emergency_stop_distance: float = 0.5  # Distance for emergency stop
    emergency_vertical: bool = True  # Allow vertical avoidance


class VectorFieldHistogram:
    """
    Vector Field Histogram (VFH) obstacle avoidance algorithm.
    """
    
    def __init__(self, config: AvoidanceConfig):
        self._config = config
        self._histogram_resolution = 5  # degrees per bin
        self._num_bins = 360 // self._histogram_resolution
        self._histogram = np.zeros(self._num_bins)
        self._sector_threshold = 15  # sectors
        self._binary_histogram = np.zeros(self._num_bins)
    
    def update(self, obstacles: List[Obstacle], 
               current_heading: float = 0.0) -> Tuple[float, List[float]]:
        """
        Update histogram and find best direction.
        
        Args:
            obstacles: List of detected obstacles
            current_heading: Current drone heading in degrees
            
        Returns:
            Tuple of (best_direction, all_directions)
        """
        # Clear histogram
        self._histogram = np.zeros(self._num_bins)
        
        # Populate histogram from obstacles
        for obstacle in obstacles:
            # Calculate angle to obstacle
            angle_rad = math.atan2(obstacle.position[1], obstacle.position[0])
            angle_deg = math.degrees(angle_rad)
            
            # Normalize to 0-360
            if angle_deg < 0:
                angle_deg += 360
            
            # Calculate distance
            distance = obstacle.distance
            
            # Map to histogram bins
            bin_width = 360 / self._num_bins
            
            # Obstacle influence based on distance
            influence = max(0, (self._config.max_obstacle_distance - distance) / 
                           self._config.max_obstacle_distance)
            
            # Add to histogram
            center_bin = int(angle_deg / bin_width) % self._num_bins
            
            # Spread influence across bins
            spread = int(3 + influence * 5)  # Closer obstacles affect more bins
            for i in range(center_bin - spread, center_bin + spread + 1):
                bin_idx = i % self._num_bins
                self._histogram[bin_idx] += influence * obstacle.confidence
        
        # Create binary histogram
        threshold = self._sector_threshold / 100.0
        self._binary_histogram = (self._histogram > threshold).astype(float)
        
        # Find valleys (low-cost directions)
        valleys = self._find_valleys()
        
        # Select best valley
        if not valleys:
            return (current_heading, [])
        
        # Find valley closest to current heading
        current_bin = int(current_heading / (360 / self._num_bins)) % self._num_bins
        
        best_valley = None
        best_distance = float('inf')
        
        for valley in valleys:
            for bin_idx in valley:
                dist = abs(bin_idx - current_bin)
                dist = min(dist, self._num_bins - dist)
                if dist < best_distance:
                    best_distance = dist
                    best_valley = valley
        
        if best_valley:
            # Find center of best valley
            best_direction = sum(best_valley) / len(best_valley) * (360 / self._num_bins)
            return (best_direction % 360, valleys)
        
        return (current_heading, [])
    
    def _find_valleys(self) -> List[List[int]]:
        """Find valleys (wide passages) in histogram.
        
        Returns:
            List of valley bin indices
        """
        valleys = []
        current_valley = []
        in_valley = False
        
        for i in range(self._num_bins * 2):  # Wrap around
            idx = i % self._num_bins
            
            if self._binary_histogram[idx] == 0 and not in_valley:
                current_valley = [idx]
                in_valley = True
            elif self._binary_histogram[idx] == 0 and in_valley:
                current_valley.append(idx)
            elif self._binary_histogram[idx] == 1 and in_valley:
                if len(current_valley) >= 1:  # Single-bin passages are valid
                    valleys.append(current_valley)
                current_valley = []
                in_valley = False
        
        return valleys


class PotentialFieldAvoidance:
    """
    Potential Field based obstacle avoidance.
    Uses attractive forces to goal and repulsive forces from obstacles.
    """
    
    def __init__(self, config: AvoidanceConfig):
        self._config = config
        self._eta = 1.0  # Repulsive potential gain
        self._zeta = 0.5  # Attractive potential gain
        self._rho_0 = 2.0  # Radius of influence
    
    def compute_velocity(self, obstacles: List[Obstacle],
                         goal_direction: Tuple[float, float, float],
                         current_velocity: Tuple[float, float, float]
                         ) -> Tuple[float, float, float, float]:
        """
        Compute avoidance velocity using potential fields.
        
        Args:
            obstacles: List of detected obstacles
            goal_direction: Direction to goal (normalized)
            current_velocity: Current velocity
            
        Returns:
            Tuple of (vx, vy, vz, yaw_rate)
        """
        # Attractive force to goal
        goal_force = (
            self._zeta * goal_direction[0],
            self._zeta * goal_direction[1],
            self._zeta * goal_direction[2]
        )
        
        # Repulsive forces from obstacles
        repulsion = [0.0, 0.0, 0.0]
        
        for obstacle in obstacles:
            # Vector from obstacle to drone
            to_drone = (
                obstacle.position[0],
                obstacle.position[1],
                obstacle.position[2]
            )
            
            distance = obstacle.distance
            if distance < self._config.min_obstacle_distance:
                distance = self._config.min_obstacle_distance
            
            # Repulsive potential gradient
            if distance < self._rho_0:
                for i in range(3):
                    diff = to_drone[i]
                    if diff != 0:
                        repulsion[i] += (self._eta / (distance ** 2)) * (diff / distance)
        
        # Combine forces
        total_force = (
            goal_force[0] + repulsion[0],
            goal_force[1] + repulsion[1],
            goal_force[2] + repulsion[2]
        )
        
        # Limit velocity
        max_speed = self._config.avoidance_speed
        magnitude = math.sqrt(sum(f**2 for f in total_force))
        
        if magnitude > max_speed:
            total_force = tuple(f / magnitude * max_speed for f in total_force)
        
        # Calculate yaw rate from lateral velocity
        yaw_rate = math.atan2(total_force[1], total_force[0]) * self._config.avoidance_gain
        
        return (
            total_force[0] * self._config.avoidance_gain,
            total_force[1] * self._config.avoidance_gain,
            total_force[2] * self._config.avoidance_gain,
            yaw_rate
        )


class ObstacleAvoidanceEngine:
    """
    Main obstacle avoidance engine.
    
    Integrates multiple sensor inputs and avoidance algorithms
    to produce safe velocity commands.
    """
    
    def __init__(self, config: Optional[AvoidanceConfig] = None):
        """Initialize obstacle avoidance engine.
        
        Args:
            config: Optional configuration
        """
        self._config = config or AvoidanceConfig()
        
        # Algorithms
        self._vfh = VectorFieldHistogram(self._config)
        self._potential = PotentialFieldAvoidance(self._config)
        
        # State
        self._obstacles: List[Obstacle] = []
        self._last_velocity: Tuple[float, float, float, float] = (0, 0, 0, 0)
        self._emergency_stop = False
        
        # Callbacks
        self._callbacks: Dict[str, List[Callable]] = {
            'obstacle_detected': [],
            'avoidance_command': [],
            'emergency_stop': [],
        }
    
    def add_obstacle(self, obstacle: Obstacle):
        """Add detected obstacle to processing queue.
        
        Args:
            obstacle: Detected obstacle
        """
        # Remove old obstacles from same direction
        self._obstacles = [
            o for o in self._obstacles
            if abs(o.position[0] - obstacle.position[0]) > 0.1 or
               abs(o.position[1] - obstacle.position[1]) > 0.1 or
               abs(o.position[2] - obstacle.position[2]) > 0.1
        ]
        self._obstacles.append(obstacle)
    
    def set_obstacles(self, obstacles: List[Obstacle]):
        """Set all detected obstacles.
        
        Args:
            obstacles: List of detected obstacles
        """
        self._obstacles = obstacles
    
    def compute_avoidance_velocity(self,
                                    goal_direction: Tuple[float, float, float],
                                    current_velocity: Tuple[float, float, float],
                                    current_heading: float = 0.0
                                    ) -> AvoidanceVector:
        """
        Compute velocity command with obstacle avoidance.
        
        Args:
            goal_direction: Direction to goal (normalized)
            current_velocity: Current velocity
            current_heading: Current heading in degrees
            
        Returns:
            AvoidanceVector with velocity commands
        """
        # Check for emergency stop
        for obstacle in self._obstacles:
            if obstacle.distance < self._config.emergency_stop_distance:
                self._emergency_stop = True
                self._emit('emergency_stop', {'obstacle': obstacle})
                return AvoidanceVector(
                    vx=0, vy=0, vz=0, yaw_rate=0,
                    confidence=1.0,
                    reason="Emergency stop"
                )
        
        self._emergency_stop = False
        
        # Filter nearby obstacles
        nearby_obstacles = [
            o for o in self._obstacles
            if o.distance < self._config.max_obstacle_distance
        ]
        
        if not nearby_obstacles:
            return AvoidanceVector(
                vx=goal_direction[0],
                vy=goal_direction[1],
                vz=goal_direction[2],
                confidence=1.0,
                reason="Clear path"
            )
        
        # Emit obstacle detected event
        self._emit('obstacle_detected', {'count': len(nearby_obstacles)})
        
        # Choose algorithm based on configuration
        if self._config.algorithm == "vfh":
            return self._compute_vfh_avoidance(
                nearby_obstacles, goal_direction, current_heading
            )
        else:
            return self._compute_potential_avoidance(
                nearby_obstacles, goal_direction, current_velocity
            )
    
    def _compute_vfh_avoidance(self,
                                obstacles: List[Obstacle],
                                goal_direction: Tuple[float, float, float],
                                current_heading: float
                                ) -> AvoidanceVector:
        """Compute avoidance using VFH algorithm."""
        best_direction, valleys = self._vfh.update(obstacles, current_heading)
        
        # Convert direction to velocity
        direction_rad = math.radians(best_direction)
        
        vx = math.cos(direction_rad) * self._config.avoidance_speed
        vy = math.sin(direction_rad) * self._config.avoidance_speed
        
        # Calculate yaw rate
        yaw_rate = math.atan2(vy, vx) * self._config.avoidance_gain
        
        reason = f"VFH: {len(valleys)} passages" if valleys else "No passage found"
        
        return AvoidanceVector(
            vx=vx, vy=vy, vz=0, yaw_rate=yaw_rate,
            confidence=0.8 if valleys else 0.0,
            reason=reason
        )
    
    def _compute_potential_avoidance(self,
                                      obstacles: List[Obstacle],
                                      goal_direction: Tuple[float, float, float],
                                      current_velocity: Tuple[float, float, float]
                                      ) -> AvoidanceVector:
        """Compute avoidance using potential fields."""
        vx, vy, vz, yaw_rate = self._potential.compute_velocity(
            obstacles, goal_direction, current_velocity
        )
        
        return AvoidanceVector(
            vx=vx, vy=vy, vz=vz, yaw_rate=yaw_rate,
            confidence=0.7,
            reason="Potential field"
        )
    
    def compute_emergency_avoidance(self, 
                                     obstacle_direction: Tuple[float, float, float]
                                     ) -> AvoidanceVector:
        """
        Compute emergency avoidance maneuver.
        
        Args:
            obstacle_direction: Direction to obstacle
            
        Returns:
            AvoidanceVector for emergency maneuver
        """
        # Move opposite to obstacle
        opposite = (-obstacle_direction[0], -obstacle_direction[1], 0)
        
        # Add upward component if vertical avoidance enabled
        if self._config.emergency_vertical:
            opposite = (opposite[0], opposite[1], 1.0)
        
        # Normalize
        magnitude = math.sqrt(sum(x**2 for x in opposite))
        if magnitude > 0:
            opposite = tuple(x / magnitude * 2.0 for x in opposite)
        
        return AvoidanceVector(
            vx=opposite[0], vy=opposite[1], vz=opposite[2],
            yaw_rate=0.0,
            confidence=1.0,
            reason="Emergency avoidance"
        )
    
    def subscribe(self, event: str, callback: Callable):
        """Subscribe to avoidance events.
        
        Args:
            event: Event name
            callback: Callback function
        """
        if event in self._callbacks:
            self._callbacks[event].append(callback)
    
    def _emit(self, event: str, data):
        """Emit event to subscribers."""
        for callback in self._callbacks.get(event, []):
            try:
                if asyncio.iscoroutinefunction(callback):
                    asyncio.create_task(callback(data))
                else:
                    callback(data)
            except Exception as e:
                logger.error(f"Avoidance callback error: {e}")
    
    def get_obstacles(self) -> List[Obstacle]:
        """Get current obstacle list."""
        return self._obstacles
    
    def clear_obstacles(self):
        """Clear obstacle list."""
        self._obstacles.clear()
        self._emergency_stop = False


class DepthCameraProcessor:
    """
    Process depth camera data for obstacle detection.
    """
    
    def __init__(self, config: Optional[AvoidanceConfig] = None):
        self._config = config or AvoidanceConfig()
        self._depth_image = None
        self._color_image = None
        self._camera_matrix = None
        self._distortion_coeffs = None
    
    def initialize(self, camera_params: Dict) -> bool:
        """Initialize depth camera processor.
        
        Args:
            camera_params: Camera intrinsic parameters
            
        Returns:
            True if successful
        """
        self._camera_matrix = np.array(camera_params.get('matrix', [
            [500, 0, 320],
            [0, 500, 240],
            [0, 0, 1]
        ]))
        self._distortion_coeffs = np.array(camera_params.get('distortion', []))
        return True
    
    def process_depth(self, depth_image: np.ndarray, 
                      color_image: Optional[np.ndarray] = None
                      ) -> List[Obstacle]:
        """
        Process depth image to detect obstacles.
        
        Args:
            depth_image: Depth image (grayscale, depth in mm or meters)
            color_image: Optional color image for fusion
            
        Returns:
            List of detected obstacles
        """
        obstacles = []
        
        if depth_image is None or len(depth_image.shape) < 2:
            return obstacles
        
        # Normalize depth
        if depth_image.max() > 1000:  # Assuming mm
            depth_meters = depth_image.astype(float) / 1000.0
        else:
            depth_meters = depth_image.astype(float)
        
        # Apply threshold
        valid_depth = np.logical_and(
            depth_meters > 0.1,
            depth_meters < self._config.max_obstacle_distance
        )
        
        # Find obstacle regions using blob detection
        if color_image is not None:
            # Use color segmentation for region detection
            pass  # Would implement color-based segmentation
        
        # Simple grid-based obstacle detection
        grid_size = 10  # pixels
        height, width = depth_meters.shape
        
        for y in range(0, height, grid_size):
            for x in range(0, width, grid_size):
                # Get region depth
                region = depth_meters[y:y+grid_size, x:x+grid_size]
                mask = valid_depth[y:y+grid_size, x:x+grid_size]
                
                if not np.any(mask):
                    continue
                
                mean_depth = np.mean(region[mask])
                
                if mean_depth < self._config.max_obstacle_distance:
                    # Convert pixel to 3D
                    fx, fy = self._camera_matrix[0,0], self._camera_matrix[1,1]
                    cx, cy = self._camera_matrix[0,2], self._camera_matrix[1,2]
                    
                    # Depth to 3D
                    z = mean_depth
                    x_3d = (x - cx) * z / fx
                    y_3d = (y - cy) * z / fy
                    
                    obstacles.append(Obstacle(
                        position=(z, -x_3d, -y_3d),  # Body frame
                        distance=mean_depth,
                        size=(grid_size * z / fx, grid_size * z / fy, z),
                        type="depth_obstacle",
                        confidence=0.9,
                        timestamp=0.0,
                        source=SensorType.DEPTH_CAMERA
                    ))
        
        return obstacles
    
    def register_images(self, depth_image: np.ndarray, 
                        color_image: Optional[np.ndarray] = None):
        """Register depth and color images.
        
        Args:
            depth_image: Depth frame
            color_image: Color frame
        """
        self._depth_image = depth_image
        self._color_image = color_image

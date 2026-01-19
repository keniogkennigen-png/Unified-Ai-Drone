"""
AI Navigation Module
====================

Path planning, navigation algorithms, and autonomous mission
execution for the OmniDrone-AI framework.
"""

import asyncio
import logging
import math
from typing import Optional, Dict, List, Callable, Tuple, Set
from dataclasses import dataclass, field
from enum import Enum, auto
from datetime import datetime
import heapq

from ..core.state import Vector3D, Waypoint, Mission, haversine_distance

logger = logging.getLogger(__name__)


class PlannerType(Enum):
    """Path planning algorithm types."""
    ASTAR = "astar"
    RRT = "rrt"
    RRT_STAR = "rrt_star"
    D_STAR = "d_star"
    POTENTIAL_FIELD = "potential_field"


@dataclass
class Pose:
    """Robot pose in 3D space."""
    position: Vector3D
    heading: float = 0.0  # radians
    velocity: Vector3D = field(default_factory=Vector3D)


@dataclass
class OccupancyCell:
    """Cell in an occupancy grid."""
    x: int
    y: int
    z: int
    occupied: bool = False
    probability: float = 0.0
    cost: float = 0.0


@dataclass
class OccupancyGrid:
    """
    3D occupancy grid for path planning.
    """
    
    def __init__(self, origin: Tuple[float, float, float], 
                 cell_size: float,
                 dimensions: Tuple[int, int, int]):
        self._origin = origin
        self._cell_size = cell_size
        self._dimensions = dimensions
        
        # Create grid
        self._grid = {}
    
    def world_to_grid(self, position: Tuple[float, float, float]) -> Tuple[int, int, int]:
        """Convert world coordinates to grid indices."""
        pos = (position[0] - self._origin[0],
               position[1] - self._origin[1],
               position[2] - self._origin[2])
        
        return (
            int(pos[0] / self._cell_size),
            int(pos[1] / self._cell_size),
            int(pos[2] / self._cell_size)
        )
    
    def grid_to_world(self, grid: Tuple[int, int, int]) -> Tuple[float, float, float]:
        """Convert grid indices to world coordinates."""
        return (
            grid[0] * self._cell_size + self._origin[0],
            grid[1] * self._cell_size + self._origin[1],
            grid[2] * self._cell_size + self._origin[2]
        )
    
    def set_occupied(self, position: Tuple[float, float, float], 
                     occupied: bool = True, radius: float = 0.5):
        """Mark cells as occupied around a position.
        
        Args:
            position: World position
            occupied: Whether to mark as occupied or free
            radius: Radius around position to mark
        """
        grid_pos = self.world_to_grid(position)
        radius_cells = int(radius / self._cell_size)
        
        for dx in range(-radius_cells, radius_cells + 1):
            for dy in range(-radius_cells, radius_cells + 1):
                for dz in range(-radius_cells, radius_cells + 1):
                    gx, gy, gz = grid_pos[0] + dx, grid_pos[1] + dy, grid_pos[2] + dz
                    
                    if 0 <= gx < self._dimensions[0] and \
                       0 <= gy < self._dimensions[1] and \
                       0 <= gz < self._dimensions[2]:
                        
                        key = (gx, gy, gz)
                        dist = math.sqrt(dx**2 + dy**2 + dz**2) * self._cell_size
                        
                        if dist <= radius:
                            self._grid[key] = OccupancyCell(
                                x=gx, y=gy, z=gz,
                                occupied=occupied,
                                probability=1.0 - (dist / radius) if occupied else 0.0
                            )
    
    def is_occupied(self, position: Tuple[float, float, float]) -> bool:
        """Check if a position is occupied.
        
        Args:
            position: World position
            
        Returns:
            True if occupied
        """
        grid_pos = self.world_to_grid(position)
        key = (grid_pos[0], grid_pos[1], grid_pos[2])
        
        if key in self._grid:
            return self._grid[key].occupied
        return False
    
    def get_neighbors(self, position: Tuple[int, int, int],
                      include_diagonals: bool = True) -> List[Tuple[int, int, int]]:
        """Get neighboring cells.
        
        Args:
            position: Current grid position
            include_diagonals: Include diagonal neighbors
            
        Returns:
            List of neighboring positions
        """
        neighbors = []
        
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    if dx == 0 and dy == 0 and dz == 0:
                        continue
                    
                    if not include_diagonals:
                        nonzero = sum(1 for d in [dx, dy, dz] if d != 0)
                        if nonzero > 1:
                            continue
                    
                    nx, ny, nz = position[0] + dx, position[1] + dy, position[2] + dz
                    
                    if 0 <= nx < self._dimensions[0] and \
                       0 <= ny < self._dimensions[1] and \
                       0 <= nz < self._dimensions[2]:
                        neighbors.append((nx, ny, nz))
        
        return neighbors
    
    def to_point_cloud(self) -> List[Tuple[float, float, float]]:
        """Convert occupied cells to point cloud.
        
        Returns:
            List of world positions
        """
        points = []
        for cell in self._grid.values():
            if cell.occupied:
                points.append(self.grid_to_world((cell.x, cell.y, cell.z)))
        return points


class AStarPlanner:
    """
    A* path planner for 3D environments.
    """
    
    def __init__(self, grid: OccupancyGrid):
        self._grid = grid
        self._max_iterations = 10000
    
    def plan(self, start: Tuple[float, float, float],
             goal: Tuple[float, float, float]) -> Optional[List[Tuple[float, float, float]]]:
        """
        Plan path using A* algorithm.
        
        Args:
            start: Start position (world coordinates)
            goal: Goal position (world coordinates)
            
        Returns:
            List of waypoints or None if no path found
        """
        start_grid = self._grid.world_to_grid(start)
        goal_grid = self._grid.world_to_grid(goal)
        
        # Check validity
        if self._grid.is_occupied(goal):
            logger.warning("Goal position is occupied")
            return None
        
        # A* algorithm
        open_set = []
        heapq.heappush(open_set, (0, start_grid))
        
        came_from = {}
        g_score = {start_grid: 0}
        f_score = {start_grid: self._heuristic(start_grid, goal_grid)}
        
        iterations = 0
        
        while open_set and iterations < self._max_iterations:
            iterations += 1
            _, current = heapq.heappop(open_set)
            
            if current == goal_grid:
                return self._reconstruct_path(came_from, start, goal)
            
            for neighbor in self._grid.get_neighbors(current):
                if self._grid.is_occupied(
                    self._grid.grid_to_world(neighbor)
                ):
                    continue
                
                tentative_g = g_score[current] + self._distance(current, neighbor)
                
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score[neighbor] = g_score[neighbor] + \
                                         self._heuristic(neighbor, goal_grid)
                    heapq.heappush(open_set, (f_score[neighbor], neighbor))
        
        logger.warning("No path found within maximum iterations")
        return None
    
    def _heuristic(self, a: Tuple[int, int, int],
                   b: Tuple[int, int, int]) -> float:
        """Heuristic function (Euclidean distance)."""
        return math.sqrt(
            sum((x - y)**2 for x, y in zip(a, b))
        ) * self._grid._cell_size
    
    def _distance(self, a: Tuple[int, int, int],
                  b: Tuple[int, int, int]) -> float:
        """Distance between two cells."""
        return math.sqrt(
            sum((x - y)**2 for x, y in zip(a, b))
        ) * self._grid._cell_size
    
    def _reconstruct_path(self, came_from: Dict,
                          start: Tuple[float, float, float],
                          goal: Tuple[float, float, float]) -> List[Tuple[float, float, float]]:
        """Reconstruct path from A* results."""
        current = self._grid.world_to_grid(goal)
        path = [self._grid.grid_to_world(current)]
        
        while current in came_from:
            current = came_from[current]
            path.append(self._grid.grid_to_world(current))
        
        path.reverse()
        return path


class RRTPlanner:
    """
    Rapidly-exploring Random Tree (RRT) planner.
    """
    
    def __init__(self, grid: OccupancyGrid):
        self._grid = grid
        self._step_size = 1.0  # Maximum step size in cells
        self._goal_bias = 0.1  # Probability of sampling goal
        self._max_iterations = 5000
        self._goal_threshold = 0.5  # Distance to goal threshold
    
    def plan(self, start: Tuple[float, float, float],
             goal: Tuple[float, float, float]) -> Optional[List[Tuple[float, float, float]]]:
        """
        Plan path using RRT algorithm.
        
        Args:
            start: Start position (world coordinates)
            goal: Goal position (world coordinates)
            
        Returns:
            List of waypoints or None if no path found
        """
        start_grid = self._grid.world_to_grid(start)
        goal_grid = self._grid.world_to_grid(goal)
        
        if self._grid.is_occupied(goal):
            return None
        
        # RRT tree: list of (position, parent_index)
        tree = [(start_grid, -1)]
        
        for _ in range(self._max_iterations):
            # Sample random point
            if math.random() < self._goal_bias:
                sampled = goal_grid
            else:
                sampled = self._random_sample()
            
            # Find nearest neighbor
            nearest_idx = self._nearest(tree, sampled)
            nearest = tree[nearest_idx][0]
            
            # Steer towards sampled point
            new_point = self._steer(nearest, sampled)
            
            # Check if valid
            if self._is_valid(nearest, new_point):
                tree.append((new_point, nearest_idx))
                
                # Check if goal reached
                if self._distance(new_point, goal_grid) < self._step_size:
                    if self._is_valid(new_point, goal_grid):
                        tree.append((goal_grid, len(tree) - 1))
                        return self._reconstruct_path(tree, start, goal)
        
        logger.warning("RRT failed to find path")
        return None
    
    def _random_sample(self) -> Tuple[int, int, int]:
        """Sample random point in grid."""
        return (
            math.randint(0, self._grid._dimensions[0] - 1),
            math.randint(0, self._grid._dimensions[1] - 1),
            math.randint(0, self._grid._dimensions[2] - 1)
        )
    
    def _nearest(self, tree: List, point: Tuple[int, int, int]) -> int:
        """Find nearest point in tree."""
        min_dist = float('inf')
        nearest_idx = 0
        
        for i, (node_pos, _) in enumerate(tree):
            dist = self._distance(node_pos, point)
            if dist < min_dist:
                min_dist = dist
                nearest_idx = i
        
        return nearest_idx
    
    def _steer(self, from_pos: Tuple[int, int, int],
               to_pos: Tuple[int, int, int]) -> Tuple[int, int, int]:
        """Steer from from_pos towards to_pos."""
        direction = (
            to_pos[0] - from_pos[0],
            to_pos[1] - from_pos[1],
            to_pos[2] - from_pos[2]
        )
        
        magnitude = math.sqrt(sum(d**2 for d in direction))
        if magnitude == 0:
            return from_pos
        
        direction = (direction[0] / magnitude,
                     direction[1] / magnitude,
                     direction[2] / magnitude)
        
        new_pos = (
            from_pos[0] + direction[0] * self._step_size,
            from_pos[1] + direction[1] * self._step_size,
            from_pos[2] + direction[2] * self._step_size
        )
        
        return (
            int(max(0, min(self._grid._dimensions[0] - 1, new_pos[0]))),
            int(max(0, min(self._grid._dimensions[1] - 1, new_pos[1]))),
            int(max(0, min(self._grid._dimensions[2] - 1, new_pos[2])))
        )
    
    def _is_valid(self, from_pos: Tuple[int, int, int],
                  to_pos: Tuple[int, int, int]) -> bool:
        """Check if path segment is valid."""
        direction = (
            to_pos[0] - from_pos[0],
            to_pos[1] - from_pos[1],
            to_pos[2] - from_pos[2]
        )
        
        magnitude = math.sqrt(sum(d**2 for d in direction))
        if magnitude == 0:
            return not self._grid.is_occupied(
                self._grid.grid_to_world(from_pos)
            )
        
        direction = (direction[0] / magnitude,
                     direction[1] / magnitude,
                     direction[2] / magnitude)
        
        steps = int(magnitude)
        for i in range(steps + 1):
            check_pos = (
                from_pos[0] + direction[0] * i,
                from_pos[1] + direction[1] * i,
                from_pos[2] + direction[2] * i
            )
            
            check_pos = (int(check_pos[0]), int(check_pos[1]), int(check_pos[2]))
            
            # Check bounds
            if not (0 <= check_pos[0] < self._grid._dimensions[0] and
                    0 <= check_pos[1] < self._grid._dimensions[1] and
                    0 <= check_pos[2] < self._grid._dimensions[2]):
                return False
            
            # Check occupancy
            world_pos = self._grid.grid_to_world(check_pos)
            if self._grid.is_occupied(world_pos):
                return False
        
        return True
    
    def _distance(self, a: Tuple[int, int, int],
                  b: Tuple[int, int, int]) -> float:
        """Euclidean distance between two points."""
        return math.sqrt(sum((x - y)**2 for x, y in zip(a, b))) * self._grid._cell_size
    
    def _reconstruct_path(self, tree: List,
                          start: Tuple[float, float, float],
                          goal: Tuple[float, float, float]) -> List[Tuple[float, float, float]]:
        """Reconstruct path from RRT tree."""
        goal_node = tree[-1]
        path_cells = [goal_node[0]]
        
        while path_cells[-1] != tree[0][0]:
            parent_idx = tree[path_cells[-1][1]] if path_cells[-1][1] >= 0 else 0
            path_cells.append(tree[parent_idx][0])
        
        path_cells.reverse()
        
        # Convert to world coordinates
        path = [self._grid.grid_to_world(cell) for cell in path_cells]
        return path


class NavigationEngine:
    """
    Main navigation engine coordinating path planning and execution.
    """
    
    def __init__(self):
        self._occupancy_grid: Optional[OccupancyGrid] = None
        self._planner: Optional = None
        self._current_path: Optional[List[Tuple[float, float, float]]] = None
        self._current_waypoint_index = 0
        self._tolerance = 1.0  # meters
        
        self._callbacks: Dict[str, List[Callable]] = {
            'path_planned': [],
            'waypoint_reached': [],
            'path_blocked': [],
        }
        
        logger.info("NavigationEngine initialized")
    
    def initialize(self, config: Dict) -> bool:
        """Initialize navigation system.
        
        Args:
            config: Configuration dictionary
            
        Returns:
            True if successful
        """
        grid_config = config.get('occupancy_grid', {})
        
        origin = tuple(grid_config.get('origin', [0.0, 0.0, 0.0]))
        cell_size = grid_config.get('cell_size', 0.5)
        dimensions = tuple(grid_config.get('dimensions', [20, 20, 10]))
        
        self._occupancy_grid = OccupancyGrid(origin, cell_size, dimensions)
        self._tolerance = config.get('tolerance', 1.0)
        
        planner_type = config.get('planner', 'astar')
        
        if planner_type == 'astar':
            self._planner = AStarPlanner(self._occupancy_grid)
        elif planner_type == 'rrt':
            self._planner = RRTPlanner(self._occupancy_grid)
        else:
            self._planner = AStarPlanner(self._occupancy_grid)
        
        logger.info(f"NavigationEngine initialized with {planner_type} planner")
        return True
    
    def update_map(self, obstacles: List, position: Tuple[float, float, float]):
        """Update occupancy map with new obstacle information.
        
        Args:
            obstacles: List of obstacle positions
            position: Current drone position
        """
        for obstacle in obstacles:
            if hasattr(obstacle, 'position'):
                obs_pos = obstacle.position
                self._occupancy_grid.set_occupied(obs_pos, True, radius=0.5)
    
    def plan_path(self, start: Tuple[float, float, float],
                  goal: Tuple[float, float, float]) -> Optional[List[Tuple[float, float, float]]]:
        """Plan path from start to goal.
        
        Args:
            start: Start position
            goal: Goal position
            
        Returns:
            List of waypoints or None
        """
        if not self._planner:
            logger.error("Planner not initialized")
            return None
        
        self._current_path = self._planner.plan(start, goal)
        self._current_waypoint_index = 0
        
        if self._current_path:
            self._emit('path_planned', self._current_path)
        
        return self._current_path
    
    def set_target(self, position: Tuple[float, float, float]):
        """Set direct target position.
        
        Args:
            position: Target position
        """
        self._current_path = [position]
        self._current_waypoint_index = 0
    
    def get_next_waypoint(self) -> Optional[Tuple[float, float, float]]:
        """Get next waypoint in current path.
        
        Returns:
            Next waypoint or None
        """
        if self._current_path and self._current_waypoint_index < len(self._current_path):
            return self._current_path[self._current_waypoint_index]
        return None
    
    def advance_waypoint(self):
        """Advance to next waypoint."""
        if self._current_path and self._current_waypoint_index < len(self._current_path):
            self._current_waypoint_index += 1
            self._emit('waypoint_reached', self._current_waypoint_index)
    
    def check_waypoint_reached(self, current_position: Tuple[float, float, float]) -> bool:
        """Check if current waypoint has been reached.
        
        Args:
            current_position: Current drone position
            
        Returns:
            True if waypoint reached
        """
        if self._current_path and self._current_waypoint_index < len(self._current_path):
            target = self._current_path[self._current_waypoint_index]
            distance = math.sqrt(
                sum((a - b)**2 for a, b in zip(current_position, target))
            )
            return distance < self._tolerance
        return False
    
    def subscribe(self, event: str, callback: Callable):
        """Subscribe to navigation events.
        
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
                logger.error(f"Navigation callback error: {e}")
    
    def get_occupancy_grid(self) -> Optional[OccupancyGrid]:
        """Get current occupancy grid."""
        return self._occupancy_grid
    
    def get_point_cloud(self) -> List[Tuple[float, float, float]]:
        """Get point cloud representation of obstacles."""
        if self._occupancy_grid:
            return self._occupancy_grid.to_point_cloud()
        return []

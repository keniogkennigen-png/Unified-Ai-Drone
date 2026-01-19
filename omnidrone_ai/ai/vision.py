"""
AI Vision Module
================

Computer vision capabilities for the OmniDrone-AI framework.
Provides object detection, tracking, and visual servoing.
"""

import asyncio
import logging
import cv2
import numpy as np
from typing import Optional, Dict, List, Callable, Tuple, Any
from dataclasses import dataclass, field
from enum import Enum, auto
from datetime import datetime
import time

logger = logging.getLogger(__name__)


class DetectionClass(Enum):
    """Object detection classes."""
    PERSON = "person"
    CAR = "car"
    TRUCK = "truck"
    BICYCLE = "bicycle"
    MOTORCYCLE = "motorcycle"
    BUS = "bus"
    TRAIN = "train"
    TRAFFIC_LIGHT = "traffic_light"
    STOP_SIGN = "stop_sign"
    DRONE = "drone"
    BUILDING = "building"
    TREE = "tree"
    UNKNOWN = "unknown"


@dataclass
class BoundingBox:
    """Bounding box for detected object."""
    x: int
    y: int
    width: int
    height: int
    
    @property
    def center(self) -> Tuple[int, int]:
        return (self.x + self.width // 2, self.y + self.height // 2)
    
    @property
    def area(self) -> int:
        return self.width * self.height
    
    def iou(self, other: 'BoundingBox') -> float:
        """Calculate intersection over union with another box."""
        x1 = max(self.x, other.x)
        y1 = max(self.y, other.y)
        x2 = min(self.x + self.width, other.x + other.width)
        y2 = min(self.y + self.height, other.y + other.height)
        
        intersection = max(0, x2 - x1) * max(0, y2 - y1)
        union = self.area + other.area - intersection
        
        return intersection / union if union > 0 else 0


@dataclass
class DetectedObject:
    """Detected object with bounding box and metadata."""
    class_id: DetectionClass
    confidence: float  # 0.0 to 1.0
    bbox: BoundingBox
    object_id: Optional[int] = None
    distance: Optional[float] = None  # Estimated distance in meters
    velocity: Tuple[float, float] = (0.0, 0.0)  # Relative velocity
    timestamp: datetime = field(default_factory=datetime.now)
    metadata: Dict = field(default_factory=dict)


@dataclass
class VisionConfig:
    """Vision system configuration."""
    # Camera settings
    camera_source: int = 0  # Camera device ID or RTSP URL
    camera_width: int = 640
    camera_height: int = 480
    camera_fps: int = 30
    
    # Object detection
    detection_enabled: bool = True
    detection_model: str = "yolov8n.pt"
    detection_confidence: float = 0.5
    detection_classes: List[str] = field(default_factory=lambda: ['person', 'car'])
    
    # Tracking
    tracking_enabled: bool = True
    tracking_algorithm: str = "csrt"  # "csrt", "kcf", "mosse", "goturn"
    
    # Visual servoing
    servoing_enabled: bool = False
    servoing_gain: float = 0.5
    servoing_deadzone: float = 0.1
    
    # Output
    draw_detections: bool = True
    output_overlay: bool = True


class CameraSource:
    """Abstract camera source for video input."""
    
    def __init__(self, config: VisionConfig):
        self._config = config
        self._capture = None
        self._running = False
        self._frame_buffer = []
        self._buffer_max_size = 10
    
    async def initialize(self) -> bool:
        """Initialize camera source.
        
        Returns:
            True if successful
        """
        raise NotImplementedError
    
    async def read(self) -> Optional[np.ndarray]:
        """Read frame from camera.
        
        Returns:
            Frame or None if no frame available
        """
        raise NotImplementedError
    
    async def close(self):
        """Release camera resources."""
        if self._capture:
            self._capture.release()
    
    @property
    def resolution(self) -> Tuple[int, int]:
        """Get camera resolution."""
        if self._capture:
            w = int(self._capture.get(cv2.CAP_PROP_FRAME_WIDTH))
            h = int(self._capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
            return (w, h)
        return (self._config.camera_width, self._config.camera_height)
    
    @property
    def fps(self) -> float:
        """Get camera FPS."""
        if self._capture:
            return self._capture.get(cv2.CAP_PROP_FPS)
        return self._config.camera_fps


class USBCamera(CameraSource):
    """USB camera source using OpenCV."""
    
    async def initialize(self) -> bool:
        """Initialize USB camera.
        
        Returns:
            True if successful
        """
        try:
            self._capture = cv2.VideoCapture(self._config.camera_source)
            
            if not self._capture.isOpened():
                logger.error(f"Failed to open USB camera {self._config.camera_source}")
                return False
            
            # Set resolution
            self._capture.set(cv2.CAP_PROP_FRAME_WIDTH, self._config.camera_width)
            self._capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self._config.camera_height)
            self._capture.set(cv2.CAP_PROP_FPS, self._config.camera_fps)
            
            # Warm up
            for _ in range(10):
                self._capture.read()
            
            logger.info(f"USB camera initialized: {self.resolution}")
            return True
            
        except Exception as e:
            logger.error(f"USB camera initialization failed: {e}")
            return False
    
    async def read(self) -> Optional[np.ndarray]:
        """Read frame from USB camera.
        
        Returns:
            Frame or None
        """
        if self._capture and self._capture.isOpened():
            ret, frame = self._capture.read()
            if ret:
                return frame
        return None


class RTSPCamera(CameraSource):
    """RTSP stream camera source."""
    
    def __init__(self, config: VisionConfig):
        super().__init__(config)
        self._buffer_thread = None
        self._stop_buffering = False
    
    async def initialize(self) -> bool:
        """Initialize RTSP camera.
        
        Returns:
            True if successful
        """
        try:
            self._capture = cv2.VideoCapture(self._config.camera_source)
            
            if not self._capture.isOpened():
                logger.error(f"Failed to open RTSP stream: {self._config.camera_source}")
                return False
            
            logger.info(f"RTSP camera initialized: {self._config.camera_source}")
            return True
            
        except Exception as e:
            logger.error(f"RTSP camera initialization failed: {e}")
            return False
    
    async def read(self) -> Optional[np.ndarray]:
        """Read frame from RTSP stream.
        
        Returns:
            Frame or None
        """
        if self._capture and self._capture.isOpened():
            ret, frame = self._capture.read()
            if ret:
                return frame
        return None


class ObjectDetector:
    """Base class for object detectors."""
    
    def __init__(self, config: VisionConfig):
        self._config = config
        self._model = None
    
    async def initialize(self) -> bool:
        """Initialize detector.
        
        Returns:
            True if successful
        """
        raise NotImplementedError
    
    async def detect(self, frame: np.ndarray) -> List[DetectedObject]:
        """Detect objects in frame.
        
        Args:
            frame: Input frame
            
        Returns:
            List of detected objects
        """
        raise NotImplementedError


class YOLODetector(ObjectDetector):
    """YOLO object detector using Ultralytics implementation."""
    
    def __init__(self, config: VisionConfig):
        super().__init__(config)
        self._class_names = []
    
    async def initialize(self) -> bool:
        """Initialize YOLO detector.
        
        Returns:
            True if successful
        """
        try:
            from ultralytics import YOLO
            
            model_path = self._config.detection_model
            self._model = YOLO(model_path)
            
            # Get class names
            self._class_names = self._model.names
            
            logger.info(f"YOLO detector initialized: {model_path}")
            return True
            
        except ImportError:
            logger.error("ultralytics not installed. Install with: pip install ultralytics")
            return False
        except Exception as e:
            logger.error(f"YOLO initialization failed: {e}")
            return False
    
    async def detect(self, frame: np.ndarray) -> List[DetectedObject]:
        """Detect objects using YOLO.
        
        Args:
            frame: Input frame
            
        Returns:
            List of detected objects
        """
        if self._model is None:
            return []
        
        try:
            # Run detection
            results = self._model(
                frame,
                conf=self._config.detection_confidence,
                verbose=False,
                stream=True
            )
            
            detections = []
            for result in results:
                boxes = result.boxes
                for box in boxes:
                    # Parse bounding box
                    x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)
                    width = x2 - x1
                    height = y2 - y1
                    
                    # Get class and confidence
                    cls = int(box.cls[0].cpu().numpy())
                    conf = float(box.conf[0].cpu().numpy())
                    
                    # Filter by configured classes
                    class_name = self._class_names[cls]
                    if class_name not in self._config.detection_classes:
                        continue
                    
                    # Create detection
                    detection = DetectedObject(
                        class_id=DetectionClass(class_name),
                        confidence=conf,
                        bbox=BoundingBox(x=x1, y=y1, width=width, height=height),
                        metadata={'class_idx': cls}
                    )
                    detections.append(detection)
            
            return detections
            
        except Exception as e:
            logger.error(f"YOLO detection error: {e}")
            return []


class ColorDetector(ObjectDetector):
    """Simple color-based object detector using OpenCV."""
    
    def __init__(self, config: VisionConfig):
        super().__init__(config)
        self._lower_hsv = np.array([0, 0, 0])
        self._upper_hsv = np.array([255, 255, 255])
        self._morphology_kernel = np.ones((5, 5), np.uint8)
    
    async def initialize(self) -> bool:
        """Initialize color detector.
        
        Returns:
            True if successful
        """
        # Default color range (can be configured)
        self._lower_hsv = np.array([0, 100, 100])
        self._upper_hsv = np.array([30, 255, 255])
        logger.info("Color detector initialized")
        return True
    
    async def detect(self, frame: np.ndarray) -> List[DetectedObject]:
        """Detect objects by color.
        
        Args:
            frame: Input frame
            
        Returns:
            List of detected objects
        """
        try:
            # Convert to HSV
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            
            # Create mask
            mask = cv2.inRange(hsv, self._lower_hsv, self._upper_hsv)
            
            # Morphological operations
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._morphology_kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._morphology_kernel)
            
            # Find contours
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            detections = []
            for contour in contours:
                area = cv2.contourArea(contour)
                if area > 100:  # Minimum area threshold
                    x, y, w, h = cv2.boundingRect(contour)
                    detection = DetectedObject(
                        class_id=DetectionClass.UNKNOWN,
                        confidence=0.8,
                        bbox=BoundingBox(x=x, y=y, width=w, height=h),
                        metadata={'area': area, 'contour': contour}
                    )
                    detections.append(detection)
            
            return detections
            
        except Exception as e:
            logger.error(f"Color detection error: {e}")
            return []
    
    def set_color_range(self, lower: Tuple[int, int, int], 
                        upper: Tuple[int, int, int]):
        """Set HSV color range for detection.
        
        Args:
            lower: Lower HSV bounds
            upper: Upper HSV bounds
        """
        self._lower_hsv = np.array(lower)
        self._upper_hsv = np.array(upper)


class ObjectTracker:
    """Object tracker using OpenCV trackers."""
    
    TRACKER_TYPES = {
        'csrt': cv2.TrackerCSRT_create,
        'kcf': cv2.TrackerKCF_create,
        'mosse': cv2.TrackerMOSSE_create,
        'mil': cv2.TrackerMIL_create,
    }
    
    def __init__(self, config: VisionConfig):
        self._config = config
        self._trackers: Dict[int, cv2.Tracker] = {}
        self._next_id = 0
    
    def initialize(self) -> bool:
        """Initialize tracker.
        
        Returns:
            True if successful
        """
        return True
    
    def create_tracker(self) -> cv2.Tracker:
        """Create a new tracker instance.
        
        Returns:
            Tracker instance
        """
        tracker_type = self._config.tracking_algorithm
        if tracker_type not in self.TRACKER_TYPES:
            tracker_type = 'csrt'
        
        return self.TRACKER_TYPES[tracker_type]()
    
    def start_tracking(self, detection: DetectedObject, 
                       frame: np.ndarray) -> int:
        """Start tracking an object.
        
        Args:
            detection: Detection to track
            frame: Current frame
            
        Returns:
            Tracking ID
        """
        tracker = self.create_tracker()
        bbox = detection.bbox
        success = tracker.init(frame, (bbox.x, bbox.y, bbox.width, bbox.height))
        
        if success:
            track_id = self._next_id
            self._next_id += 1
            self._trackers[track_id] = tracker
            return track_id
        
        return -1
    
    def update(self, frame: np.ndarray) -> Dict[int, Tuple[bool, BoundingBox]]:
        """Update all trackers.
        
        Args:
            frame: Current frame
            
        Returns:
            Dictionary of tracking results
        """
        results = {}
        to_remove = []
        
        for track_id, tracker in self._trackers.items():
            success, bbox = tracker.update(frame)
            
            if success:
                results[track_id] = (True, BoundingBox(
                    x=int(bbox[0]),
                    y=int(bbox[1]),
                    width=int(bbox[2]),
                    height=int(bbox[3])
                ))
            else:
                to_remove.append(track_id)
        
        # Remove failed trackers
        for track_id in to_remove:
            del self._trackers[track_id]
        
        return results
    
    def stop_tracking(self, track_id: int):
        """Stop tracking an object.
        
        Args:
            track_id: Tracking ID to remove
        """
        if track_id in self._trackers:
            del self._trackers[track_id]
    
    def clear(self):
        """Clear all trackers."""
        self._trackers.clear()


class VisualServoController:
    """Visual servoing controller for target following."""
    
    def __init__(self, config: VisionConfig):
        self._config = config
        self._target_id: Optional[int] = None
        self._target_bbox: Optional[BoundingBox] = None
        self._last_position: Tuple[float, float] = (0.0, 0.0)
        self._velocity: Tuple[float, float] = (0.0, 0.0)
        self._Kp = config.servoing_gain
        self._deadzone = config.servoing_deadzone
    
    def set_target(self, detection: DetectedObject):
        """Set target for visual servoing.
        
        Args:
            detection: Target detection
        """
        self._target_id = getattr(detection, 'object_id', None)
        self._target_bbox = detection.bbox
        self._last_position = detection.bbox.center
    
    def clear_target(self):
        """Clear target."""
        self._target_id = None
        self._target_bbox = None
    
    def compute_control(self, frame: np.ndarray, 
                        tracked_objects: Dict[int, Tuple[bool, BoundingBox]]
                        ) -> Tuple[float, float]:
        """Compute velocity control for target following.
        
        Args:
            frame: Current frame
            tracked_objects: Tracked objects from tracker
            
        Returns:
            Tuple of (vx, vy) velocity commands
        """
        if self._target_id is None or self._target_id not in tracked_objects:
            return (0.0, 0.0)
        
        success, bbox = tracked_objects[self._target_id]
        if not success:
            return (0.0, 0.0)
        
        # Get frame center
        h, w = frame.shape[:2]
        center_x, center_y = w // 2, h // 2
        
        # Get target center
        target_x, target_y = bbox.center
        
        # Calculate error
        error_x = (center_x - target_x) / w
        error_y = (center_y - target_y) / h
        
        # Apply deadzone
        if abs(error_x) < self._deadzone:
            error_x = 0
        if abs(error_y) < self._deadzone:
            error_y = 0
        
        # Compute velocity
        vx = error_x * self._Kp * 2.0  # Scale to [-1, 1]
        vy = error_y * self._Kp * 2.0
        
        # Clamp
        vx = max(-1.0, min(1.0, vx))
        vy = max(-1.0, min(1.0, vy))
        
        return (vx, vy)


class VisionEngine:
    """
    Main vision processing engine.
    
    Integrates object detection, tracking, and visual servoing.
    """
    
    def __init__(self, config: Optional[VisionConfig] = None):
        """Initialize vision engine.
        
        Args:
            config: Optional vision configuration
        """
        self._config = config or VisionConfig()
        self._camera: Optional[CameraSource] = None
        self._detector: Optional[ObjectDetector] = None
        self._tracker: Optional[ObjectTracker] = None
        self._servo_controller: Optional[VisualServoController] = None
        
        self._running = False
        self._detections: List[DetectedObject] = []
        self._tracked_objects: Dict[int, Tuple[bool, BoundingBox]] = {}
        
        self._callbacks: Dict[str, List[Callable]] = {
            'detections': [],
            'frame': [],
            'servo_command': [],
        }
    
    async def initialize(self) -> bool:
        """Initialize vision system.
        
        Returns:
            True if successful
        """
        try:
            # Initialize camera
            if isinstance(self._config.camera_source, str) and \
               self._config.camera_source.startswith('rtsp'):
                self._camera = RTSPCamera(self._config)
            else:
                self._camera = USBCamera(self._config)
            
            if not await self._camera.initialize():
                return False
            
            # Initialize detector
            if self._config.detection_enabled:
                self._detector = YOLODetector(self._config)
                if not await self._detector.initialize():
                    logger.warning("Detector initialization failed")
            
            # Initialize tracker
            if self._config.tracking_enabled:
                self._tracker = ObjectTracker(self._config)
                self._tracker.initialize()
            
            # Initialize servo controller
            if self._config.servoing_enabled:
                self._servo_controller = VisualServoController(self._config)
            
            logger.info("Vision engine initialized")
            return True
            
        except Exception as e:
            logger.error(f"Vision engine initialization failed: {e}")
            return False
    
    async def start(self):
        """Start vision processing loop."""
        self._running = True
        
        while self._running:
            # Read frame
            frame = await self._camera.read()
            if frame is None:
                await asyncio.sleep(0.01)
                continue
            
            # Detect objects
            if self._detector and self._config.detection_enabled:
                self._detections = await self._detector.detect(frame)
                
                # Start tracking for new detections
                if self._tracker:
                    for detection in self._detections:
                        track_id = self._tracker.start_tracking(detection, frame)
                        if track_id >= 0:
                            detection.object_id = track_id
            
            # Update trackers
            if self._tracker:
                self._tracked_objects = self._tracker.update(frame)
            
            # Compute visual servoing
            servo_command = (0.0, 0.0)
            if self._servo_controller and self._config.servoing_enabled:
                servo_command = self._servo_controller.compute_control(
                    frame, self._tracked_objects
                )
                self._emit('servo_command', servo_command)
            
            # Draw detections
            if self._config.draw_detections:
                frame = self._draw_annotations(frame)
            
            # Emit events
            self._emit('detections', self._detections)
            self._emit('frame', frame)
            
            await asyncio.sleep(1.0 / self._config.camera_fps)
    
    async def stop(self):
        """Stop vision processing."""
        self._running = False
        await self._camera.close()
    
    def _draw_annotations(self, frame: np.ndarray) -> np.ndarray:
        """Draw detection and tracking annotations.
        
        Args:
            frame: Input frame
            
        Returns:
            Annotated frame
        """
        # Draw detections
        for detection in self._detections:
            bbox = detection.bbox
            color = (0, 255, 0)  # Green
            
            # Draw bounding box
            cv2.rectangle(frame, (bbox.x, bbox.y), 
                         (bbox.x + bbox.width, bbox.y + bbox.height),
                         color, 2)
            
            # Draw label
            label = f"{detection.class_id.value}: {detection.confidence:.2f}"
            cv2.putText(frame, label, (bbox.x, bbox.y - 10),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
        
        # Draw tracked objects
        for track_id, (success, bbox) in self._tracked_objects.items():
            if success:
                color = (255, 0, 0)  # Blue
                cv2.rectangle(frame, (bbox.x, bbox.y),
                             (bbox.x + bbox.width, bbox.y + bbox.height),
                             color, 2)
                cv2.putText(frame, f"ID: {track_id}", (bbox.x, bbox.y + bbox.height + 20),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
        
        return frame
    
    def set_target(self, class_id: DetectionClass):
        """Set target class for visual servoing.
        
        Args:
            class_id: Target detection class
        """
        for detection in self._detections:
            if detection.class_id == class_id:
                if self._servo_controller:
                    self._servo_controller.set_target(detection)
                break
    
    def subscribe(self, event: str, callback: Callable):
        """Subscribe to vision events.
        
        Args:
            event: Event name
            callback: Callback function
        """
        if event in self._callbacks:
            self._callbacks[event].append(callback)
    
    def _emit(self, event: str, data: Any):
        """Emit event to subscribers."""
        for callback in self._callbacks.get(event, []):
            try:
                if asyncio.iscoroutinefunction(callback):
                    asyncio.create_task(callback(data))
                else:
                    callback(data)
            except Exception as e:
                logger.error(f"Vision callback error: {e}")
    
    def get_detections(self) -> List[DetectedObject]:
        """Get latest detections."""
        return self._detections
    
    def get_frame(self) -> Optional[np.ndarray]:
        """Get latest frame."""
        return None  # Would need to store latest frame
    
    def get_servo_command(self) -> Tuple[float, float]:
        """Get latest servo command."""
        return (0.0, 0.0)

import utils
import numpy as np

from src.geobev.common.types import CameraCalibration
from src.geobev.calibration.homography import HomographyTransformer
from src.geobev.tracking.local_tracker import (
    LocalTracker,
    TrackedDetection
)

# Synthetic homography
H = np.array([
    [0.05, 0, -10],
    [0, 0.05, -5],
    [0, 0, 1]
])

calibration = CameraCalibration(
    camera_id="CAM_01",
    homography=H
)

transformer = HomographyTransformer(calibration)

# Create tracker without loading YOLO
tracker = LocalTracker.__new__(LocalTracker)
tracker.camera_id = "CAM_01"

# Simulated YOLO + ByteTrack output
detections = [
    TrackedDetection(
        bbox=np.array([350, 250, 450, 350]),
        track_id=1,
        confidence=0.92,
        class_id=2
    )
]

observations = tracker.create_bev_observations(
    detections,
    timestamp=10.0,
    homography_transformer=transformer
)

for obs in observations:
    print(obs)

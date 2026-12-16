
import numpy as np

from geobev.common.types import CameraCalibration
from geobev.calibration.homography import HomographyTransformer
from geobev.tracking.local_tracker import LocalTracker


# Synthetic image-to-ground homography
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

# Create tracker (model loading is not needed for this test)
tracker = LocalTracker.__new__(LocalTracker)

# Synthetic vehicle bounding box
bbox = np.array([350, 250, 450, 350])

image_point = tracker.get_ground_contact_point(bbox)

ground_position = tracker.get_ground_position(
    bbox,
    transformer
)

print("Image point:", image_point)
print("Ground position:", ground_position)

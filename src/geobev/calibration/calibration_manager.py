from geobev.calibration.homography import HomographyTransformer
from geobev.common.types import CameraCalibration


class CalibrationManager:
    def __init__(self):
        self.transformers = {}

    def add_camera(self, calibration):
        cam_id = calibration.camera_id
        if cam_id in self.transformers:
            raise ValueError(f"Camera Calibration already exist for camera {cam_id}")
        self.transformers[cam_id] = HomographyTransformer(calibration)

    def get_transformer(self, camera_id):
        if camera_id not in self.transformers:
            raise ValueError(f"{camera_id} was not found")
        return self.transformers[camera_id]

    def get_camera_ids(self):
        return sorted(self.transformers.keys())

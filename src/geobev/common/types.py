from dataclasses import dataclass
from typing import Optional
import numpy as np
@dataclass
class CameraCalibration:
    camera_id:str
    homography: np.ndarray
    reprojection_error:Optional[float]=None
    def __post_init__(self):
        self.homography = np.asarray(self.homography, dtype=np.float64)
        if self.homography.shape != (3,3):
            raise ValueError("Homography matrix must have 3x3 dimension")
        #Validity check
        if not np.all(np.isfinite(self.homography)):
            raise ValueError("The Homography matrix contains invalid values")
        if abs(np.linalg.det(self.homography))<1e-12:
            raise ValueError("Homography matrix is singular. Please check the calculation again.")

@dataclass
class BEVObservation:
    camera_id: str
    timestamp: float
    local_track_id: int
    x: float
    y:float
    confidence:float
    covariance:Optional[np.ndarray]=None
        
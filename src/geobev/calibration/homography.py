import numpy as np
from geobev.common.types import CameraCalibration

class HomographyTransformer:
    def __init__(self, calibration: CameraCalibration):
        self.camera_id = calibration.camera_id
        self.H = calibration.homography
        self.H_inv = np.linalg.inv(self.H)
    @staticmethod
    def transform_point(point, matrix):
        point = np.asarray(point, dtype=np.float64)
        if point.shape != (2,):
            raise ValueError("Point needs to be a 2D vector (x,y)")
        homogenous = np.array([point[0],point[1],1.0])
        result = matrix@homogenous

        if abs(result[2])<1e-12:
            raise ValueError("Point maps to infinity")
        return result[:2]/result[2]
    def image_to_ground(self,image_point):
        return self.transform_point(image_point,self.H)
    def ground_to_image(self,gnd_point):
        return self.transform_point(gnd_point,self.H_inv)

from src.geobev.calibration.homography import HomographyTransformer
from src.geobev.common.types import CameraCalibration
import numpy as np

def test():
    H = np.array([
        [0.05, 0.00, -10.0],
        [0.00, 0.05, -5.0],
        [0.00, 0.00, 1.0]
    ],dtype=np.float64)

    calibrator = CameraCalibration(camera_id="cam_01",homography=H)

    transformer = HomographyTransformer(calibration=calibrator)

    image_point = np.array([400.0,300.0])

    gnd_pt = transformer.image_to_ground(image_point)
    reconstructed = transformer.ground_to_image(gnd_pt)
    assert np.allclose(
        image_point,
        reconstructed,
        atol=1e-6
    )
    print(f'Image point: {image_point}')
    print(f'Ground point: {gnd_pt}')
    print(f'Reconstructed point: {reconstructed}')
    print('='*8,"Homography test successfully passed","="*8)

if __name__ == "__main__":
    test()
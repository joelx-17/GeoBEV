import numpy as np

from src.geobev.common.types import BEVObservation
from src.geobev.fusion.uncertainty_fusion import UncertaintyFusion


def main():

    observations = [
        BEVObservation(
            camera_id="CAM_01",
            timestamp=10.0,
            local_track_id=1,
            x=10.0,
            y=12.0,
            confidence=0.95,
            covariance=np.diag([1.0, 1.0]),
        ),
        BEVObservation(
            camera_id="CAM_02",
            timestamp=10.0,
            local_track_id=7,
            x=10.3,
            y=12.1,
            confidence=0.90,
            covariance=np.diag([0.1, 0.1]),
        ),
    ]

    fused_position, fused_covariance = UncertaintyFusion.fuse(observations)

    print("Fused position:", fused_position)

    print("Fused covariance:")
    print(fused_covariance)

    # The more precise second camera should have more influence.
    assert fused_position[0] > 10.0
    assert fused_position[0] < 10.3

    assert fused_covariance[0, 0] < 0.1

    print("\nUncertainty fusion test successfully passed!")


if __name__ == "__main__":
    main()

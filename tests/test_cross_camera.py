
from src.geobev.common.types import BEVObservation
from src.geobev.synchronization.synchronizer import (
    SynchronizedObservations
)
from src.geobev.association.cross_camera import (
    CrossCameraAssociator
)


def main():

    observations = [

        # Vehicle A from camera 1
        BEVObservation(
            "CAM_01", 10.0, 1,
            10.0, 12.0, 0.95
        ),

        # Vehicle B from camera 1
        BEVObservation(
            "CAM_01", 10.0, 2,
            25.0, 15.0, 0.92
        ),

        # Vehicle A from camera 2
        BEVObservation(
            "CAM_02", 10.05, 7,
            10.3, 12.1, 0.90
        ),

        # Vehicle B from camera 2
        BEVObservation(
            "CAM_02", 10.05, 8,
            25.2, 15.1, 0.91
        )
    ]

    group = SynchronizedObservations(
        timestamp=10.025,
        observations=observations
    )

    associator = CrossCameraAssociator(
        max_dist=2.0
    )

    matches = associator.associate_group(group)

    for match in matches:

        print(
            f"{match.camera_a} track {match.track_a}"
            f" <-> "
            f"{match.camera_b} track {match.track_b}"
            f" | Distance: {match.distance:.3f} m"
        )

    assert len(matches) == 2

    assert matches[0].track_a != matches[1].track_a
    assert matches[0].track_b != matches[1].track_b

    print("\nCross-camera association test successfully passed!")


if __name__ == "__main__":
    main()

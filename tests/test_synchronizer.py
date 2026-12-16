
from src.geobev.common.types import BEVObservation
from src.geobev.synchronization.synchronizer import (
    MultiCameraSynchronizer
)


def main():

    observations = [

        BEVObservation(
            camera_id="CAM_01",
            timestamp=10.00,
            local_track_id=1,
            x=10.0,
            y=12.0,
            confidence=0.95
        ),

        BEVObservation(
            camera_id="CAM_02",
            timestamp=10.08,
            local_track_id=4,
            x=10.2,
            y=12.1,
            confidence=0.90
        ),

        BEVObservation(
            camera_id="CAM_03",
            timestamp=10.05,
            local_track_id=7,
            x=10.1,
            y=12.0,
            confidence=0.92
        ),

        BEVObservation(
            camera_id="CAM_01",
            timestamp=11.00,
            local_track_id=2,
            x=15.0,
            y=14.0,
            confidence=0.88
        )
    ]

    synchronizer = MultiCameraSynchronizer(
        tolerance=0.1
    )

    groups = synchronizer.synchronize(observations)

    for i, group in enumerate(groups):

        print(f"\nGroup {i + 1}")
        print("Reference timestamp:", group.timestamp)

        for obs in group.observations:
            print(
                obs.camera_id,
                obs.local_track_id,
                obs.timestamp
            )

    assert len(groups) == 2
    assert len(groups[0].observations) == 3
    assert len(groups[1].observations) == 1

    print(f"\n{'='*10}Synchronization test successfully passed!{'='*10}")


if __name__ == "__main__":
    main()

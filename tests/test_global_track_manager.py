
import numpy as np

from src.geobev.global_tracking.global_track_manager import (
    GlobalTrackManager
)


def measurement(x, y, variance=0.1):
    return {
        "position": [x, y],
        "covariance": np.eye(2) * variance
    }


def test_global_track_manager():
    manager = GlobalTrackManager(
        max_missed=2,
        gating_threshold=9.21
    )

    # Frame 1: two vehicles appear.
    tracks = manager.update(
        0.0,
        [
            measurement(10.0, 10.0),
            measurement(30.0, 10.0)
        ]
    )

    assert len(tracks) == 2

    first_id = tracks[0]["track_id"]
    second_id = tracks[1]["track_id"]

    # Frame 2: both vehicles move.
    tracks = manager.update(
        1.0,
        [
            measurement(11.0, 10.0),
            measurement(29.0, 10.0)
        ]
    )

    assert len(tracks) == 2

    track_ids = {track["track_id"] for track in tracks}

    assert first_id in track_ids
    assert second_id in track_ids

    # Frame 3: only the first vehicle is observed.
    tracks = manager.update(
        2.0,
        [measurement(12.0, 10.0)]
    )

    assert len(tracks) == 2

    second_track = next(
        track for track in tracks
        if track["track_id"] == second_id
    )

    assert second_track["missed"] == 1

    # Frames 4, 5 and 6: no observations.
    manager.update(3.0, [])
    manager.update(4.0, [])
    tracks = manager.update(5.0, [])

    # Both tracks should now have expired.
    assert len(tracks) == 0
    print("Global track manager test passed!")


if __name__ == "__main__":
    test_global_track_manager()

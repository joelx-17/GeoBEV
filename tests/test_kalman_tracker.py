
import numpy as np

from src.geobev.global_tracking.kalman_tracker import (
    KalmanVehicleTracker
)


def test_kalman_tracker():
    tracker = KalmanVehicleTracker(
        track_id=1,
        initial_position=(10.0, 12.0),
        timestamp=0.0
    )

    measurements = [
        (11.0, 12.0),
        (12.0, 12.0),
        (13.0, 12.0),
        (14.0, 12.0)
    ]

    # Example fused measurement covariance in square metres.
    fused_covariance = np.array([
        [0.09, 0.01],
        [0.01, 0.12]
    ])

    for frame, measurement in enumerate(measurements, start=1):
        predicted = tracker.predict(float(frame))

        estimated = tracker.update(
            measurement,
            measurement_covariance=fused_covariance
        )

        print(f"\nFrame {frame}")
        print("Predicted position:", predicted)
        print("Estimated position:", estimated[:2])
        print("Estimated velocity:", estimated[2:])

    assert tracker.get_velocity()[0] > 0
    assert abs(tracker.get_velocity()[1]) < 0.1

    eigenvalues = np.linalg.eigvalsh(tracker.cov)
    assert np.all(eigenvalues > 0)

    print("\nKalman tracker test passed!")


if __name__ == "__main__":
    test_kalman_tracker()

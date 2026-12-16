
import numpy as np

from geobev.global_tracking.kalman_tracker import (
    KalmanVehicleTracker
)


def _hungarian_assignment(cost_matrix):
    """
    Solve rectangular linear assignment using the Hungarian algorithm.
    Returns (row_index, column_index) pairs.
    """
    cost = np.asarray(cost_matrix, dtype=float)

    if cost.ndim != 2:
        raise ValueError("Cost matrix must be 2-dimensional")

    rows, cols = cost.shape

    if rows == 0 or cols == 0:
        return []

    # The implementation below requires rows <= columns.
    transposed = rows > cols

    if transposed:
        cost = cost.T
        rows, cols = cost.shape

    u = np.zeros(rows + 1)
    v = np.zeros(cols + 1)
    p = np.zeros(cols + 1, dtype=int)
    way = np.zeros(cols + 1, dtype=int)

    for i in range(1, rows + 1):
        p[0] = i
        j0 = 0
        min_values = np.full(cols + 1, np.inf)
        used = np.zeros(cols + 1, dtype=bool)

        while True:
            used[j0] = True
            i0 = p[j0]
            delta = np.inf
            j1 = 0

            for j in range(1, cols + 1):
                if not used[j]:
                    current = (
                        cost[i0 - 1, j - 1]
                        - u[i0] - v[j]
                    )

                    if current < min_values[j]:
                        min_values[j] = current
                        way[j] = j0

                    if min_values[j] < delta:
                        delta = min_values[j]
                        j1 = j

            for j in range(cols + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    min_values[j] -= delta

            j0 = j1

            if p[j0] == 0:
                break

        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1

            if j0 == 0:
                break

    assignments = []

    for j in range(1, cols + 1):
        if p[j] != 0:
            pair = (p[j] - 1, j - 1)

            if transposed:
                pair = (pair[1], pair[0])

            assignments.append(pair)

    return assignments


class GlobalTrackManager:
    """
    Manages multiple global vehicle tracks.

    Input measurements:
        [
            {
                "position": [x, y],
                "covariance": [[var_x, cov_xy],
                               [cov_xy, var_y]]
            },
            ...
        ]

    Positions are in metres in the common BEV coordinate system.
    """

    def __init__(
        self,
        max_missed=10,
        gating_threshold=9.21,
        process_noise=1.0,
        default_measurement_noise=0.1
    ):
        if max_missed < 0:
            raise ValueError("max_missed must be non-negative")

        if gating_threshold <= 0:
            raise ValueError("gating_threshold must be positive")

        self.max_missed = int(max_missed)
        self.gating_threshold = float(gating_threshold)
        self.process_noise = float(process_noise)
        self.default_measurement_noise = float(
            default_measurement_noise
        )

        self.tracks = {}
        self.next_track_id = 1
        self.last_timestamp = None

    def _measurement_data(self, measurement):
        position = np.asarray(
            measurement["position"], dtype=float
        ).reshape(2)

        if not np.all(np.isfinite(position)):
            raise ValueError("Measurement position must be finite")

        covariance = measurement.get("covariance")

        if covariance is None:
            covariance = (
                np.eye(2) * self.default_measurement_noise
            )

        covariance = KalmanVehicleTracker.validate_covariance(
            covariance
        )

        return position, covariance

    @staticmethod
    def _mahalanobis_distance(track, position, covariance):
        H = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0]
        ], dtype=float)

        innovation = (
            position.reshape(2, 1) - H @ track.state
        )

        S = H @ track.cov @ H.T + covariance

        distance_squared = float(
            innovation.T @ np.linalg.solve(S, innovation)
        )

        return distance_squared

    def update(self, timestamp, measurements):
        """
        Update all tracks at one timestamp.

        Call once per synchronized observation time.
        Pass an empty list when no vehicles are observed.
        """
        timestamp = float(timestamp)

        if not np.isfinite(timestamp):
            raise ValueError("Timestamp must be finite")

        if (
            self.last_timestamp is not None
            and timestamp < self.last_timestamp
        ):
            raise ValueError("Timestamp cannot move backwards")

        prepared = [
            self._measurement_data(item)
            for item in measurements
        ]

        # Predict every existing track to this timestamp.
        track_ids = list(self.tracks.keys())

        for track_id in track_ids:
            self.tracks[track_id]["filter"].predict(timestamp)

        num_tracks = len(track_ids)
        num_measurements = len(prepared)

        matched_tracks = set()
        matched_measurements = set()

        if num_tracks > 0 and num_measurements > 0:
            invalid_cost = 1e9

            cost_matrix = np.full(
                (num_tracks, num_measurements),
                invalid_cost,
                dtype=float
            )

            for i, track_id in enumerate(track_ids):
                tracker = self.tracks[track_id]["filter"]

                for j, (position, covariance) in enumerate(prepared):
                    distance = self._mahalanobis_distance(
                        tracker, position, covariance
                    )

                    if distance <= self.gating_threshold:
                        cost_matrix[i, j] = distance

            assignments = _hungarian_assignment(cost_matrix)

            for i, j in assignments:
                if cost_matrix[i, j] >= invalid_cost:
                    continue

                track_id = track_ids[i]
                position, covariance = prepared[j]

                self.tracks[track_id]["filter"].update(
                    position,
                    measurement_covariance=covariance
                )

                self.tracks[track_id]["missed"] = 0
                self.tracks[track_id]["hits"] += 1

                matched_tracks.add(track_id)
                matched_measurements.add(j)

        # Tracks without a matched observation remain prediction-only.
        for track_id in track_ids:
            if track_id not in matched_tracks:
                self.tracks[track_id]["missed"] += 1

        # Retire tracks that have been missing too long.
        expired_ids = [
            track_id
            for track_id, data in self.tracks.items()
            if data["missed"] > self.max_missed
        ]

        for track_id in expired_ids:
            del self.tracks[track_id]

        # Every unmatched measurement starts a new global track.
        for j, (position, covariance) in enumerate(prepared):
            if j in matched_measurements:
                continue

            track_id = self.next_track_id
            self.next_track_id += 1

            tracker = KalmanVehicleTracker(
                track_id=track_id,
                initial_position=position,
                timestamp=timestamp,
                process_noise=self.process_noise,
                measurement_noise=self.default_measurement_noise
            )

            # Initialise position uncertainty from the measurement.
            tracker.cov[:2, :2] = covariance

            self.tracks[track_id] = {
                "filter": tracker,
                "missed": 0,
                "hits": 1
            }

        self.last_timestamp = timestamp

        return self.get_active_tracks()

    def get_active_tracks(self):
        """Return a snapshot of all currently active tracks."""
        result = []

        for track_id, data in self.tracks.items():
            tracker = data["filter"]

            result.append({
                "track_id": track_id,
                "position": tracker.get_position().copy(),
                "velocity": tracker.get_velocity().copy(),
                "covariance": tracker.cov.copy(),
                "missed": data["missed"],
                "hits": data["hits"]
            })

        return result

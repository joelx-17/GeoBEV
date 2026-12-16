import numpy as np

class KalmanVehicleTracker:
    def __init__(self,track_id,initial_position,timestamp,process_noise=1.0,measurement_noise=0.1):
        self.track_id = track_id
        position = np.asarray(
            initial_position, dtype=float
        ).reshape(2)
        if not np.all(np.isfinite(position)):
            raise ValueError("Initial position must be finite")

        if not np.isfinite(timestamp):
            raise ValueError("Timestamp must be finite")

        if process_noise < 0:
            raise ValueError("Process noise must be non-negative")

        if measurement_noise <= 0:
            raise ValueError("Measurement noise must be positive")
        self.state = np.array([[position[0]],[position[1]],[0.0],[0.0]])
        self.cov = np.diag([1.0,1.0,10.0,10.0])
        self.process_noise = float(process_noise)
        self.measurement_noise = float(measurement_noise)
        self.last_timestamp = float(timestamp)
    @staticmethod
    def validate_covariance(covariance):
        R = np.asarray(covariance,dtype=float)

        if R.shape !=(2,2):
            raise ValueError("Invalid shape for covariance matrix")
        if not np.all(np.isfinite(covariance)):
            raise ValueError("Covariance matrix does not contain finite values")
        if not np.allclose(R,R.T,atol=1e-8):
            raise ValueError("Covariance matrix is not symmetric")
        if np.linalg.det(R)==0:
            raise ValueError("Covariance matrix is singular which is not possible")
        return R
    def predict(self,timestamp):
        dt = timestamp-self.last_timestamp
        if dt<0:
            raise ValueError("Time cannot go backward")
        if dt==0:
            return self.state[:2].flatten()

        F = np.array([
            [1,0,dt,0],
            [0,1,0,dt],
            [0,0,1,0],
            [0,0,0,1]    
        ],dtype=np.float64
        )

        q = self.process_noise
        Q = q*np.array([
            [dt**4 /4,0, dt**3 /2,0],
            [0, dt**4 /4,0,dt**3 /2],
            [dt**3 /2,0, dt**2, 0],
            [0,dt**3 /2, 0, dt**2]
        ])
        self.state = F @ self.state
        self.cov = (F @ self.cov @ F.T) + Q
        self.last_timestamp = timestamp

        return self.get_position()
    def update(self,measured_position,measurement_covariance =None):
        z = np.asarray(measured_position,dtype=float).reshape(2,1)
        if not np.all(np.isfinite(z)):
            raise ValueError("Measurement position is invalid")
        H = np.array([
            [1,0,0,0],
            [0,1,0,0]
        ])
        if measurement_covariance is None:
            R = np.eye(2)*self.measurement_noise
        else:
            R = self.validate_covariance(measurement_covariance)
        innovation = z - H @ self.state
        S = (H @ self.cov @ H.T) + R
        K = np.linalg.solve(S,H@self.cov).T  
        self.state = self.state + K @ innovation
        # Joseph form for better numerical stability
        I = np.eye(4)

        self.cov = ((I - K @ H)@self.cov @ (I - K@H).T) + (K @ R @ K.T)
        # Remove tiny numerical asymmetry.
        self.cov = (
            self.cov + self.cov.T
        ) / 2.0

        return self.state.flatten()



    def get_position(self):
        return self.state[:2].flatten()
    def get_velocity(self):
        return self.state[2:].flatten()
import numpy as np
from geobev.common.types import BEVObservation

class UncertaintyFusion:
    @staticmethod
    def fuse(observations:BEVObservation):
        if not observations:
            raise ValueError("No observations to fuse")
        information_matrix = np.zeros((2,2))
        info_vector = np.zeros(2)

        for obs in observations:
            if obs.covariance is None:
                obs.covariance = np.eye(2) * 0.1
                #raise ValueError(f"Missing Covariance for {obs.camera_id}")
            cov = np.asarray(obs.covariance,dtype=np.float64)
            if cov.shape != (2,2):
                raise ValueError("Covariance Matrix is invalid")
            #Covariance matrix must be symmetric soo need to check that as well
            if not np.allclose(cov,cov.T,atol=1e-10):
                raise ValueError("Covariance matrix is not symmetric")
            #Covariance matrix must be positive definite
            if np.min(np.linalg.eigvalsh(cov))<=0:
                raise ValueError("Covariance matrix must be positive definite")
            #Singularity check
            if np.linalg.det(cov)==0:
                raise ValueError("Covariance matrix is singular")
            #If all checks passed, continue
            information = np.linalg.inv(cov)
            position = np.array([obs.x,obs.y])

            information_matrix+=information
            info_vector += information @ position

        fused_cov = np.linalg.inv(information_matrix)
        fused_pos = fused_cov @ info_vector

        return fused_pos, fused_cov
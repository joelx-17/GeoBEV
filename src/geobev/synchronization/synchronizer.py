from geobev.common.types import BEVObservation
from dataclasses import dataclass
from typing import List

@dataclass
class SynchronizedObservations:
    timestamp:float
    observations:List[BEVObservation]

class MultiCameraSynchronizer:
    def __init__(self,tolerance=0.1):
        if tolerance<0:
            raise ValueError("Tolerance must be a positive value")
        self.tolerance = tolerance
    def synchronize(self,observations):
        if not observations:
            return []
        observations = sorted(observations,key=lambda obs:obs.timestamp)

        groups=[]

        current_group = [observations[0]]

        for obs in observations[1:]:
            reference_time = current_group[0].timestamp
            if obs.timestamp - reference_time <=self.tolerance:
                current_group.append(obs)
            else:
                groups.append(current_group)
                current_group=[obs]
        groups.append(current_group)

        synchronized_groups = []
        for group in groups:
            reference_time = sum((obs.timestamp for obs in group))/len(group)

            synchronized_groups.append(SynchronizedObservations(reference_time,group))

        return synchronized_groups
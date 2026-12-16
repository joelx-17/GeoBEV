from dataclasses import dataclass
from typing import List
from itertools import combinations 
import math

from geobev.common.types import BEVObservation
from geobev.synchronization.synchronizer import SynchronizedObservations

@dataclass
class AssociationMatch:
    camera_a:str
    track_a:int
    camera_b:str
    track_b:int
    distance:float

class CrossCameraAssociator:
    def __init__(self,max_dist=2.0):
        if max_dist<=0:
            raise ValueError("Max Distance must be a positive value")
        self.max_dist = max_dist
    @staticmethod
    def calculate_dist(obs_a,obs_b):
        return math.hypot(obs_a.x-obs_b.x, obs_a.y-obs_b.y)

    def associate_pair(self,observations_a, observations_b):
        candidates=[]
        for i,obs_a in enumerate(observations_a):
            for j,obs_b in enumerate(observations_b):
                distance = self.calculate_dist(obs_a,obs_b)
                if distance<=self.max_dist:
                    candidates.append((distance,i,j))

        candidates = sorted(candidates,key=lambda item:item[0])

        used_a = set()
        used_b = set()
        matches=[]

        for distance, i,j in candidates:
            if i in used_a or j in used_b:
                continue
            obs_a = observations_a[i]
            obs_b = observations_b[j]

            matches.append(
                AssociationMatch(obs_a.camera_id,obs_a.local_track_id,obs_b.camera_id,obs_b.local_track_id,distance=distance)
            )
            used_a.add(i)
            used_b.add(j)
        return matches
    
    def associate_group(self,synchronized_group: SynchronizedObservations)->List[AssociationMatch]:
        camera_observations={}
        for obs in synchronized_group.observations:
            camera_observations.setdefault(obs.camera_id,[]).append(obs)
        matches = []
        camera_ids = sorted(camera_observations.keys())
        for cama,camb in combinations(camera_ids,2):
            pair_matches = self.associate_pair(camera_observations[cama],camera_observations[camb])
            matches.extend(pair_matches)
        return matches
            

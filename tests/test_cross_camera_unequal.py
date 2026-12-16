
from src.geobev.common.types import BEVObservation
from src.geobev.association.cross_camera import CrossCameraAssociator

camera_a = [
    BEVObservation("CAM_01", 10.0, 1, 10.0, 12.0, 0.9),
    BEVObservation("CAM_01", 10.0, 2, 30.0, 20.0, 0.9),
    BEVObservation("CAM_01", 10.0, 3, 50.0, 30.0, 0.9),
]

camera_b = [
    BEVObservation("CAM_02", 10.0, 4, 10.2, 12.1, 0.9),
    BEVObservation("CAM_02", 10.0, 5, 30.3, 20.1, 0.9),
]

associator = CrossCameraAssociator(max_dist=2.0)

matches = associator.associate_pair(camera_a, camera_b)

for match in matches:
    print(match)

assert len(matches) == 2
assert matches[0].track_a == 1
assert matches[0].track_b == 4
assert matches[1].track_a == 2
assert matches[1].track_b == 5

print("Cross-camera unequal detection test passed!")

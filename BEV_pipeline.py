# imports
import argparse
from src.geobev.calibration.calibration_manager import (
    HomographyTransformer,
    CameraCalibration,
    CalibrationManager,
)
from src.geobev.common.types import CameraCalibration, BEVObservation
from src.geobev.bev.visualizer import BEVCoordinateSystem, BEVVisualizer
from src.geobev.fusion.uncertainty_fusion import UncertaintyFusion
from src.geobev.global_tracking.global_track_manager import GlobalTrackManager
from src.geobev.tracking.local_tracker import LocalTracker, TrackedDetection, Detection
from src.geobev.association.cross_camera import CrossCameraAssociator
from src.geobev.synchronization.synchronizer import *
from src.geobev.common.camera_config import load_camera_config
from  dataset_loader import *
import matplotlib.pyplot as plt
from utils import *
import os
os.makedirs("outputs/bev_generated",exist_ok=True)
#Variables
global_tracker = GlobalTrackManager()
fusion = UncertaintyFusion()

def parse_args():
    parser = argparse.ArgumentParser(
        description="Arguments for main"
    )
    parser.add_argument("--scene", type=int, default=0, help="dataset ID")
    return parser.parse_args()


def main():
    args = parse_args()
    scene_id = args.scene
    CAM_LIST = load_camera_config(config_path="configs/experiments/cameras.yaml")
    CAM_LIST = [camera["camera_id"] for camera in CAM_LIST]
    calibration_manager = CalibrationManager()
    H = {}
    for i in range (1,5):
        H[CAM_LIST[i-1]]  = find_homography(int(CAM_LIST[i-1][-1]),0)
        calibration = CameraCalibration(camera_id=CAM_LIST[i-1],homography=H[CAM_LIST[i-1]])
        calibration_manager.add_camera(calibration=calibration)
    # Cross Camera Associator
    associator = CrossCameraAssociator(max_dist=1.5)
    #BEV grid definition
    xmin,xmax = -20,70
    ymin,ymax =-80,-20
    res = 0.1
    width = int((xmax-xmin)/res)
    height = int((ymax-ymin)/res)
    #Ground to BEV transformation
    G = np.array([
        [1/res,0,-xmin/res],
        [0,-1/res,ymax/res],
        [0,0,1]
    ],dtype=np.float64)
    #Create the BEV coordinate system
    bev_coordinate_system = BEVCoordinateSystem(xmin=xmin, xmax=xmax,ymin=ymin,ymax=ymax)

    NUM_FRAMES = 250  # Change to the total number of frames
    DELAY = 30        # Approx. 33 FPS
    trackers = {
        cam_id : LocalTracker(camera_id=cam_id) for cam_id in CAM_LIST
    }

    for frame_num in range(NUM_FRAMES):

        accumulator = np.zeros(
            (height, width, 3), dtype=np.float32
        )
        count = np.zeros((height, width), dtype=np.float32)
        observations = []
        frame_observations = []
        for cam_id in CAM_LIST:

            # Load synchronized frame from each camera
            image = load_image(
                int(cam_id[-1]), 0, frame_num
            )
            detections =trackers[cam_id].update(image,frame_num)
            transformer = calibration_manager.get_transformer(cam_id)
            bev_observations = trackers[cam_id].create_bev_observations(detections,frame_num,transformer)
            for obs in bev_observations:
                observations.append(obs)
                frame_observations.append(obs)
            
            # Image -> ground -> BEV
            
            H_image_to_bev = G @ H[cam_id]

            warped = cv2.warpPerspective(
                image,
                H_image_to_bev,
                (width, height)
            )

            # Camera coverage mask
            mask = np.ones(image.shape[:2], dtype=np.uint8)

            warped_mask = cv2.warpPerspective(
                mask,
                H_image_to_bev,
                (width, height),
                flags=cv2.INTER_NEAREST
            )

            valid = warped_mask > 0

            accumulator[valid] += warped[valid].astype(np.float32)
            count[valid] += 1
        synchronizer = SynchronizedObservations(
            timestamp=float(frame_num),observations=frame_observations
        )
        matches = associator.associate_group(synchronizer)
        for match in matches:
            print(
        f"{match.camera_a}:ID {match.track_a} "
        f"<-> {match.camera_b}:ID {match.track_b} "
        f"| Distance: {match.distance:.2f} m"
    )
        # Blend camera views
        bev = np.zeros((height, width, 3), dtype=np.uint8)

        valid = count > 0
        bev[valid] = (
            accumulator[valid] / count[valid, None]
        ).astype(np.uint8)

        # Display current reconstructed BEV
        #cv2.imshow("Multi-Camera BEV Stream", bev)
        visualizer = BEVVisualizer(bev_coordinate_system)
        visualizer.set_background(bev)
        camera_colors = {
            "CAM_01": (0,255,0),
            "CAM_02": (255,0,0),
            "CAM_03":(0,165,255),
            "CAM_04": (255,0,255)
        }
        for obs in observations:
            visualizer.draw_vehicle(
                obs.x,obs.y,label=f'{obs.camera_id[-1]}: {obs.local_track_id}',color=camera_colors[obs.camera_id]
            )
        measurements=[]
        used = set()
        for match in matches:
            obs_a = next(
                obs for obs in frame_observations if obs.camera_id == match.camera_a and obs.local_track_id==match.track_a
            )
            obs_b = next(
                       obs for obs in frame_observations if obs.camera_id == match.camera_b and obs.local_track_id==match.track_b
                        )
            fused_position, fused_covariance = fusion.fuse([obs_a,obs_b])
            measurements.append({
                "position": fused_position,
                "covariance":fused_covariance
            })
            used.add((obs_a.camera_id, obs_b.local_track_id))
            used.add((obs_b.camera_id, obs_b.local_track_id))
            px_a,py_a = visualizer.coordinatessys.metric_to_pixel(obs_a.x,obs_b.y)
            px_b, py_b = visualizer.coordinatessys.metric_to_pixel(obs_b.x, obs_b.y)
            cv2.line(visualizer.visualiser, (px_a,py_a),(px_b, py_b),(255,255,0),2)
        # Keep observations that weren't matched.
        for obs in frame_observations:

            key = (obs.camera_id, obs.local_track_id)

            if key not in used:
                    measurements.append({
                        "position": np.array([obs.x, obs.y]),
                        "covariance": np.eye(2) * 0.1
                    })
        active_tracks = global_tracker.update(
        timestamp=float(frame_num),
        measurements=measurements
    )
        for track in active_tracks:
            print(
        f"Global ID: {track['track_id']} | "
        f"Position: {track['position']}")
            x,y = track["position"]
            visualizer.draw_vehicle(x=float(x),y=float(y),label=f"Global {track['track_id']}",color=(0,255,0)),
        cv2.imshow("Final BEV with tracking",visualizer.get_visualiser())
        visualizer.save(Path(f"outputs/scene_{scene_id}/{frame_num:08d}.png"))
        key = cv2.waitKey(DELAY) & 0xFF

        if key == ord('q'):
            break

if __name__ =="__main__":
    main()
from dataset_loader import load_video
from concurrent.futures import ThreadPoolExecutor
import threading, time
class MultiCameraManager:
    def __init__(self,camera_ids,scene_id,homography_loader, feed_loader):
        self.CAM_LIST = camera_ids
        self.scene_id = scene_id
        self.homography_loader = homography_loader
        self.feed_loader = feed_loader

        self.homographies = {}
        self.feeds = {}
    def initialise_one_camera(self,camera_id):
        homography = self.homography_loader(camera_id[-1],self.scene_id)
        feed_cap = self.feed_loader(camera_id[-1],self.scene_id)
        if not feed_cap.isOpened():
            raise ValueError(f"Failed to initialise Camera id: {camera_id}")

        print(f"Initialisation of Cam: {camera_id} done")
        return homography,feed_cap
    def initialise(self):
        with ThreadPoolExecutor(max_workers=len(self.CAM_LIST)) as executor:
            futures = {}
            for cam_id in self.CAM_LIST:
                future = executor.submit(self.initialise_one_camera,camera_id=cam_id)
                futures[cam_id] = future
            for cam_id, future in futures.items():
                homography, cap = future.result()
                self.homographies[cam_id] = homography
                self.feeds[cam_id] = cap






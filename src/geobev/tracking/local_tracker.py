from dataclasses import dataclass
import numpy as np
from ultralytics import YOLO
from geobev.common.device import get_device
from geobev.calibration.homography import HomographyTransformer
from geobev.common.types import BEVObservation

@dataclass
class Detection:
    bbox:np.ndarray
    confidence:float
    class_id:int

@dataclass
class TrackedDetection:
    bbox:np.ndarray
    confidence:float
    class_id:int
    track_id: int

class LocalTracker:
    def __init__(self,camera_id,model_path="yolo11s.pt",device="auto"):
        self.camera_id = camera_id
        self.tracker = None
        self.device = get_device(device)
        self.detector = YOLO(model_path)
        print(f'[{self.camera_id}] YOLO Object detector loaded on {self.device}')
    def update(self,frame,timestamp=None):
        results = self.detector.track(frame,persist=True,tracker = "bytetrack.yaml",device=self.device,verbose=False)
        tracked_detections = []

        for result in results:
            boxes = result.boxes.xyxy.cpu().numpy()
            track_ids = result.boxes.id.cpu().numpy()
            confidences = result.boxes.conf.cpu().numpy()
            class_ids = result.boxes.cls.int().cpu().numpy()

            for bbox, track_id,conf,class_id in zip(boxes,track_ids,confidences,class_ids):
                tracked_detections.append(TrackedDetection(bbox,confidence=float(conf),track_id=int(track_id),class_id=int(class_id)))
            return tracked_detections
    def get_ground_contact_point(self,bbox):
        x1,y1,x2,y2 = bbox
        x = ((x1+x2)/2)
        y = y2
        return np.array([x,y],dtype=np.float64)
    def get_ground_position(self,bbox,homography_transformer):
        image_pt = self.get_ground_contact_point(bbox)
        gnd_pt = homography_transformer.image_to_ground(image_pt)
        return gnd_pt       
    def create_bev_observations(self,tracked_detections,timestamp,homography_transformer):
        bevobservations=[]
        for detection in tracked_detections:
            bbox = detection.bbox
            x,y = self.get_ground_position(bbox,homography_transformer)
            bevobservations.append(BEVObservation(x=float(x),y=float(y),timestamp=timestamp,camera_id=self.camera_id, local_track_id=detection.track_id,confidence=detection.confidence))
            print(f"{self.camera_id} | Local ID: {detection.track_id} | Ground position: ({x:.2f},{y:.2f})")
        return bevobservations
from pathlib import Path
from utils import *
import cv2
import numpy as np
def load_calibration(camera_id,scene_id):
    fs = cv2.FileStorage(f"{DATA_DIR}/scene_{scene_id}/calibrations/CAM{camera_id}.xml",cv2.FILE_STORAGE_READ)

    K = fs.getNode("intrinsic").mat()
    Pose = fs.getNode("extrinsic").mat()

    fs.release()
    return K,Pose
def find_homography(camera_id,scene_id):
    K,Pose_initial = load_calibration(camera_id=camera_id,scene_id=scene_id)
    Pose_final = np.zeros((3,3),dtype=np.float64)
    Pose_final[:,:2] = Pose_initial[:,:2]
    Pose_final[:,2] = Pose_initial[:,-1]
    H_ground_to_image = K@Pose_final
    H_ground_to_image /= H_ground_to_image[2, 2]
    H_image_to_ground = np.linalg.inv(H_ground_to_image)
    H_image_to_ground /= H_image_to_ground[2, 2]

    return H_image_to_ground

def load_video(camera_id,scene_id):
    path = f"{DATA_DIR}/scene_{scene_id}/video/seq_000_i0{camera_id}.avi"
    cap = cv2.VideoCapture(path)
    return cap
def load_image(camera_id, scene,frame_num):
    path = f"{DATA_DIR}/scene_{scene}/Image_subsets/C{camera_id}"
    img = cv2.imread(f'{path}/{frame_num:08d}.png')
    img = cv2.cvtColor(img,cv2.COLOR_BGR2RGB)
    return img
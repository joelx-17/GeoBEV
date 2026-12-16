from geobev.common.camera_config import load_camera_config

config_path = "configs/experiments/cameras.yaml"

cameras = load_camera_config(config_path)

print("Enabled cameras:")

for camera in cameras:
    print(camera["camera_id"])

print(f"\nTotal cameras: {len(cameras)}")

assert len(cameras) == 4
print("Camera configuration test passed!")
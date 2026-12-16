from pathlib import Path
import yaml

def load_camera_config(config_path):
    config_path = Path(config_path)
    with config_path.open('r') as file:
        config = yaml.safe_load(file)
    cameras = config.get("cameras",[])
    if not cameras:
        raise ValueError("No cameras found in the configuration file")
    camera_ids = [camera["camera_id"] for camera in cameras]
    if len(camera_ids) != len(set(camera_ids)):
        raise ValueError("Camera IDs must be unique.")

    return [camera for camera in cameras if camera.get('enabled',True)]
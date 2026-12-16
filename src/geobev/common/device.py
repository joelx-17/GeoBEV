import torch

def get_device(preference='auto'):
    if preference=='auto':
        return "0" if torch.cuda.is_available() else "cpu"
    if preference=="cpu":
        return "cpu"
    if preference=="0":
        if not torch.cuda.is_available():
            raise RuntimeError("GPU requested but isnt available")
        return "0"
    raise ValueError("Invalid preference: select auto, cpu or 0")
import cv2
from geobev.tracking.local_tracker import LocalTracker


# 
video_path = "scripts/seq_000_i01.avi"
cap = cv2.VideoCapture(video_path)

if not cap.isOpened():
    raise RuntimeError("Invalid video path")

tracker = LocalTracker(
    camera_id="CAM_01",
    model_path="yolo11s.pt",
    device="auto"
)
while True:
    ret, frame = cap.read()
    if not ret:
        break
    tracked_objs = tracker.update(frame)

    for obj in tracked_objs:
        x1,y1,x2,y2 = obj.bbox
        cv2.rectangle(frame, (int(x1),int(y1)),(int(x2),int(y2)),(0,255,0),2)
        cv2.putText(frame,f"ID: {obj.track_id}",(int(x1),int(y1)-10),cv2.FONT_HERSHEY_SIMPLEX,0.6,(0,255,0),2)
        cv2.imshow("GeoBEV YOLO detect",frame)
    if cv2.waitKey(1) & 0xFF == ord("q"):
        break    
cap.release()
cv2.destroyAllWindows()
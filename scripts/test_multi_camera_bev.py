from geobev.bev.visualizer import BEVCoordinateSystem,BEVVisualizer

def test_multi_camera():
    bev = BEVCoordinateSystem(xmin=0,xmax=50,ymin=0,ymax=30,resolution=0.1)
    visualiser = BEVVisualizer(bev)
    visualiser.draw_grid(spacing=5.0)
    #Observations
    camera_observations = {
        "CAM_01": [
            (5, 12),
            (10, 12),
            (15, 12),
            (20, 12),
            (25, 12)
        ],

        "CAM_02": [
            (25, 2),
            (25, 6),
            (25, 10),
            (25, 14),
            (25, 18)
        ],

        "CAM_03": [
            (45, 22),
            (40, 21),
            (35, 19),
            (30, 16),
            (25, 12)
        ]
    }  
    colors = {
        "CAM_01":(255,0,0),
        "CAM_02":(0,255,0),
        "CAM_03":(0,0,255)
    }

    #Alg
    for camera_id,observations in camera_observations.items():
        for index, (x,y) in enumerate(observations):
            visualiser.draw_vehicle(x,y,label=f"{camera_id}_{index}",color=colors[camera_id])


    visualiser.save("outputs/multi_camera_bev.png")

if __name__=="__main__":
    test_multi_camera()
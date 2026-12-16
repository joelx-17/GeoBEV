from geobev.bev.bev_grid import BEVCoordinateSystem, BEVGrid
import numpy as np
import cv2
class BEVVisualizer:
    def __init__(self,coordinatesystem: BEVCoordinateSystem):
        self.coordinatessys = coordinatesystem
        self.visualiser  = np.zeros((self.coordinatessys.height, self.coordinatessys.width,3), dtype=np.uint8)
        self.visualiser[:] = (35,35,35)
    def set_background(self,image):
        if image.shape != self.visualiser.shape:
            raise ValueError("Image is not the same size")
        self.visualiser = image.copy()
    
    def draw_vehicle(self,x,y,label="Vehicle",color=(0,255,0)):
        if not self.coordinatessys.is_inside(x,y):
            return False

        px,py = self.coordinatessys.metric_to_pixel(x,y)

        cv2.circle(self.visualiser,(px,py),5,color,-1)
        cv2.putText(self.visualiser,label,(px+7,py-7),cv2.FONT_HERSHEY_SIMPLEX,0.4,color,1)

    def draw_grid(self,spacing=5.0):
        cs = self.coordinatessys
        x = cs.xmin

        while x<=cs.xmax:
            px,_ = cs.metric_to_pixel(x,cs.ymin)
            cv2.line(self.visualiser,(px,0),(px,cs.height-1),(65,65,65),1)
            x+=spacing

        y = cs.ymin
        while y<=cs.ymax:
            _,py = cs.metric_to_pixel(cs.xmin,y)
            cv2.line(self.visualiser, (0,py),(cs.width-1,py),(65,65,65),1)
            y+=spacing
    def save(self,path):
        cv2.imwrite(path,self.visualiser)
        print('='*10,"BEV grid saved","="*10)
    def get_visualiser(self):
        return self.visualiser


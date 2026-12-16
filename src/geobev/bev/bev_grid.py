from geobev.bev.coordinatesystems import BEVCoordinateSystem
import numpy as np

class BEVGrid:
    def __init__(self, coordinate_system:BEVCoordinateSystem):
        self.coordinate_system = coordinate_system
        self.grid = np.zeros((self.coordinate_system.height,self.coordinate_system.width,3),dtype=np.uint8)
    def add_vehicle(self,x,y,color=(0,255,0)):
            if not self.coordinate_system.is_inside(x,y):
                 return False
            px, py = self.coordinate_system.metric_to_pixel(x,y)

            if not (0<=px<=self.grid.shape[1] or 0<=py<=self.grid.shape[0]):
                 return False
            self.grid[px,py] = color
            return True
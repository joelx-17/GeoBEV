from dataclasses import dataclass

@dataclass
class BEVCoordinateSystem:
    xmin:float
    xmax:float
    ymin:float
    ymax:float
    resolution:float = 0.1

    def __post_init__(self):
        if self.xmin >=self.xmax:
            raise ValueError("Invalid X boundaries")
        if self.ymax<=self.ymin:
            raise ValueError("Invalid Y boundaries")
        if self.resolution<=0:
            raise ValueError("BEV Resolution must be a positive value")
    @property
    def width(self):
        return round((self.xmax-self.xmin)/self.resolution)
    @property
    def height(self):
        return round((self.ymax-self.ymin)/self.resolution)
    def metric_to_pixel(self,x,y):
        px = round((x-self.xmin)/self.resolution)
        py = round((self.ymax-y)/self.resolution)
        return px,py

    def pixel_to_metric(self, px, py):
        x = (px * self.resolution) + self.xmin
        y = self.ymax - (py*self.resolution)
        return x,y
    def is_inside(self,x,y):
        return(self.xmin<=x<=self.xmax and self.ymin<=y<=self.ymax)
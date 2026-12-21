"""Vectorized separating-axis proxy monitor, independent post-analysis uses clipping."""
import numpy as np
from layout import BOUNDS


class ProxyMonitor:
    def __init__(self,rectangles):
        rect=np.asarray(rectangles)
        self.centers=np.column_stack(((rect[:,0]+rect[:,1])/2,(rect[:,2]+rect[:,3])/2))
        self.half=np.column_stack(((rect[:,1]-rect[:,0])/2,(rect[:,3]-rect[:,2])/2))

    def gap(self,p):
        c,s=np.cos(p[2]),np.sin(p[2])
        axes=np.array([[1,0],[0,1],[c,s],[-s,c]])
        robot_radius=.5*np.abs(axes@np.array([c,s]))+.32*np.abs(axes@np.array([-s,c]))
        obstacle_radius=self.half@np.abs(axes).T
        gaps=np.abs((self.centers-p[:2])@axes.T)-obstacle_radius-robot_radius
        object_gap=np.max(gaps,axis=1).min()
        dx=.5*abs(c)+.32*abs(s);dy=.5*abs(s)+.32*abs(c)
        wall_gap=min(p[0]-dx-BOUNDS[0],BOUNDS[1]-p[0]-dx,p[1]-dy-BOUNDS[2],BOUNDS[3]-p[1]-dy)
        return float(min(object_gap,wall_gap))

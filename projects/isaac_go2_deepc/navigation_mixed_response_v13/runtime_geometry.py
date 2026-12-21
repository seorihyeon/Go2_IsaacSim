"""Vectorized separating-axis proxy monitor, independent post-analysis uses clipping."""
import numpy as np
from layout import BOUNDS


class ProxyMonitor:
    def __init__(self,rectangles,footprint):
        rect=np.asarray(rectangles)
        self.centers=np.column_stack(((rect[:,0]+rect[:,1])/2,(rect[:,2]+rect[:,3])/2))
        self.half=np.column_stack(((rect[:,1]-rect[:,0])/2,(rect[:,3]-rect[:,2])/2))
        xmin,xmax,ymin,ymax=footprint
        self.offset=np.array([(xmin+xmax)/2,(ymin+ymax)/2])
        self.robot_half=np.array([(xmax-xmin)/2,(ymax-ymin)/2])

    def gap(self,p):
        c,s=np.cos(p[2]),np.sin(p[2])
        axes=np.array([[1,0],[0,1],[c,s],[-s,c]])
        center=p[:2]+np.array([[c,-s],[s,c]])@self.offset
        hx,hy=self.robot_half
        robot_radius=hx*np.abs(axes@np.array([c,s]))+hy*np.abs(axes@np.array([-s,c]))
        obstacle_radius=self.half@np.abs(axes).T
        gaps=np.abs((self.centers-center)@axes.T)-obstacle_radius-robot_radius
        object_gap=np.max(gaps,axis=1).min()
        dx=hx*abs(c)+hy*abs(s);dy=hx*abs(s)+hy*abs(c)
        wall_gap=min(center[0]-dx-BOUNDS[0],BOUNDS[1]-center[0]-dx,center[1]-dy-BOUNDS[2],BOUNDS[3]-center[1]-dy)
        return float(min(object_gap,wall_gap))

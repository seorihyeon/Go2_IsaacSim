from observation_noise import Observations,local_velocity,math
def test():
    c=Observations(100,'baseline',[0,0,0])
    assert abs(math.hypot(*c.bias[:2])-.04)<1e-12
    assert abs(abs(c.bias[2])-math.pi/180)<1e-12
    class Fixed:
        def __init__(self):self.out=iter([.02,.019,.8,.5])
        def random(self):return next(self.out)
        def gauss(self,m,s):return m+s
    c.rng=Fixed();c.laser=Fixed();c.bias=[0,0,0];c.prev=[0,0,0]
    p,v,r,d=c.step([0,0,0],[1.,1.,12.,11.999])
    assert d==[1] and r==[1.02,12.,12.,12.]
    sd=math.sqrt(1-math.exp(-.05))
    assert abs(p[0]-.02*sd)<1e-12 and abs(p[2]-sd*math.pi/300)<1e-12
    assert abs(v[2]-p[2]*10)<1e-12
    v=local_velocity([1,1,math.pi/2],[1,1.1,math.pi/2],.1)
    assert math.dist(v,[1,0,0])<1.e-10
    assert abs(local_velocity([0,0,math.pi-.1],[0,0,-math.pi+.1],.1)[2]-2)<1.e-10
    print("PASS observation noise and angular odometry")
if __name__=='__main__':test()

"""Deterministic point cloud and pairing tests. No running ROS or world needed."""
import numpy as np
from measure import centers, pair
from math import cos, sin, radians, atan2, degrees
rng=np.random.default_rng(83)
def sphere(f,s):
    c=np.array([f-.70,-s,-1.05])
    n=rng.normal(size=(270,3))
    n/=np.linalg.norm(n,axis=1)[:,None]
    n=n[n@c < -1.1]
    return c+.75*n+rng.normal(0,.012,n.shape)
for angle in (-35,-14,0,12,39):
    yaw=radians(angle)
    p=[(f*cos(yaw)+s*sin(yaw),-f*sin(yaw)+s*cos(yaw)) for f,s in
       [(6,3.4),(6,-5.6),(11.4,5.5),(11.4,-3.5)]]
    actual=centers(np.concatenate([sphere(*v) for v in p]))
    assert len(actual)==4,(p,actual)
    seen=[(k,degrees(atan2(s,f))) for (f,s),k in zip(p,[1,2,1,2])]
    mem=[]
    data,src=pair(actual,seen,yaw,mem)
    assert data and np.linalg.norm(np.array(data[1:3])-np.mean(p[:2],axis=0))<.08
    assert pair(actual,[],yaw,mem)[1]=='tracked'
    assert pair(actual,[],yaw,[])[0] is None
assert pair([(4,4.5),(9,-4.5)],[(1,48),(2,-26)],0,[])[0] is None
assert pair([(4,4.5),(4,-4.5)],[(2,48),(1,-48)],0,[])[0] is None
assert pair([],[],0,[])[0] is None
print('PASS sphere fits, five headings, pairing, color loss, diagonal and empty scans')

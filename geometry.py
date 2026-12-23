"""CPU FK, mesh BVH and swept 26-DOPs for the fixed 4-corner fixture."""
import ctypes as ct
from itertools import combinations
import gzip,json,sys
from pathlib import Path
import numpy as np
from shared import cuboid,DIRECTIONS
from socs.spatial import OBB
from socs.spatial.polyhedral_sweep import SweptPart,parts_may_intersect

ROOT=Path(__file__).parent
D=json.loads(gzip.decompress((ROOT/'input.gz').read_bytes()))
N=np.array(DIRECTIONS)
links=D['links']
offset=np.array([c for _,c,_ in links]+[[0]*3]*len(D['gun']))
half=np.array([s for _,_,s in links]+[s for _,_,s,_ in D['gun']])/2
L=len(half)
gun=np.array([c for _,c,_,_ in D['gun']])
delta=np.array([c for _,_,_,c in D['gun']])-gun
def fk(i,q,g):
    q=np.asarray(q)
    m=len(q)
    p=np.empty((m,L,4,3))
    sign=-1 if i<2 else 1
    p[:,0,:3]=D["axes"][i] if "axes" in D else [[0,1,0],[-sign,0,0],[0,0,sign]]
    p[:,0,3]=D['bases'][i]
    for j,(off,axis) in enumerate(D['joints']):
        b=p[:,j,:3]
        p[:,j+1,3]=p[:,j,3]+off@b
        u,v=(axis+1)%3,(axis+2)%3
        x,y=b[:,u],b[:,v]
        t=q[:,j,None]
        c,s=np.cos(t),np.sin(t)
        p[:,j+1,axis]=b[:,axis]
        p[:,j+1,u]=c*x+s*y
        p[:,j+1,v]=-s*x+c*y
    p[:,7:,:3]=p[:,6:7,:3]
    p[:,7:,3]=p[:,6:7,3]+(gun+np.asarray(g).reshape(-1,1,1)*delta)@p[:,6,:3]
    return p

class Mesh:
    def __init__(self):
        lib=ct.CDLL(str(ROOT/('mesh.dll' if sys.platform=='win32' else 'mesh.so')))
        self.test=lib.check
        ptr=np.ctypeslib.ndpointer(flags='C_CONTIGUOUS')
        self.test.argtypes=[ptr,ptr,ptr,ct.c_int,ct.c_int,ptr,ptr,ct.c_int]
        nodes=[]
        triangles=[]
        def tree(ts):
            lo,hi=ts.min((0,1)),ts.max((0,1))
            if len(ts)==1:
                l,r=-1,len(triangles)
                triangles.append(ts[0])
            else:
                x=ts.mean(1)
                ts=ts[x[:,np.ptp(x,0).argmax()].argsort()]
                mid=len(ts)//2
                l,r=tree(ts[:mid]),tree(ts[mid:])
            nodes.append(((lo+hi)/2,(hi-lo)/2,l,r))
            return len(nodes)-1
        self.ids=[tree(np.array(v)[np.array(f)]*D['scale']) for v,f in D['meshes']]
        self.ids.extend(tree(np.array(cuboid(h))) for h in half[7:])
        self.fix=[tree(np.array(cuboid(np.array(h)))) for _,_,h in D['fixtures']]
        self.station=np.array([[*np.eye(3),c] for _,c,_ in D['fixtures']])
        self.nodes=np.array(nodes,dtype=[('c','3f8'),('h','3f8'),('l','i4'),('r','i4')])
        self.tris=np.array(triangles,dtype='d')
        self.local=[(a,b) for a,b in combinations(range(L),2) if b>a+1 and a<6]
    def check(self,poses,ids,pairs):
        p=np.ascontiguousarray(poses,dtype='d')
        assert p.shape[1:]==(len(ids),4,3) and self.nodes.itemsize==56
        k=self.test(self.nodes,self.tris,p,len(p),len(ids),np.array(ids,np.int32),np.array(pairs,np.int32),len(pairs))
        if k==-2:raise ValueError('Mesh limit')
        if k>=0:return k//len(pairs),pairs[k%len(pairs)]
    def static(self,i,q,g=0.,sheet=None):
        p=fk(i,q,g)
        pairs=self.local+[(a,L+j) for a in range(L) for j,(name,_,_) in enumerate(D['fixtures'])
                          if (a or name!='ABCD'[i]+' mount') and not (name==sheet and a>=7 and D['gun'][a-7][0].endswith(' tip'))]
        return self.check(np.concatenate((p,np.broadcast_to(self.station,(len(q),*self.station.shape))),1),
                          self.ids+self.fix,pairs)
    def fleet(self,poses):
        pairs=[(a,b) for a,b in combinations(range(len(poses)*L),2)
               if a//L!=b//L or (a%L,b%L) in self.local]
        for start in range(0,len(poses[0]),512):
            hit=self.check(np.concatenate([p[start:start+512] for p in poses],1),len(poses)*self.ids,pairs)
            if hit:return start+hit[0],hit[1]

class Sweep:
    def __init__(self,i,tr):
        q,g=zip(*tr)
        self.p=fk(i,q,g)
        self.center=self.p[:,:,3]+np.einsum('li,tlij->tlj',offset,self.p[:,:,:3])
        c=self.center@N.T
        h=np.einsum('li,tlik->tlk',half,abs(self.p[:,:,:3]@N.T))
        depth,radius,stroke=np.array(D['radii']).T
        travel=np.pad(abs(np.diff(q,axis=0)).cumsum(1),((0,0),(1,0)))[:,depth.astype(int)]
        self.pad=(radius*travel**2+2*travel*stroke*abs(np.diff(g))[:,None])/8+1e-10
        self.bounds=np.stack([np.minimum((c-h)[:-1],(c-h)[1:])-self.pad[:,:,None],
                              np.maximum((c+h)[:-1],(c+h)[1:])+self.pad[:,:,None]],-1)
        self.lo=self.bounds[:,:,:3,0].min(1)
        self.hi=self.bounds[:,:,:3,1].max(1)
    def part(self,t,j):
        def box(k):return OBB(tuple(self.center[k,j]),tuple(map(tuple,self.p[k,j,:3])),tuple(half[j]))
        return SweptPart(tuple(self.bounds[t,j].flat),box(t),box(t+1),self.pad[t,j])
    def hit(self,other,x,y,n):
        # Time-aligned segment AABBs prune groups of per-link 26-DOP leaves.
        u=np.arange(x,x+n) if len(self.lo)>1 else np.zeros(n,int)
        v=np.arange(y,y+n) if len(other.lo)>1 else np.zeros(n,int)
        keep=np.flatnonzero(((self.lo[u]<=other.hi[v])&(other.lo[v]<=self.hi[u])).all(1))
        if not len(keep):return
        a,b=self.bounds[u[keep]],other.bounds[v[keep]]
        t,j,k=np.nonzero((a[:,:,None,0,0]<=b[:,None,:,0,1])&(b[:,None,:,0,0]<=a[:,:,None,0,1]))
        for z in range(1,13):
            if not len(t):return
            ok=(a[t,j,z,0]<=b[t,k,z,1])&(b[t,k,z,0]<=a[t,j,z,1])
            t,j,k=t[ok],j[ok],k[ok]
        for r,f,h in zip(keep[t],j,k):
            if parts_may_intersect(self.part(u[r],f),other.part(v[r],h)):return int(r)


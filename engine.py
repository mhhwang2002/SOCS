"""Fixed W/S/A/H, symmetric path reduction and command completion traffic."""
from collections import Counter
from math import ceil
from itertools import pairwise,product
from functools import lru_cache
from time import perf_counter
import numpy as np
from socs.robots.serial_arm.motion_planner import MotionPlanner
from socs.robots.serial_arm.abb_irb120 import SPEED_LIMITS,SIM_ACCELERATION_LIMITS,JOINT_LIMITS
from shared import evaluate,execute,samples,shortcuts,edges
from geometry import Mesh,Sweep,D,L,half,fk

mp=MotionPlanner(SPEED_LIMITS,SIM_ACCELERATION_LIMITS)
DT=.02
def motion(p,r):
    if len(p)==2:return mp.move(*p)
    timed=[(0.,p[0])]
    for a,b in pairwise(p):
        timed.append((timed[-1][0]+mp.move(a,b).duration,b))
    return mp.path(timed,rounding=r)

class Solver:
    def __init__(self,report=print,width=5,mesh=None):
        self.report=report
        self.width=width
        self.mesh=mesh or Mesh()
        self.objects={}
        self.sweeps={}
        self.tracks={}
        self.motions={}
        self.hits=lru_cache(None)(self.overlap)
        self.build=lru_cache(None)(self.path)
        self.stats=Counter()
        self.paths={(i,j):(tuple(map(tuple,p)),tuple(r)) for i,row in enumerate(D['jobs']) for j,(p,r) in enumerate(row['moves'])}
        self.stops=tuple(j for j,_ in D['stops'])
        self.labels={}
        for i,job in enumerate(D['jobs']):
            for j,w in enumerate(job['welds']):
                self.labels[i,j]=self.register(i,'W',tuple((tuple(q),g) for q,g in w),j)

    def register(self,i,kind,tr,j):
        k='ABCD'[i]+kind+str(len(self.tracks))
        self.tracks[k]=tr
        self.objects[k]=(i,j)
        return k

    def path(self,i,j,p,r):
        try:traj=motion(p,r)
        except ValueError:return
        ticks=ceil(traj.duration/DT)
        tr=tuple((traj.position(t*DT),0.) for t in range(ticks+1))
        q=np.array(list(samples(traj,.003125))+[a for a,_ in tr])
        if np.any(q<np.array(JOINT_LIMITS)[:,0]-1e-9) or np.any(q>np.array(JOINT_LIMITS)[:,1]+1e-9):return
        if self.mesh.static(i,q):return
        k=self.register(i,'M',tr,j)
        self.motions[k]=traj
        return k

    def leg(self,i,j,stop):
        p,r=self.paths[i,j]
        if stop is None:
            keys=[self.build(i,j,p,r)]
        else:
            keys=[self.build(i,j,p[:stop+1],r[:stop-1]),self.build(i,j,p[stop:],r[stop:])]
        return keys if all(keys) else None

    def sweep(self,k):
        if k not in self.sweeps:
            t=self.tracks[k]
            self.sweeps[k]=Sweep(self.objects[k][0],t if len(t)>1 else t*2)
        return self.sweeps[k]

    def overlap(self,a,b,x,y,n):
        return self.sweep(a).hit(self.sweep(b),x,y,n)

    def schedule(self,stops):
        keys={}
        for i,r in enumerate('ABCD'):
            commands=[]
            for j in range(9):
                idx=i%2+(2 if j==8 else 0)
                leg=self.leg(i,j,stops[idx] if j in (0,8) else None)
                if not leg:return
                commands.extend(leg)
                if j<8:commands.append(self.labels[i,j])
            seq=[]
            for k in commands:
                h=k+'H'
                self.tracks[h]=self.tracks[k][:1]
                self.objects[h]=self.objects[k]
                seq.extend([h,k])
            h=commands[-1]+'end'
            self.tracks[h]=self.tracks[commands[-1]][-1:]
            self.objects[h]=(i,8)
            keys[r]=seq+[h]
        self.stats['schedules']+=1
        return evaluate(range(4),self.tracks,self.hits,self.width,self.stats,command_keys=keys)

    def optimize(self):
        base=self.schedule(self.stops)
        if not base or base[0]!=901:raise RuntimeError('Before schedule mismatch')
        execute(base[2],base[3])
        best=base
        self.report('Before verified · 18.02 s')
        while True:
            chosen=None
            for i in (0,1):
                for j in range(9):
                    path,rad=self.paths[i,j]
                    for removed,p,r in shortcuts(path,rad):
                        self.stats['shortcuts']+=1
                        if self.stats['shortcuts']%20==0:self.report('Checking shortcut '+str(self.stats['shortcuts']))
                        if not all(self.build(u,j,p,r) for u in (i,i+2)):continue
                        self.stats['static_pass']+=1
                        for u in (i,i+2):self.paths[u,j]=(p,r)
                        idx=i+(2 if j==8 else 0)
                        choices=[None,*range(1,len(p)-1)] if j in (0,8) else [self.stops[idx]]
                        for stop in choices:
                            stops=list(self.stops)
                            stops[idx]=stop
                            plan=self.schedule(stops)
                            if plan and plan[0]<=best[0] and (not chosen or plan[0]<chosen[0][0]):
                                chosen=plan,i,j,p,r,tuple(stops)
                        for u in (i,i+2):self.paths[u,j]=(path,rad)
            if not chosen:break
            best,i,j,p,r,self.stops=chosen
            for u in (i,i+2):self.paths[u,j]=(p,r)
            self.report('Accepted · %.2f s'%(best[0]*DT))
        self.report('Optimizing traffic')
        pools=[]
        for j in (0,8):
            for i in (0,1):
                pools.append([None,*range(1,len(self.paths[i,j][0])-1)])
        for stops in product(*pools):
            candidate=self.schedule(stops)
            if candidate and candidate[0]<best[0]:
                best,self.stops=candidate,stops
        self.report('Verifying DEVS and 5 ms mesh samples')
        execute(best[2],best[3])
        return self.result(best)

    def result(self,best):
        ticks,_,cmds,trace=best
        out=[]
        fleet=[]
        for i,(r,commands) in enumerate(cmds.items()):
            job=D['jobs'][i]
            events=[]
            tracks=[]
            dense=[]
            routes=[[] for _ in job["moves"]]
            times=Counter()
            for robot,num,a,b,deps in trace:
                if robot!=r:continue
                k=commands[num].label
                j=self.objects[k][1]
                tr=self.tracks[k]
                if len(tracks)<a:
                    events.append([len(tracks),a,'Wait'])
                    times['wait']+=a-len(tracks)
                    dense.extend([tr[0]]*(4*(a-len(tracks))))
                    tracks.extend([tr[0]]*(a-len(tracks)))
                assert len(tracks)==a
                tracks.extend(tr[:-1])
                if k in self.motions:
                    status='Move' if j!=len(routes)-1 else 'Return'
                    times['move']+=b-a
                    traj=self.motions[k]
                    dense.extend((traj.position(m*.005),0.) for m in range((b-a)*4))
                    sw=self.sweep(k)
                    tcp=sw.p[:,6,3]+D['tcp']*sw.p[:,6,0]
                    for x,y in pairwise([ceil(t/DT) for t in traj.times]):
                        slab=sw.bounds[x:y]
                        bounds=np.stack((slab[...,0].min(0),slab[...,1].max(0)),axis=-1)
                        routes[j].append([a+x,a+y,np.round(tcp[x:y+1],5).flatten().tolist(),
                                          np.rint(edges(bounds)*10000).astype(int).flatten().tolist()])
                else:
                    status=job['points'][j]
                    times['weld']+=b-a
                    # Saved weld profiles have 20 ms knots. Sample them as in the reference mesh check.
                    for (q,g),(u,h) in pairwise(tr):
                        for t in (0,.25,.5,.75):
                            dense.append((tuple(x+t*(y-x) for x,y in zip(q,u)),g+t*(h-g)))
                events.append([a,b,status])
            tracks.append(tr[-1])
            dense.extend([tr[-1]]*(4*ticks+1-len(dense)))
            fleet.append(fk(i,*zip(*dense)))
            p=fk(i,*zip(*tracks))
            p[:,7:,:3]*=half[None,7:,:,None]*2
            frames=np.zeros((*p.shape[:3],4))
            frames[:,:,:,:3]=p
            frames[:,:,3,3]=1
            out.append(dict(name='R'+str(i+1),frames=frames.reshape(len(p),L,16).round(7).tolist(),
                 events=events,routes=routes,points=[[int(x[1:]),D['points'][int(x[1:])-1][::2]] for x in job['points']],
                 times=[times['move'],times['weld'],times['wait'],len(p)-1]))
        failure=self.mesh.fleet(fleet)
        if failure:raise RuntimeError('Mesh collision '+str(failure))
        return dict(robots=out,ticks=ticks,via=sum(len(p)-2 for p,r in self.paths.values()),dt=DT,
                    stats=dict(self.stats),samples=4*ticks+1,stops=self.stops,trace=trace)

if __name__=='__main__':
    start=perf_counter()
    result=Solver().optimize()
    print(result['ticks'],result['via'],result['stats'],perf_counter()-start)

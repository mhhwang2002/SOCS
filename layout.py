"""Bounded CPU search on the square 32-weld cell. Called under the worker lock."""
from math import dist
from itertools import pairwise
from pathlib import Path
import gzip,json,gc
from time import monotonic
import numpy as np
from engine import Solver, motion, D, Mesh, execute, evaluate, JOINT_LIMITS
from geometry import fk

class LayoutError(ValueError):pass
class SearchBudget(Exception):pass

def validate(b):
    slots=b['slots']
    if type(slots)!=list or not 1<=len(slots)<=4 or any(type(s)!=int or s not in range(4) for s in slots):raise ValueError()
    if len(slots)==1 and slots!=[0] or len(slots)==2 and slots not in ([0,0],[1,1],[0,1]):raise ValueError()
    if any(b[k] not in ('Fixed','Optimize') for k in ('assignment','sequence')):raise ValueError()
    rows=b['rows']
    if type(rows)!=list or len(rows)!=len(slots) or not all(type(r)==list for r in rows):raise ValueError()
    ids=sum(rows,[])
    if not all(type(k)==int for k in ids) or sorted(ids)!=list(range(1,33)):raise ValueError()
    if b['assignment']=='Fixed' and not all(rows):raise ValueError()

def setup(slots):
    fixtures=[x for x in D['fixtures'] if not x[0].endswith(' mount')]
    bases,axes,keys=[],[],[]
    for i,s in enumerate(slots):
        n=slots.count(s)-1-2*slots[:i].count(s)
        c,t=[(1,0),(-1,0),(0,1),(0,-1)][s]
        a=np.array([[0,1,0],[-c,0,t],[t,0,c]])
        raised=slots in ([0,0],[1,1])
        base=np.array([0,-.45,.95])-(.45 if raised else .69)*a[2]-.32*n*a[1]
        fixtures.append(('ABCD'[i]+' mount',base-.075*a[2],[.075,.12,.12] if t else [.12,.12,.075]))
        bases.append(base.tolist())
        axes.append(a)
        keys.append((str(4*n if raised else n),[0,16,8,24][s]))
    D.update(bases=bases,axes=axes,fixtures=fixtures,jobs=[],stops=[])
    return keys

def tour(row,xyz,base):
    def length(r):return sum(dist(a,b) for a,b in pairwise([base]+[xyz[k] for k in r]+[base]))
    best=list(row)
    for start in row:
        r=[start]
        while len(r)<len(row):
            r.append(min((k for k in row if k not in r),key=lambda k:dist(xyz[r[-1]],xyz[k])))
        for _ in range(3):
            for a in range(len(r)):
                for b in range(a+2,len(r)+1):
                    alt=r[:a]+r[a:b][::-1]+r[b:]
                    if length(alt)<length(r)-1e-8:r=alt
        if length(r)<length(best)-1e-8:best=r
    return best

def assign(body,options):
    xyz=dict(enumerate(D['points'],1))
    rows=body['rows']
    order=sum(rows,[])
    if body['assignment']=='Optimize':
        rows=[[] for _ in options]
        for k in sorted(order,key=lambda k:sum(k in o for o in options)):
            possible=[i for i,o in enumerate(options) if k in o]
            i=min(possible,key=lambda i:len(rows[i])*.18+dist(D['bases'][i],xyz[k]))
            rows[i].append(k)
        # Balance workloads and exchange reachable welds to reduce travel.
        def cost(i,k):return dist(D['bases'][i],xyz[k])
        for _ in range(64):
            choices=[]
            for i,r in enumerate(rows):
                for j,s in enumerate(rows):
                    if i==j:continue
                    for a in r:
                        if a not in options[j]:continue
                        gain=cost(i,a)-cost(j,a)
                        if len(r)>len(s)+1:choices.append((1+gain,i,j,a,0))
                        for b in s:
                            if b in options[i]:choices.append((gain+cost(j,b)-cost(i,b),i,j,a,b))
            if not choices or max(choices)[0]<1e-8:break
            _,i,j,a,b=max(choices)
            rows[i].remove(a);rows[j].append(a)
            if b:rows[j].remove(b);rows[i].append(b)
        nearest=[[] for _ in options]
        for k in order:
            nearest[min((i for i,o in enumerate(options) if k in o),key=lambda i:cost(i,k))].append(k)
        if max(map(len,nearest))<=max(map(len,rows)) and all(nearest):rows=nearest
        for r in rows:r.sort(key=order.index)
    for i,r in enumerate(rows):
        missing=[k for k in r if k not in options[i]]
        if missing:raise LayoutError(f'R{i+1} has no valid posture for {missing}. Change assignment or mount.')
        if not r:raise LayoutError(f'R{i+1} has no assigned welds. Change mounts.')
    if body['sequence']=='Optimize':
        rows=[tour(r,xyz,base) for r,base in zip(rows,D['bases'])]
        for i,r in enumerate(rows):
            if len(r)>1 and ((r[1]-r[0])%32<16)==(len(rows)==4):
                r.reverse()
    return rows

def detour(mesh,i,a,b):
    # Bidirectional tree edges use the actual MoveJ profiles. Final blends
    # always go through Solver.build at full resolution.
    from engine import samples
    rng=np.random.default_rng(218)
    limits=np.array(JOINT_LIMITS)
    def clear(u,v):
        if dist(u,v)<1e-7:return True
        tr=motion([u,v],())
        return not mesh.static(i,np.array(list(samples(tr,.04))))
    trees=[[[a]],[[b]]]
    for it in range(600):
        left,right=trees[::1 if it%2==0 else -1]
        target=np.clip(rng.uniform(0,1)*(np.array(b)-a)+a+rng.normal(0,.52,6),*limits.T)
        branch=min(left,key=lambda x:dist(x[-1],target))
        for _ in range(12):
            u=branch[-1]
            step=min(1,.24/max(dist(u,target),1e-8))
            v=tuple(u+(target-u)*step)
            if not clear(u,v):break
            branch=branch+[v]
            left.append(branch)
            other=min(right,key=lambda x:dist(x[-1],v))
            if clear(v,other[-1]):
                full=branch+other[::-1]
                if it%2:full.reverse()
                p=[full[0]]
                j=0
                while j<len(full)-1:
                    j=next(h for h in range(len(full)-1,j,-1) if h==j+1 or clear(p[-1],full[h]))
                    p.append(full[j])
                return tuple(p)
            if step==1:break

def q(v):return tuple(v[0][0][0])
def select(row,opts,home):
    # Shortest layered path with cumulative absolute joint travel (W1).
    def cost(a,b):return sum(abs(x-y) for x,y in zip(a,b))
    states=[(0,home,[])]
    for k in row:
        new=[]
        for v in opts[k]:
            u=q(v)
            score,prior,path=min(states,key=lambda x:x[0]+cost(x[1],u))
            new.append((score+cost(prior,u),u,path+[v]))
        states=new
    return min(states,key=lambda x:x[0]+cost(x[1],home))[2]

def solve(body,report):
    original=D.copy()
    try:return run(body,report)
    finally:D.clear();D.update(original)

DEFAULT_HOME=(0.,-1.7,-1.2,0.,.7,0.)

def delayed_group(plan):
    # Include the robot whose completion signal released each delayed robot.
    waiting={'ABCD'[i] for i,r in enumerate(plan['robots'])
             if r['times'][2]>=max(100,.2*plan['ticks'])}
    group=set(waiting)
    for name,_,_,_,deps in plan['trace']:
        if name in waiting:group.update(r for r,_ in deps)
    return sorted('ABCD'.index(r) for r in group)

def run(body,report):
    started=monotonic()
    keys=setup(body['slots'])
    catalog=json.loads(gzip.decompress(Path(__file__).with_name('catalog.gz').read_bytes()))
    mesh=Mesh()
    options=[]
    for i,(n,shift) in enumerate(keys):
        report(f'R{i+1} · Checking weld reach and gun clearance')
        arm={}
        for local,vs in catalog[n].items():
            k=(int(local)+shift-1)%32+1
            if body['assignment']=='Fixed' and k not in body['rows'][i]:continue
            sheet='sheet '+['top','right','bottom','left'][(k-1)//8]
            for v in sorted(vs,key=lambda x:-len(x[1])):
                tr,escape=v
                joints,g=zip(*tr)
                if mesh.static(i,joints,g,sheet):continue
                if mesh.static(i,[joints[0]]):continue
                arm.setdefault(k,[]).append(v)
                if len(arm[k])>=6:break
        options.append(arm)
    missing=sorted(set(range(1,33)).difference(*options))
    if missing:raise LayoutError(f'No valid weld posture for points {missing} with these settings. Try other mounts or automatic assignment.')
    rows=assign(body,options)
    homes=[DEFAULT_HOME]*len(rows)
    best=attempt(body,report,mesh,options,rows,homes)
    initial=best['ticks']
    group=delayed_group(best)
    trials=[]
    if group:
        def progress(message):
            if monotonic()-started>720:raise SearchBudget()
            report(message)
        report(f'Initial schedule {initial*.02:.2f} s · High wait · Searching Home and paths')
        # Two mirrored shoulder directions in each robot's local base frame.
        for yaw in (1.5,-1.5):
            if monotonic()-started>540:break
            gc.collect()
            candidate=homes.copy()
            for i in group:candidate[i]=(yaw,.5,.6,0.,.7,0.)
            trial=dict(yaw=yaw)
            trials.append(trial)
            report(f'Home trial {len(trials)} · Replanning moves and traffic')
            if mesh.fleet([fk(i,[h],0.) for i,h in enumerate(candidate)]) or any(
                    mesh.static(i,[candidate[i]]) for i in group):
                trial['reason']='Home interference'
                continue
            try:
                result=attempt(body,progress,mesh,options,rows,candidate)
            except SearchBudget:
                trial['reason']='Search budget exhausted'
                break
            except LayoutError as exc:
                trial['reason']=str(exc)
                report('Home trial rejected · Keeping verified schedule')
                continue
            except RuntimeError as exc:
                if not str(exc).startswith('Mesh collision'):raise
                trial['reason']=str(exc)
                continue
            trial['ticks']=result['ticks']
            report(f"Home trial {len(trials)} verified · {result['ticks']*.02:.2f} s")
            if result['ticks']<best['ticks']:best=result
            del result
    best['home_search']=dict(initial=initial,robots=[i+1 for i in group],trials=trials)
    return best

def attempt(body,report,mesh,options,rows,home_poses):
    D['jobs']=[]
    solver=Solver(report,body['width'],mesh)
    commands={}
    def path(i,a,b):
        start,end=q(a),q(b)
        for left,right in [(0,0),(1,1),(2,2),(1,2),(2,1)]:
            p=(start,*map(tuple,a[1][:left]),*map(tuple,reversed(b[1][:right])),end)
            for rad in ([15,0] if len(p)>2 else [0]):
                r=(rad,)*(len(p)-2)
                solver.stats['paths']+=1
                key=solver.build(i,0,p,r)
                if key:return key,p,r
        p=detour(mesh,i,start,end)
        if p:
            for rad in (10,5,0):
                r=(rad,)*(len(p)-2)
                solver.stats['paths']+=1
                key=solver.build(i,0,p,r)
                if key:return key,p,r
    for i,row in enumerate(rows):
        homes=home_poses[i]
        report(f'R{i+1} · Selecting postures and planning {len(row)+1} moves')
        home=([ (homes,0.) ],[])
        selected=select(row,options[i],homes)
        site=[home]+selected+[home]
        moves=[]
        seq=[]
        def add(key):
            hold=key+'H'
            solver.tracks[hold]=solver.tracks[key][:1]
            solver.objects[hold]=solver.objects[key]
            seq.extend([hold,key])
        for j in range(len(site)-1):
            a,b=site[j:j+2]
            if j%4==0:report(f'R{i+1} · Path {j+1} of {len(row)+1}')
            result=path(i,a,b)
            if not result and j<len(row):
                for alt in options[i][row[j]]:
                    if alt is b:continue
                    result=path(i,a,alt)
                    if result:
                        site[j+1]=b=alt
                        break
            if not result:raise LayoutError(f'R{i+1} · No safe path found from {(["Home"]+row)[j]} to {(row+["Home"])[j]} within search budget.')
            key,p,r=result
            solver.objects[key]=(i,j)
            solver.paths[i,j]=(p,r)
            moves.append((p,r))
            add(key)
            if j<len(row):add(solver.register(i,'W',tuple((tuple(u),g) for u,g in b[0]),j))
        solver.tracks[key+'end']=solver.tracks[key][-1:]
        solver.objects[key+'end']=(i,j)
        commands['ABCD'[i]]=seq+[key+'end']
        D['jobs'].append(dict(moves=moves,points=[f'W{k:02d}' for k in row]))
    report('Beam search · Optimizing traffic')
    plan=evaluate(range(len(rows)),solver.tracks,solver.hits,body['width'],solver.stats,command_keys=commands)
    if not plan:raise LayoutError('No feasible traffic schedule found. Try another order or mount.')
    report('Verifying DEVS and 5 ms meshes')
    execute(plan[2],plan[3])
    if plan[0]>6200:raise LayoutError('Schedule exceeds the replay memory budget. Try Optimize sequence.')
    solver.hits.cache_clear()
    solver.sweeps.clear()
    result=solver.result(plan)
    result.update(homes=home_poses,bases=D['bases'],slots=body['slots'],rows=rows,variants=sum(len(o[k]) for o,r in zip(options,rows) for k in r))
    return result

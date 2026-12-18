"""Render the fixed ABB pose-1 interlock comparison with ModernGL, Pillow and imageio-ffmpeg."""
import json
import sys
from functools import lru_cache
from pathlib import Path
import numpy as np
import moderngl as gl
from PIL import Image, ImageDraw, ImageFont
from socs.robots.mobile.motion import StraightProfile
from .untimed_abb_layouts import make_layout, LAYOUTS
from .benchmark_untimed_abb_paths import stage_profile

root = Path(__file__).parent
row = json.loads((root/'abb_yield_progress_results.json').read_text())['candidates'][0]
limits = row['b_limit_by_a']
gate, cap = limits.index(100)/100, limits[0]/100
assert limits == [85]*57+[100]*44
scene, model, start, goal, _ = make_layout(LAYOUTS[-1])
park = np.array(row['a_park_rad'])
base = stage_profile(start, goal)

def motion(length, factor=1):
    acc = base.acceleration*factor
    return StraightProfile(length, acc, acc, base.speed)

a1, a2 = motion(.45), motion(.55)
b1, b2, full = [motion(x,.55) for x in (cap,1-cap,1)]
back = stage_profile((*park,*goal[6:]),goal)
restart = a1.duration+.85
release = restart+a2.time_at_distance(gate-.45)
early = base.time_at_distance(gate)
assert early < b1.brake_start and release > b1.duration
ends = [max(restart+a2.duration,release+b2.duration),full.duration]

def state(side,t):
    if side:
        a, b, speed = base.distance_at(t), full.distance_at(t), full.velocity_at(t)
    else:
        a = a1.distance_at(t)+a2.distance_at(t-restart)
        b = b1.distance_at(t)+b2.distance_at(t-release)
        speed = b1.velocity_at(t)+b2.velocity_at(t-release)
    r = back.distance_at(t-ends[side])
    qa = start[:6]+a*(park-start[:6])+r*(goal[:6]-park)
    qb = np.array(start[6:])+b*(np.array(goal[6:])-start[6:])
    return np.r_[qa,qb],a,b,speed*100,r

W,H=800,500
ctx=gl.create_standalone_context()
fb=ctx.simple_framebuffer((W*2,H*2))
fb.use()
ctx.enable(gl.DEPTH_TEST)
prog=ctx.program(vertex_shader="""#version 330
in vec3 p; in vec3 n; uniform mat3 R; uniform vec3 T;
out vec3 N; out vec3 pos;
void main(){
 pos=R*p+T; N=R*n;
 vec3 q=pos-vec3(0,0,.235);
 gl_Position=vec4(q.x/1.01,(.76*q.y+.65*q.z)/.631,(.65*q.y-.76*q.z)/3.,1.);
}""",fragment_shader="""#version 330
in vec3 N; in vec3 pos; uniform vec3 tint; out vec4 col;
void main(){
 if(tint.r<0.){
 vec2 grid=abs(fract(pos.xy*10.+.5)-.5)/fwidth(pos.xy*10.);
 float shade=.13*exp(-10.*dot(pos.xy,pos.xy));
 shade+=.34*exp(-30.*dot(vec2(abs(pos.x)-.35,pos.y),vec2(abs(pos.x)-.35,pos.y)));
 col=vec4(vec3(.921,.94,.954)-shade-.056*(1.-smoothstep(0.,1.3,min(grid.x,grid.y))),1.);
 }else{
 vec3 v=normalize(vec3(0,-.65,.76)), l=normalize(vec3(-.5,-.45,1));
 vec3 u=normalize(N); if(dot(u,v)<0.)u=-u;
 float s=pow(max(dot(u,normalize(v+l)),0.),28.);
 col=vec4(tint*(.52+.5*max(0.,dot(u,l))+.12*u.z)+.32*s+.12*pow(1.-dot(u,v),3.),1.);
 }
}""")

def mesh(tri):
    tri=np.array(tri).reshape(-1,3,3)
    norm=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
    norm/=np.maximum(np.linalg.norm(norm,axis=1,keepdims=True),1e-12)
    buf=ctx.buffer(np.c_[tri.reshape(-1,3),np.repeat(norm,3,axis=0)].astype('f4'))
    return ctx.simple_vertex_array(prog,buf,'p','n')

floor=mesh([[-2,-2,-.002],[2,-2,-.002],[2,2,-.002],[-2,-2,-.002],[2,2,-.002],[-2,2,-.002]])
links=[(model.indices[l['id']],mesh(l['triangles']),i,j) for i,robot in enumerate(scene['robots']) for j,l in enumerate(robot['links'])]
def render(q):
    fb.clear(depth=1)
    rot,orig=model.world_frames([q])
    def draw(obj,r,t,c):
        prog['R'].write(r.T.astype('f4').tobytes())
        prog['T'].value=tuple(t)
        prog['tint'].value=c
        obj.render()
    draw(floor,np.eye(3),(0,0,0),(-1,0,0))
    for idx,obj,i,j in links:
        draw(obj,rot[0,idx],orig[0,idx],(.2,.25,.31) if j in (0,6) else [(1,.45,.11),(.06,.54,.78)][i])
    return Image.frombytes('RGB',fb.size,fb.read(components=3)).transpose(Image.Transpose.FLIP_TOP_BOTTOM).resize((W,H),Image.Resampling.LANCZOS)

@lru_cache(None)
def font(size):
    return ImageFont.truetype('C:/Windows/Fonts/malgunbd.ttf',size)
ink='#172b40'
orange='#c75110'
blue='#006d99'
green='#00765c'
def frame(t):
    im=Image.new('RGB',(1600,960),'#f9fbfc')
    d=ImageDraw.Draw(im)
    def text(x,y,s,size=23,color=ink):
        d.text((x,y),s,fill=color,font=font(size),anchor='lm')
    d.rectangle((0,0,1600,80),fill=ink)
    text(32,38,'ABB IRB 120     /     A가 57%를 넘으면 B의 통과 한계가 85%에서 100%로 확장',29,'white')
    text(1300,39,f'{t:04.2f} s    |    0.25×',26,'white')
    for side in range(2):
        x=800*side
        q,a,b,v,r=state(side,t)
        opened=t>=(early if side else release)
        text(x+32,119,['01    A 중간 정지   ·   B 제동 후 대기','02    A 연속 이탈   ·   B 연속 통과'][side],29)
        im.paste(render(q),(x,155))
        text(x+28,185,'A   양보',23,orange)
        text(x+650,185,'B   통과',23,blue)
        def bar(y,label,p,threshold,color):
            text(x+32,y,label,22,color)
            u=x+145
            d.rounded_rectangle((u,y-8,u+530,y+8),8,fill='#dce4ea')
            if p>.001:
                d.rectangle((u,y-8,u+round(530*p),y+8),fill=color)
            k=u+round(530*threshold)
            d.line((k,y-14,k,y+14),fill=ink,width=3)
            text(x+691,y,f'{p*100:.0f}%',21)
        bar(688,'A 이탈',a,gate,orange)
        bar(741,'B 통과',b,1 if opened else cap,blue)
        text(x+32,800,'B 허용   '+('100%' if opened else '85%'),23,green if opened else ink)
        text(x+270,800,f'B  1축 속력   {v:5.1f} °/s',23,blue)
        if r>=1: status='두 로봇 완료'
        elif t>=ends[side]: status='B 통과 완료  ·  A 복귀 중'
        elif side: status='B 종점 감속' if t>=full.brake_start else ('통과 허가 확장  ·  B 계속 가속' if opened else 'A 이탈  ·  B 가속')
        elif opened: status='통과 허가 확장  ·  B 재출발' if t<release+b2.brake_start else 'B 종점 감속'
        elif t>=b1.duration: status='B 85% 대기  ·  '+('A 이탈 재개' if t>=restart else 'A 45% 정지')
        elif t>=b1.brake_start: status='B 85% 한계 제동  ·  '+('A 45% 정지' if t>=a1.duration else 'A 정지 준비')
        else: status='A 정지 준비  ·  B 가속'
        d.rounded_rectangle((x+24,839,x+776,938),14,fill='#e3f3ed' if opened else '#f9eddf')
        text(x+44,886,status,25,green if opened else '#8d410e')
        if r>=1: text(x+590,886,f'{ends[side]+back.duration:.3f} s',27,green)
    d.line((799,80,799,960),fill='#bfccd5',width=2)
    return im

if __name__=='__main__':
    print(early,b1.brake_start,release,ends,back.duration)
    if '--preview' in sys.argv:
        frame(.95).resize((960,576)).save(root/'abb_yield_preview.png')
    else:
        import imageio_ffmpeg as ff
        from socs.collision_probe import CudaCollisionProbe
        probe=CudaCollisionProbe(scene,kinematics=model)
        for side in range(2):
            qs=[state(side,t)[0] for t in np.arange(0,3.501,.001)]
            if any(probe.check_joint_batch(qs)):
                raise ValueError('Mesh intersection')
        writer=ff.write_frames(str(root/'abb_yield_comparison.mp4'),(1600,960),fps=30,codec='libx264',quality=8,output_params=['-movflags','+faststart'])
        writer.send(None)
        for i in range(450):
            writer.send(frame(min(i/120,3.4)).tobytes())
        writer.close()

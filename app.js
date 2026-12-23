import {plan} from './planner.js'
let draft=[],points={},showLabels=true,wireframe=false
function apply(){
 const auto=$('assign').value==='Optimize'
 const order=$('sequence').value==='Optimize'
 const inputs=[...document.querySelectorAll('#rows input')]
 try{
  draft=plan(placements(),points,inputs.map(e=>e.value),auto,order)
  draft.forEach((r,i)=>inputs[i].value=r.points.join(', '))
  $('result').textContent=draft.map((r,i)=>'R'+(i+1)+' · '+r.points.length+' welds · '+r.distance_m.toFixed(2)+' m').join('   /   ')
  paint()
  return true
 }catch(e){$('result').textContent=e.message;return false}
}
const $=id=>document.getElementById(id)
const colors=[[.97,.48,.13],[.12,.64,.96],[.14,.78,.55],[.76,.5,.94]]
const names=['Before','After · saved'], sides=['Floor','Ceiling','Left','Right']
let tick=0,playing=false,edit=false,focus=-1,plans,cell,renderers=[],slots=[1,1,0,0]
let angle,elevation,zoom,dx,dy
function reset(a=-1.06,e=.26){angle=a;elevation=e;zoom=1;dx=dy=0;paint()}
function placements(){
 return slots.map((s,i)=>{
  const n=slots.filter(x=>x===s).length,k=slots.slice(0,i).filter(x=>x===s).length
  const offset=(k-(n-1)/2)*.64*(s===0||s===3?-1:1)
  return {robot:'R'+(i+1),side:sides[s],base_m:[s<2?offset:s===2?-.69:.69,-.45,s<2?(s===0?.26:1.64):.95+offset],rotation_y_rad:[0,Math.PI,Math.PI/2,-Math.PI/2][s]}
 })
}
function renderer(canvas,replay){
 const gl=canvas.getContext('webgl2',{antialias:true})
 if(!gl)throw Error('WebGL 2 is required. Check your browser graphics acceleration.')
  const shader = (kind, source) => {
    const shader = gl.createShader(kind);
    gl.shaderSource(shader, source);
    gl.compileShader(shader);
    if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(shader));
    return shader;
  };
  const program = gl.createProgram();
  gl.attachShader(program, shader(gl.VERTEX_SHADER, `#version 300 es
    layout(location=0) in vec3 aPosition;
    layout(location=1) in vec3 aNormal;
    uniform mat4 uModel;
    uniform vec3 uRight, uUp, uEye, uTarget;
    uniform vec2 uScale; uniform float uPerspective;
    out vec3 normal;
    void main() {
      vec3 q = (uModel * vec4(aPosition, 1.0)).xyz - uTarget;
      normal = mat3(uModel) * aNormal;
      gl_Position = vec4(dot(q,uRight)*uScale.x, dot(q,uUp)*uScale.y, -dot(q,uEye)*.4, 1.0-dot(q,uEye)*uPerspective);
    }`));
  gl.attachShader(program, shader(gl.FRAGMENT_SHADER, `#version 300 es
    precision highp float;
    uniform vec3 uColor, uEye; uniform float alpha;
    in vec3 normal;
    out vec4 outColor;
    void main() {
      vec3 n = normalize(normal), light = normalize(vec3(-.4,-.65,.75));
      float diffuse = max(dot(light,n),0.0);
      float sheen = pow(max(dot(n,normalize(light+uEye)),0.0),24.0);
      outColor = vec4(alpha<1.?uColor:uColor*(.62+.38*diffuse)+.12*sheen,alpha);
    }`));
  gl.linkProgram(program);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program));
  gl.useProgram(program);
  const uniforms = Object.fromEntries(['Perspective','alpha','Model','Right','Up','Eye','Target','Scale','Color']
    .map(name => [name, gl.getUniformLocation(program, name==="alpha"?name:"u"+name)]));
  const subtract = (a,b) => a.map((v,i) => v-b[i]);
  const cross = ([x,y,z],[u,v,w]) => [y*w-z*v,z*u-x*w,x*v-y*u];
  const unit = v => v.map(x => x/(Math.hypot(...v)||1));
  function mesh(vertices, indices) {
    const normals = new Float32Array(vertices.length);
    const point = i => vertices.slice(3*i,3*i+3);
    for (let i=0; i<indices.length; i+=3) {
      const face = indices.slice(i,i+3), [a,b,c] = face.map(point);
      const normal = unit(cross(subtract(b,a), subtract(c,a)));
      for (const v of face) for (let k=0;k<3;k++) normals[3*v+k] += normal[k];
    }
    const vao = gl.createVertexArray();
    gl.bindVertexArray(vao);
    for (const [index,values] of [vertices,normals].entries()) {
      gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(values), gl.STATIC_DRAW);
      gl.enableVertexAttribArray(index);
      gl.vertexAttribPointer(index,3,gl.FLOAT,false,0,0);
    }
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gl.createBuffer());
    const segments=[]
    for(let i=0;i<indices.length;i+=3){
      const [a,b,c]=indices.slice(i,i+3)
      segments.push(a,b,b,c,c,a)
    }
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER,new Uint16Array(indices.concat(segments)),gl.STATIC_DRAW);
    return {vao, count:indices.length};
  }
  const robotMeshes = replay.meshes.map(([v,f])=>mesh(v.map(x=>x/125),f));
  const cube = (() => {
    const points = [], faces = [];
    for (let axis=0;axis<3;axis++) for (const sign of [-1,1]) {
      const index = points.length/3;
      for (const [x,y] of [[-.5,-.5],[.5,-.5],[.5,.5],[-.5,.5]]) {
        const p = [0,0,0]; p[axis]=sign*.5; p[(axis+1)%3]=x; p[(axis+2)%3]=y;
        points.push(...p);
      }
      faces.push(...(sign>0?[0,1,2,0,2,3]:[0,2,1,0,3,2]).map(i=>i+index));
    }
    return mesh(points,faces);
  })();

 const unitMatrix=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]
 const cache=new WeakMap()
 function draw(shape,m,c){
  gl.uniform1f(uniforms.alpha,1)
  gl.uniformMatrix4fv(uniforms.Model,false,m)
  gl.uniform3fv(uniforms.Color,c)
  gl.bindVertexArray(shape.vao)
  gl.drawElements(wireframe?gl.LINES:gl.TRIANGLES,wireframe?shape.count*2:shape.count,gl.UNSIGNED_SHORT,wireframe?shape.count*2:0)
 }
 function line(x,c,wire){
  if(!cache.has(x)){
   const vao=gl.createVertexArray()
   gl.bindVertexArray(vao)
   gl.bindBuffer(gl.ARRAY_BUFFER,gl.createBuffer())
   gl.bufferData(gl.ARRAY_BUFFER,Float32Array.from(x,v=>wire?v/10000:v),gl.STATIC_DRAW)
   gl.enableVertexAttribArray(0);gl.vertexAttribPointer(0,3,gl.FLOAT,false,0,0)
   cache.set(x,vao)
  }
  gl.bindVertexArray(cache.get(x));gl.vertexAttrib3f(1,0,0,1)
  gl.uniform1f(uniforms.alpha,wire?.32:.99)
  gl.uniformMatrix4fv(uniforms.Model,false,unitMatrix);gl.uniform3fv(uniforms.Color,c)
  gl.drawArrays(wire?gl.LINES:gl.LINE_STRIP,0,x.length/3)
 }
 let drag
 canvas.oncontextmenu=e=>e.preventDefault()
 canvas.onpointerdown=e=>{canvas.setPointerCapture(e.pointerId);drag=e}
 canvas.onpointerup=canvas.onpointercancel=()=>drag=null
 canvas.onpointermove=e=>{
  if(!drag)return
  const x=e.clientX-drag.clientX,y=e.clientY-drag.clientY
  if(drag.button===2||e.pointerType==='touch'){angle-=x*.01;elevation=Math.max(-1.57,Math.min(1.57,elevation+y*.01))}
  else{dx+=2*x/canvas.clientWidth;dy-=2*y/canvas.clientHeight}
  drag=e;paint()
 }
 canvas.onwheel=e=>{e.preventDefault();zoom=Math.min(5,Math.max(.35,zoom*Math.exp(-e.deltaY*.001)));paint()}
 return plan=>{
  const ratio=Math.min(devicePixelRatio,2),w=Math.round(canvas.clientWidth*ratio),h=Math.round(canvas.clientHeight*ratio)
  if(!w||!h)return
  if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h}
  gl.viewport(0,0,w,h);gl.enable(gl.DEPTH_TEST);gl.clearColor(.065,.115,.18,1)
  gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT)
  const eye=[Math.cos(angle)*Math.cos(elevation),Math.sin(angle)*Math.cos(elevation),Math.sin(elevation)]
  const right=[-Math.sin(angle),Math.cos(angle),0],up=cross(eye,right)
  const sy=zoom*Math.min(.96,1.1*w/h)*(edit?.65:1),sx=sy*h/w
  const target=[0,-.26,.95].map((v,i)=>v-right[i]*dx/sx-up[i]*dy/sy)
  for(const [k,v] of Object.entries({Right:right,Up:up,Eye:eye,Target:target}))gl.uniform3fv(uniforms[k],v)
  gl.uniform2f(uniforms.Scale,sx,sy)
  const perspective=$('view-mode').value==='perspective'?.29:0
  gl.uniform1f(uniforms.Perspective,perspective)
  const labels=[]
  function tag(p,s){
   const dot=v=>subtract(p,target).reduce((a,x,i)=>a+x*v[i],0)
   labels.push(`<b style="left:${50+50*sx*dot(right)/(1-perspective*dot(eye))}%;top:${50-50*sy*dot(up)/(1-perspective*dot(eye))}%">${s}</b>`)
  }
  for(const [k,m] of cell.fixtures)if(!edit||!k.endsWith(' mount'))draw(cube,m,[.44,.54,.63])
  const layout=placements()
  plan.robots.forEach((r,i)=>{
   for(const [id,[x,z]] of r.points){
    draw(cube,[.015,0,0,0,0,.008,0,0,0,0,.015,0,x,0,z,1],edit?(colors[draft.findIndex(x=>x.points.includes(id))]||[1,.8,.16]):colors[i])
    if($('numbers').checked)tag([x,-.01,z],id)
   }
   if(edit&&!layout[i])return
   const dest=edit?layout[i].base_m:cell.bases[i]
   const theta=edit?layout[i].rotation_y_rad:0,c=Math.cos(theta),s=Math.sin(theta)
   function relocate(m){
    if(!edit)return m
    const v=m.slice()
    for(let j=0;j<16;j+=4){
     const x=m[j]-(j===12?cell.bases[2][0]:0),z=m[j+2]-(j===12?cell.bases[2][2]:0)
     v[j]=c*x+s*z+(j===12?dest[0]:0);v[j+2]=c*z-s*x+(j===12?dest[2]:0)
    }
    return v
   }
   if(edit)draw(cube,relocate([.24,0,0,0,0,.24,0,0,0,0,.15,0,.32,-.45,.185,1]),[.4,.51,.61])
   const frames=edit?plan.robots[2].frames:r.frames
   frames[edit?0:Math.min(tick,frames.length-1)].forEach((m,k)=>draw(robotMeshes[k]||cube,relocate(m),
     focus>=0&&i!==focus?[.22,.29,.36]:k===0||k===6||k>=7?(k>=12?[.9,.56,.26]:[.27,.36,.46]):colors[i]))
   if(showLabels)tag(dest,r.name)
  })
  canvas.nextElementSibling.innerHTML=labels.join('')
  if(edit){
   draft.forEach((r,i)=>{
    if(r.points.length){
     if(r.coords)line(r.coords,colors[i],false)
     else {r.coords=r.points.flatMap(k=>points[k]);line(r.coords,colors[i],false)}
    }
   })
   return
  }
  gl.enable(gl.BLEND);gl.blendFunc(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA);gl.depthMask(false)
  plan.robots.forEach((r,i)=>{
   if(focus>=0&&focus!==i)return
   const leg=r.routes.find(x=>x[0][0]<=tick&&x.at(-1)[1]>tick)
   if(!leg)return
   for(const [a,b,tcp,wire] of leg){
    if($('full').checked||($('sv').checked&&a<=tick&&tick<b))line(wire,colors[i],true)
    if($('path').checked)line(tcp,[1,.89,.43],false)
   }
  })
  gl.depthMask(true);gl.disable(gl.BLEND)
 }
}

const sec=t=>(t*.02).toFixed(2)
const state=s=>({Move:'Move',Wait:'Wait',Return:'Return',Home:'Home'}[s]||s)
function paint(){
 if(!plans)return
 $('clock').textContent=sec(tick)+' s';$('seek').value=tick
 $('play').textContent=playing?'Ⅱ Pause':'▶ Play'
 document.querySelectorAll('.track i').forEach(x=>x.style.left=tick/9.01+'%')
 $('info').textContent=plans.map((p,i)=>{
  const waiting=p.robots.filter(r=>r.events.some(([a,b,k])=>k==='Wait'&&a<=tick&&tick<b))
  return names[i]+' · '+(tick>=p.ticks?'Complete':waiting.length?waiting.map(r=>r.name).join(', ')+' waiting':sec(p.ticks-tick)+' s remaining')
 }).join('   /   ')
 plans.forEach((p,j)=>{
  if(edit&&j)return
  renderers[j](p)
  $('s'+j).innerHTML=p.robots.map((r,i)=>{
   const e=r.events.find(([a,b])=>a<=tick&&tick<b)
   return `<b style="border-color:rgb(${colors[i].map(x=>x*255)})">${r.name} · ${state(e?.[2]||'Home')}</b>`
  }).join('')
 })
}
let cursor=0,last=0
function seek(t,run=false){
 playing=run&&!edit;cursor=Math.max(0,Math.min(901,t));tick=Math.floor(cursor);last=performance.now();paint()
}
function loop(now){
 if(playing){
  cursor+=Math.max(0,now-last)*Number($('speed').value)/20
  if(cursor>=901){cursor=901;playing=false}
  if(tick!==Math.floor(cursor)){tick=Math.floor(cursor);paint()}
 }
 last=now;requestAnimationFrame(loop)
}
function configure(){
 $('rows').innerHTML=slots.map((_,i)=>{const ids=slots.length===4?plans[0].robots[i].points.map(x=>x[0]):Object.keys(points).filter((_,k)=>Math.floor(k*slots.length/32)===i)
 return `<label>R${i+1} <input value="${ids.join(', ')}"></label>`}).join('')
 $('slots').innerHTML=slots.map((v,i)=>`<label>R${i+1} <select ${slots.length===1?'disabled':''}>${sides.map((s,k)=>`<option value="${k}" ${k===v?'selected':''}>${s}</option>`).join('')}</select></label>`).join('')
 document.querySelectorAll('#slots select').forEach((e,i)=>e.onchange=()=>{slots[i]=+e.value;apply()})
 apply()
}
function mode(v){
 edit=v;document.body.classList.toggle('edit',v);$('setup').hidden=!v
 $('layout').classList.toggle('on',v);$('compare').classList.toggle('on',!v)
 $('h0').style.display=v?'none':'flex'
 for(const key of ['path','sv','full'])$(key).disabled=v
 $('focus').value=focus=-1;seek(tick);$('reset').click()
}
async function load(file){
 const res=await fetch(file+'.gz')
 if(!res.ok)throw Error(file+' '+res.status)
 const data=await res.blob()
 const magic=new Uint8Array(await data.slice(0,2).arrayBuffer())
 return JSON.parse(await (magic[0]===31?new Response(data.stream().pipeThrough(new DecompressionStream('gzip'))):data).text())
}
async function start(){
 ;[cell,...plans]=await Promise.all(['cell','clear100','clear100_reduced'].map(load))
 populate()
 $('run').disabled=false
 $('run').onclick=optimize
 $('play').onclick=()=>seek(tick===901?0:tick,!playing)
 $('restart').onclick=()=>seek(0,true)
 $('back').onclick=()=>seek(tick-1);$('next').onclick=()=>seek(tick+1)
 $('seek').oninput=e=>seek(+e.target.value)
 $('wait').onclick=()=>seek(725);$('return').onclick=()=>seek(865)
 $('reset').onclick=$('view-mode').onchange=()=>{
  const m=$('view-mode').value
  if(m==='top')reset(-Math.PI/2,Math.PI/2)
  else if(m==='front')reset(-Math.PI/2,0)
  else reset()
 }
 $('labels').onclick=()=>{$('labels').setAttribute('aria-pressed',showLabels=!showLabels);paint()}
 $('wire').onclick=()=>{$('wire').setAttribute('aria-pressed',wireframe=!wireframe);paint()}
 $('screen').onclick=()=>document.fullscreenElement?document.exitFullscreen():document.documentElement.requestFullscreen()
 $('apply').onclick=apply
 $('assign').onchange=()=>{if($('assign').value==='Optimize')$('sequence').value='Optimize'}
 $('sequence').onchange=()=>{if($('sequence').value==='Fixed')$('assign').value='Fixed'}
 for(const r of plans[0].robots)for(const [k,[x,z]] of r.points)points[k]=[x,0,z]
 for(const id of ['path','sv','full','numbers'])$(id).onchange=paint
 plans[0].robots.forEach((r,i)=>$('focus').add(new Option(r.name,i)))
 $('focus').onchange=e=>{focus=+e.target.value;paint()}
 $('layout').onclick=()=>mode(true);$('compare').onclick=()=>mode(false)
 $('count').onchange=e=>{slots=[[0],[0,1],[0,1,2],[1,1,0,0]][+e.target.value-1].slice();configure()}
 $('save').onclick=()=>{
  if(!apply())return
  const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([JSON.stringify({preview:true,robots:placements(),assignment:$("assign").value,sequence:$("sequence").value,routes:draft.map(r=>r.points)},null,2)],{type:'application/json'}));a.download='layout.json';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000)
 }
 window.onkeydown=e=>{
  if(e.target.matches('select,input'))return
  const key=e.key.toLowerCase()
  const id={p:'play',r:'restart',i:'iso',t:'top',l:'path',f:'full',v:'sv',arrowleft:'back',arrowright:'next'}[key]
  if(['iso','top'].includes(id)){$('view-mode').value=id;$('reset').click();return}
  if(id&&(!edit||['iso','top'].includes(id)))$(id).click()
  if(['u','d'].includes(key))$('speed').selectedIndex=Math.min(4,Math.max(0,$('speed').selectedIndex+(key==='u'?1:-1)))
 }
 window.onresize=paint;reset();configure();requestAnimationFrame(loop)
}
start().catch(e=>{$('loading').textContent='Playback error · '+e.message;console.error(e)})



function populate(){
 $('charts').replaceChildren()
 $('details').replaceChildren()
 plans.forEach((p,j)=>{
  if(!renderers[j]){
  $('views').insertAdjacentHTML('beforeend',`<div class="card"><h3 id="h${j}">${names[j]} · ${sec(p.ticks)} s <span>${p.via} via points · DEVS verified</span></h3><div class="scene"><canvas id="c${j}"></canvas><div class="labels"></div></div><div class="states" id="s${j}"></div></div>`)
  renderers.push(renderer($('c'+j),cell))
  }else $('h'+j).innerHTML=names[j]+' · '+sec(p.ticks)+' s <span>'+p.via+' via points · DEVS verified</span>'
  const rows=p.robots.map(r=>`<div class="bar">${r.name}<div class="track">${r.events.map(([a,b,s])=>`<em class="${({Move:'move',Wait:'hold',Return:'home'})[s]||'weld'}" title="${state(s)} · ${sec(a)}–${sec(b)} s" data-t="${a}" style="left:${a/9.01}%;width:${(b-a)/9.01}%">${s.startsWith('W0')||/^W\d/.test(s)?s.slice(1):''}</em>`).join('')}<i></i></div>${sec(r.times[3])}</div>`).join('')
  $('charts').insertAdjacentHTML('beforeend',`<div><b>${names[j]} · seconds</b>${rows}</div>`)
  $('details').insertAdjacentHTML('beforeend',`<table><tr><th>${names[j]}</th><th>Move</th><th>Weld</th><th>Wait</th><th>Finish (s)</th><th>Weld sequence</th></tr>${p.robots.map(r=>`<tr><td>${r.name}</td>${r.times.map(t=>`<td>${sec(t)}</td>`).join('')}<td>${r.points.map(x=>x[0]).join(' → ')}</td></tr>`).join('')}</table>`)
 })
 $('loading').hidden=true
 document.querySelectorAll('.track').forEach(el=>el.onclick=e=>seek(+(e.target.dataset.t??Math.round((e.clientX-el.getBoundingClientRect().left)*901/el.clientWidth))))
}

async function optimize(){
 const width=+$('beam').value, startTime=performance.now()
 const elapsed=()=>((performance.now()-startTime)/1000).toFixed(1)
 let message='Connecting to Render · Cold starts may take a minute'
 const update=()=>{$('job').textContent=message+' · '+elapsed()+' s'}
 $('run').disabled=$('beam').disabled=true
 update()
 const timer=setInterval(update,500)
 try{
  const response=await fetch('https://socs-multirobotspots-cpu.onrender.com/optimize',{
   method:'POST',headers:{'Content-Type':'application/json'},
   body:JSON.stringify({fixture:'clear100',width}),signal:AbortSignal.timeout(1020000)
  })
  if(!response.ok)throw Error(response.status===409?'CPU busy. Try again shortly.':'Render HTTP '+response.status)
  const reader=response.body.pipeThrough(new TextDecoderStream()).getReader()
  let pending=''
  while(true){
   const {done,value}=await reader.read()
   if(done)throw Error('Incomplete response. Please retry.')
   pending+=value
   if(!value.includes('\n'))continue
   const lines=pending.split('\n')
   pending=lines.pop()
   for(const line of lines){
    const data=JSON.parse(line)
    if(data.error)throw Error(data.error)
    if(data.progress){message=data.progress;update();continue}
    const bytes=Uint8Array.from(atob(data.result),c=>c.charCodeAt(0))
    const p=await new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))).json()
    const before=plans[0]
    if(!p.samples||p.robots.length!==4||p.ticks>before.ticks)throw Error('Unexpected schedule')
    plans[1]=p
    names[1]='After · Render CPU'
    const delta=before.ticks-p.ticks
    document.querySelector('#summary strong').textContent=delta? '−'+sec(delta)+' s · '+(100*delta/before.ticks).toFixed(2)+'% shorter':'No improvement'
    $('note').textContent=p.stats.shortcuts+' shortcuts tested · '+p.stats.schedules+' schedules evaluated · DEVS verified · No collisions detected in '+p.samples+' mesh samples at 5 ms intervals.'
    populate()
    seek(0)
    $('job').textContent='K = '+width+' · Server computation '+p.elapsed+' s · Total '+elapsed()+' s'
    return
   }
  }
 }catch(e){$('job').textContent='Run failed · '+e.message}
 finally{clearInterval(timer);$('run').disabled=$('beam').disabled=false}
}

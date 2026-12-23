// Geometric planning only. No synthetic joint motion or time estimates.
export function plan(robots,points,rows,autoAssign,autoSequence){
 const ids=Object.keys(points).map(Number)
 const dist=(a,b)=>Math.hypot(...a.map((v,i)=>v-b[i]))
 const bases=robots.map(r=>r.base_m)
 const cost=(i,p)=>dist(bases[i],points[p])
 let paths=rows.map(row=>row.trim().split(/[\s,>→]+/).filter(Boolean).map(x=>Number(x.replace(/^W/i,''))))
 if(autoAssign){
  // Balanced partition, then pairwise exchanges that reduce total base distance.
  paths=bases.map(()=>[])
  const pool=new Set(ids)
  while(pool.size)for(let i=0;i<bases.length&&pool.size;i++){
   const id=[...pool].sort((a,b)=>cost(i,a)-cost(i,b))[0]
   paths[i].push(id);pool.delete(id)
  }
  let changed=true
  while(changed){
   changed=false
   for(let i=0;i<paths.length;i++)for(let j=0;j<i;j++)
    for(const [x,a] of paths[i].entries())for(const [y,b] of paths[j].entries()){
     if(cost(i,b)+cost(j,a)<cost(i,a)+cost(j,b)-1e-9){
      paths[i][x]=b;paths[j][y]=a;changed=true;break
     }
    }
  }
 }
 const all=paths.flat()
 if(all.length!==ids.length||new Set(all).size!==ids.length||all.some(x=>!points[x]))
  throw Error('Use each point from 1 to 32 exactly once across all robots.')
 function length(row,i){
  let p=bases[i],sum=0
  for(const k of row){sum+=dist(p,points[k]);p=points[k]}
  return sum+dist(p,bases[i])
 }
 if(autoSequence)paths=paths.map((row,i)=>{
  let best=row
  for(const start of row){
   let route=[start],left=new Set(row)
   left.delete(start)
   while(left.size){
    const d=k=>dist(points[route.at(-1)],points[k])
    const next=[...left].sort((a,b)=>d(a)-d(b))[0]
    left.delete(next);route.push(next)
   }
   let improved=true
   while(improved){
    improved=false
    for(let a=0;a<row.length-1;a++)for(let b=a+1;b<row.length;b++){
     const alt=route.slice()
     alt.splice(a,b-a+1,...route.slice(a,b+1).reverse())
     if(length(alt,i)<length(route,i)-1e-9){route=alt;improved=true}
    }
   }
   if(length(route,i)<length(best,i))best=route
  }
  return best
 })
 return paths.map((points,i)=>({points,distance_m:length(points,i)}))
}

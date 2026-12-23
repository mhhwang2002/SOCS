/* Rigid mesh BVH. World AABB over each local node, triangle SAT at leaves.
   Scene arrays are internal, generated from the versioned fixture only. */
#include <math.h>
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif
typedef struct {double x,y,z;} V;
typedef struct {V axis[3],o;} Pose;
typedef struct {V center,half; int l,r;} Node;
typedef struct {V v[3];} Tri;
typedef struct {V c,h;} Box;
static V sub(V a,V b){return (V){a.x-b.x,a.y-b.y,a.z-b.z};}
static double dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
static V cross(V a,V b){return (V){a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
static V tr(const Pose*p,V v,int size){
 V a=p->axis[0],b=p->axis[1],c=p->axis[2];
 if(size)return (V){fabs(a.x)*v.x+fabs(b.x)*v.y+fabs(c.x)*v.z,
 fabs(a.y)*v.x+fabs(b.y)*v.y+fabs(c.y)*v.z,
 fabs(a.z)*v.x+fabs(b.z)*v.y+fabs(c.z)*v.z};
 return (V){p->o.x+a.x*v.x+b.x*v.y+c.x*v.z,p->o.y+a.y*v.x+b.y*v.y+c.y*v.z,p->o.z+a.z*v.x+b.z*v.y+c.z*v.z};
}
static int sep(V d,Tri a,Tri b){
 double lo=dot(d,a.v[0]),hi=lo,l=dot(d,b.v[0]),h=l;
 for(int i=1;i<3;i++){
  double u=dot(d,a.v[i]),v=dot(d,b.v[i]);
  if(u<lo)lo=u;if(u>hi)hi=u;if(v<l)l=v;if(v>h)h=v;
 }
 double gap=lo>h?lo-h:l-hi;
 return gap>0 && gap*gap>1e-20*dot(d,d);
}
static int intersect(Tri a,Tri b){
 V x[3],y[3];
 for(int i=0;i<3;i++){x[i]=sub(a.v[(i+1)%3],a.v[i]);y[i]=sub(b.v[(i+1)%3],b.v[i]);}
 V n=cross(x[0],x[1]),m=cross(y[0],y[1]);
 if(sep(n,a,b)||sep(m,a,b))return 0;
 for(int i=0;i<3;i++){
  if(sep(cross(n,x[i]),a,b)||sep(cross(m,y[i]),a,b))return 0;
  for(int j=0;j<3;j++)if(sep(cross(x[i],y[j]),a,b))return 0;
 }
 return 1;
}
static Box box(const Node*n,const Pose*p){return (Box){tr(p,n->center,0),tr(p,n->half,1)};}
static int overlap(Box a,Box b){
 V d=sub(a.c,b.c);
 return fabs(d.x)<=a.h.x+b.h.x+1e-10 && fabs(d.y)<=a.h.y+b.h.y+1e-10 && fabs(d.z)<=a.h.z+b.h.z+1e-10;
}
static int hit(const Node*n,const Tri*t,int i,int j,const Pose*p,const Pose*q,Box a,Box b){
 if(!overlap(a,b))return 0;
 if(n[i].l<0 && n[j].l<0){
  Tri u=t[n[i].r],v=t[n[j].r];
  for(int k=0;k<3;k++){u.v[k]=tr(p,u.v[k],0);v.v[k]=tr(q,v.v[k],0);}
  return intersect(u,v);
 }
 if(n[i].l>=0 && (n[j].l<0 || dot(a.h,a.h)>dot(b.h,b.h))){
  int l=n[i].l,r=n[i].r;
  return hit(n,t,l,j,p,q,box(n+l,p),b)||hit(n,t,r,j,p,q,box(n+r,p),b);
 }
 int l=n[j].l,r=n[j].r;
 return hit(n,t,i,l,p,q,a,box(n+l,q))||hit(n,t,i,r,p,q,a,box(n+r,q));
}
API int check(const Node*n,const Tri*t,const Pose*p,int frames,int count,const int*roots,const int*pairs,int num){
 if(count>128)return -2;
 Box boxes[128];
 for(int k=0;k<frames;k++,p+=count){
  for(int i=0;i<count;i++)boxes[i]=box(n+roots[i],p+i);
  for(int j=0;j<num;j++){
   int a=pairs[2*j],b=pairs[2*j+1];
   if(overlap(boxes[a],boxes[b]) && hit(n,t,roots[a],roots[b],p+a,p+b,boxes[a],boxes[b]))return k*num+j;
  }
 }
 return -1;
}

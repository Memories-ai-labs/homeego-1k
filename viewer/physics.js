// Small rigid-body engine for the flat: convex pieces against boxes, soft-step contacts with friction, hinged doors and sliding drawers,
// and a force-limited spring that pulls a grabbed point. Metres, kilograms, seconds, z up. No dependencies.
import {Soft} from "./soft.js";
const G=9.81, TICK=1/120, SUB=4, H=TICK/SUB, SLOP=.0005, MAXV=6, MAXW=14;
const soft=(hz,z)=>{const w=2*Math.PI*hz,a1=2*z+H*w,a2=H*w*a1,a3=1/(1+a2);return {rate:w/a1,mass:a2*a3,imp:a3}};
const CS=soft(60,10);

function quatMat(q,m){const [x,y,z,w]=q;m[0]=1-2*(y*y+z*z);m[1]=2*(x*y-z*w);m[2]=2*(x*z+y*w);m[3]=2*(x*y+z*w);m[4]=1-2*(x*x+z*z);m[5]=2*(y*z-x*w);m[6]=2*(x*z-y*w);m[7]=2*(y*z+x*w);m[8]=1-2*(x*x+y*y);return m}
function axisMat(a,t,m){const h=t/2,s=Math.sin(h);return quatMat([a[0]*s,a[1]*s,a[2]*s,Math.cos(h)],m)}
function inv3(a){const [a0,a1,a2,a3,a4,a5,a6,a7,a8]=a,b0=a4*a8-a5*a7,b1=a5*a6-a3*a8,b2=a3*a7-a4*a6,d=1/(a0*b0+a1*b1+a2*b2);
 return [b0*d,(a2*a7-a1*a8)*d,(a1*a5-a2*a4)*d,b1*d,(a0*a8-a2*a6)*d,(a2*a3-a0*a5)*d,b2*d,(a1*a6-a0*a7)*d,(a0*a4-a1*a3)*d]}

// ---------- shapes: vertices, outward faces, unique edge directions ----------
function hull(v,faces,mu){
 const n=v.length/3,c=[0,0,0];for(let i=0;i<v.length;i++)c[i%3]+=v[i]/n;
 const fn=[],dirs=[],edges=[],seen=new Set();
 faces=faces.map(f=>{
  let nx=0,ny=0,nz=0;for(let i=0;i<f.length;i++){const a=3*f[i],b=3*f[(i+1)%f.length];nx+=(v[a+1]-v[b+1])*(v[a+2]+v[b+2]);ny+=(v[a+2]-v[b+2])*(v[a]+v[b]);nz+=(v[a]-v[b])*(v[a+1]+v[b+1]);}
  const l=Math.hypot(nx,ny,nz)||1;nx/=l;ny/=l;nz/=l;const a=3*f[0];
  if((v[a]-c[0])*nx+(v[a+1]-c[1])*ny+(v[a+2]-c[2])*nz<0){f=[...f].reverse();nx=-nx;ny=-ny;nz=-nz}
  fn.push(nx,ny,nz);
  for(let i=0;i<f.length;i++){const p=f[i],q=f[(i+1)%f.length],k=p<q?p*999+q:q*999+p;if(seen.has(k))continue;seen.add(k);
   let x=v[3*q]-v[3*p],y=v[3*q+1]-v[3*p+1],z=v[3*q+2]-v[3*p+2];const L=Math.hypot(x,y,z);if(L<.004)continue;x/=L;y/=L;z/=L;
   let d=-1;for(let j=0;j<dirs.length;j+=3)if(Math.abs(dirs[j]*x+dirs[j+1]*y+dirs[j+2]*z)>.9995){d=j/3;break}
   if(d<0){d=dirs.length/3;dirs.push(x,y,z)}edges.push(p,q,d)}
  return f});
 const s={n,v:Float64Array.from(v),faces,fn:Float64Array.from(fn),dirs:Float64Array.from(dirs),edges,mu,wv:new Float64Array(v.length),wn:new Float64Array(fn.length),wd:new Float64Array(dirs.length),lo:[0,0,0],hi:[0,0,0],c:[0,0,0]};
 return s}
const CUBE=[[0,2,6,4],[1,5,7,3],[0,4,5,1],[2,3,7,6],[0,1,3,2],[4,6,7,5]];
function boxHull(b,mu){const m=quatMat(b.slice(3,7),[]),v=[];
 for(let k=0;k<8;k++){const x=(k&1?1:-1)*b[7],y=(k&2?1:-1)*b[8],z=(k&4?1:-1)*b[9];v.push(b[0]+m[0]*x+m[1]*y+m[2]*z,b[1]+m[3]*x+m[4]*y+m[5]*z,b[2]+m[6]*x+m[7]*y+m[8]*z)}
 return hull(v,CUBE,mu)}
function rot(src,dst,m){for(let i=0;i<src.length;i+=3){const x=src[i],y=src[i+1],z=src[i+2];dst[i]=m[0]*x+m[1]*y+m[2]*z;dst[i+1]=m[3]*x+m[4]*y+m[5]*z;dst[i+2]=m[6]*x+m[7]*y+m[8]*z}}
function placeShape(s,m,p){
 rot(s.fn,s.wn,m);rot(s.dirs,s.wd,m);rot(s.v,s.wv,m);const w=s.wv;
 let ax=1e9,ay=1e9,az=1e9,bx=-1e9,by=-1e9,bz=-1e9,cx=0,cy=0,cz=0;
 for(let i=0;i<w.length;i+=3){const x=w[i]+=p[0],y=w[i+1]+=p[1],z=w[i+2]+=p[2];cx+=x;cy+=y;cz+=z;if(x<ax)ax=x;if(x>bx)bx=x;if(y<ay)ay=y;if(y>by)by=y;if(z<az)az=z;if(z>bz)bz=z}
 s.lo[0]=ax;s.lo[1]=ay;s.lo[2]=az;s.hi[0]=bx;s.hi[1]=by;s.hi[2]=bz;s.c[0]=cx/s.n;s.c[1]=cy/s.n;s.c[2]=cz/s.n}
// smallest and largest projection of a point list
const lowest=(w,x,y,z)=>{let m=1e9;for(let i=0;i<w.length;i+=3){const d=w[i]*x+w[i+1]*y+w[i+2]*z;if(d<m)m=d}return m};
const highest=(w,x,y,z)=>{let m=-1e9;for(let i=0;i<w.length;i+=3){const d=w[i]*x+w[i+1]*y+w[i+2]*z;if(d>m)m=d}return m};

// ---------- narrow phase: separating axes, then face clipping or one edge-edge point. Normal points from A to B. ----------
let bufA=[],bufB=[];
const apart=new Map(); // last separating axis of a pair, tested first
function collide(A,B,margin,out,key,was){
 out.length=0;const old=apart.get(key);if(old){if(lowest(B.wv,old[0],old[1],old[2])-highest(A.wv,old[0],old[1],old[2])>margin)return null;apart.delete(key)}
 const free=(x,y,z)=>{if(apart.size>20000)apart.clear();apart.set(key,[x,y,z]);return null};
 let best=-1e9,kind=0,id=0,id2=0,nx=0,ny=0,nz=0;
 // faces of the simpler shape first; an axis is dropped as soon as it cannot beat the best one so far
 const first=B.faces.length<=A.faces.length?1:0;
 for(let k=0;k<2;k++){const pass=k?1-first:first,R=pass?B:A,w=(pass?A:B).wv,n=w.length;
  for(let f=0;f<R.faces.length;f++){const x=R.wn[3*f],y=R.wn[3*f+1],z=R.wn[3*f+2],a=3*R.faces[f][0],off=R.wv[a]*x+R.wv[a+1]*y+R.wv[a+2]*z,cut=best+(k?.0002:0);
   let s=1e9;for(let i=0;i<n;i+=3){const d=w[i]*x+w[i+1]*y+w[i+2]*z-off;if(d<s){s=d;if(s<=cut)break}}
   if(s<=cut)continue;if(s>margin)return pass?free(-x,-y,-z):free(x,y,z);
   best=s;kind=pass;id=f;nx=pass?-x:x;ny=pass?-y:y;nz=pass?-z:z}}
 let eb=best+.0015+.05*Math.abs(best),edge=false;const dx=B.c[0]-A.c[0],dy=B.c[1]-A.c[1],dz=B.c[2]-A.c[2],P=A.wv,Q=B.wv,np=P.length,nq=Q.length;
 for(let i=0;i<A.wd.length;i+=3)for(let j=0;j<B.wd.length;j+=3){
  let x=A.wd[i+1]*B.wd[j+2]-A.wd[i+2]*B.wd[j+1],y=A.wd[i+2]*B.wd[j]-A.wd[i]*B.wd[j+2],z=A.wd[i]*B.wd[j+1]-A.wd[i+1]*B.wd[j];const l=Math.hypot(x,y,z);if(l<.05)continue;
  const g=(x*dx+y*dy+z*dz<0?-1:1)/l;x*=g;y*=g;z*=g;
  let lo=1e9,hi=-1e9;const top=P[0]*x+P[1]*y+P[2]*z;for(let k=0;k<nq;k+=3){const d=Q[k]*x+Q[k+1]*y+Q[k+2]*z;if(d<lo){lo=d;if(lo-top<=eb)break}}if(lo-top<=eb)continue;
  for(let k=0;k<np;k+=3){const d=P[k]*x+P[k+1]*y+P[k+2]*z;if(d>hi){hi=d;if(lo-hi<=eb)break}}const s=lo-hi;if(s<=eb)continue;
  if(s>margin)return free(x,y,z);eb=s;edge=true;id=i/3;id2=j/3;nx=x;ny=y;nz=z}
 if(was&&eb<-.002&&nx*was[0]+ny*was[1]+nz*was[2]<.8){ // a thin piece pressed into a wall: keep pushing it back the way it came, not out through its own thin side
  let top=.9;for(let k=0;k<2;k++){const R=k?B:A,w=(k?A:B).wv,g=k?-1:1;for(let f=0;f<R.faces.length;f++){const x=R.wn[3*f],y=R.wn[3*f+1],z=R.wn[3*f+2],d=g*(x*was[0]+y*was[1]+z*was[2]);if(d<=top+(k?.001:0))continue;const a=3*R.faces[f][0],s=lowest(w,x,y,z)-(R.wv[a]*x+R.wv[a+1]*y+R.wv[a+2]*z);if(s<-.12)continue;top=d;edge=false;kind=k;id=f;nx=g*x;ny=g*y;nz=g*z}}}
 if(edge){ // closest points of the two extreme edges
  const pick=(S,d,sg)=>{let m=-1e9,k=0;for(let e=0;e<S.edges.length;e+=3){if(S.edges[e+2]!==d)continue;const p=3*S.edges[e],q=3*S.edges[e+1],h=sg*((S.wv[p]+S.wv[q])*nx+(S.wv[p+1]+S.wv[q+1])*ny+(S.wv[p+2]+S.wv[q+2])*nz);if(h>m){m=h;k=e}}return [3*S.edges[k],3*S.edges[k+1]]};
  const [a,b]=pick(A,id,1),[c,d]=pick(B,id2,-1);
  const ux=P[b]-P[a],uy=P[b+1]-P[a+1],uz=P[b+2]-P[a+2],vx=Q[d]-Q[c],vy=Q[d+1]-Q[c+1],vz=Q[d+2]-Q[c+2],wx=P[a]-Q[c],wy=P[a+1]-Q[c+1],wz=P[a+2]-Q[c+2];
  const uu=ux*ux+uy*uy+uz*uz,uv=ux*vx+uy*vy+uz*vz,vv=vx*vx+vy*vy+vz*vz,uw=ux*wx+uy*wy+uz*wz,vw=vx*wx+vy*wy+vz*wz,D=uu*vv-uv*uv;
  let s=D>1e-12?(uv*vw-vv*uw)/D:.5;s=Math.min(1,Math.max(0,s));let t=(uv*s+vw)/vv;t=Math.min(1,Math.max(0,t));s=Math.min(1,Math.max(0,(uv*t-uw)/uu));
  const x=P[a]+s*ux,y=P[a+1]+s*uy,z=P[a+2]+s*uz,X=Q[c]+t*vx,Y=Q[c+1]+t*vy,Z=Q[c+2]+t*vz,sep=(X-x)*nx+(Y-y)*ny+(Z-z)*nz;
  if(sep<margin)out.push((x+X)/2,(y+Y)/2,(z+Z)/2,sep);
  return [nx,ny,nz]}
 const R=kind?B:A,O=kind?A:B,rx=R.wn[3*id],ry=R.wn[3*id+1],rz=R.wn[3*id+2],face=R.faces[id];
 let inc=0,mn=2;for(let f=0;f<O.faces.length;f++){const d=O.wn[3*f]*rx+O.wn[3*f+1]*ry+O.wn[3*f+2]*rz;if(d<mn){mn=d;inc=f}}
 let poly=bufA,next=bufB;poly.length=0;for(const i of O.faces[inc])poly.push(O.wv[3*i],O.wv[3*i+1],O.wv[3*i+2]);
 for(let i=0;i<face.length&&poly.length;i++){const a=3*face[i],b=3*face[(i+1)%face.length],ex=R.wv[b]-R.wv[a],ey=R.wv[b+1]-R.wv[a+1],ez=R.wv[b+2]-R.wv[a+2];
  let px=ey*rz-ez*ry,py=ez*rx-ex*rz,pz=ex*ry-ey*rx;const l=Math.hypot(px,py,pz);if(l<1e-9)continue;px/=l;py/=l;pz/=l;const off=R.wv[a]*px+R.wv[a+1]*py+R.wv[a+2]*pz+1e-5;
  next.length=0;const n=poly.length;let x0=poly[n-3],y0=poly[n-2],z0=poly[n-1],d0=x0*px+y0*py+z0*pz-off;
  for(let k=0;k<n;k+=3){const x=poly[k],y=poly[k+1],z=poly[k+2],d=x*px+y*py+z*pz-off;
   if((d<=0)!==(d0<=0)){const t=d0/(d0-d);next.push(x0+t*(x-x0),y0+t*(y-y0),z0+t*(z-z0))}
   if(d<=0)next.push(x,y,z);x0=x;y0=y;z0=z;d0=d}
  [poly,next]=[next,poly]}
 const a=3*face[0],off=R.wv[a]*rx+R.wv[a+1]*ry+R.wv[a+2]*rz,pts=[];
 for(let k=0;k<poly.length;k+=3){const s=poly[k]*rx+poly[k+1]*ry+poly[k+2]*rz-off;if(s<margin)pts.push([poly[k]-rx*s/2,poly[k+1]-ry*s/2,poly[k+2]-rz*s/2,s])}
 if(pts.length>4){ // keep the deepest point and the three that span the largest area
  const d2=(p,q)=>(p[0]-q[0])**2+(p[1]-q[1])**2+(p[2]-q[2])**2,area=(p,q,r)=>{const x=q[0]-p[0],y=q[1]-p[1],z=q[2]-p[2],X=r[0]-p[0],Y=r[1]-p[1],Z=r[2]-p[2];return (y*Z-z*Y)*rx+(z*X-x*Z)*ry+(x*Y-y*X)*rz};
  const top=(F)=>pts.reduce((b,p)=>F(p)>F(b)?p:b,pts[0]);
  const a=top(p=>-p[3]),b=top(p=>d2(p,a)),c=top(p=>area(a,b,p)),d=top(p=>-area(a,b,p));
  for(const p of new Set([a,b,c,d]))out.push(...p)}
 else for(const p of pts)out.push(...p);
 return out.length?[nx,ny,nz]:null}

// ---------- bodies: "tool" moves freely, "door" turns or slides on its joint, "fixed" never moves ----------
const FIXED={kind:0,v:[0,0,0],w:[0,0,0],p:[0,0,0],dp:[0,0,0],dr:[0,0,0]};
const invMass=(b,x,y,z,nx,ny,nz)=>{ // inverse mass seen at offset (x,y,z) along n
 if(!b.kind||b.held)return 0;const X=y*nz-z*ny,Y=z*nx-x*nz,Z=x*ny-y*nx;
 if(b.kind===2){const a=b.axis,d=b.slide?a[0]*nx+a[1]*ny+a[2]*nz:a[0]*X+a[1]*Y+a[2]*Z;return d*d*b.im}
 const I=b.Iw;return b.im+X*(I[0]*X+I[1]*Y+I[2]*Z)+Y*(I[3]*X+I[4]*Y+I[5]*Z)+Z*(I[6]*X+I[7]*Y+I[8]*Z)};
function push(b,x,y,z,px,py,pz){
 if(!b.kind||b.held)return;const X=y*pz-z*py,Y=z*px-x*pz,Z=x*py-y*px;
 if(b.kind===2){const a=b.axis;b.qd+=b.im*(b.slide?a[0]*px+a[1]*py+a[2]*pz:a[0]*X+a[1]*Y+a[2]*Z);doorVel(b);return}
 const I=b.Iw,v=b.v,w=b.w;v[0]+=b.im*px;v[1]+=b.im*py;v[2]+=b.im*pz;w[0]+=I[0]*X+I[1]*Y+I[2]*Z;w[1]+=I[3]*X+I[4]*Y+I[5]*Z;w[2]+=I[6]*X+I[7]*Y+I[8]*Z}
function doorVel(b){if(b.drive===null&&(b.q<=0&&b.qd<0||b.q>=b.hiq&&b.qd>0))b.qd=0;const o=b.slide?b.v:b.w;for(let i=0;i<3;i++)o[i]=b.axis[i]*b.qd}
const M9=()=>[1,0,0,0,1,0,0,0,1];

export class World{
 // data: physics.json. joints: [{node,type,axis,hi,pivot}] of the doors and drawers shown in the page.
 constructor(data,joints=[]){
  this.grid=new Map();this.cell=.4;this.fixed=data.static.map(b=>{const s=boxHull(b,.5);placeShape(s,M9(),[0,0,0]);return s});
  this.lo=[1e9,1e9,1e9];this.hi=[-1e9,-1e9,-1e9];
  this.fixed.forEach((s,k)=>{for(let i=0;i<3;i++){this.lo[i]=Math.min(this.lo[i],s.lo[i]);this.hi[i]=Math.max(this.hi[i],s.hi[i])}
   for(let x=Math.floor(s.lo[0]/.4);x<=Math.floor(s.hi[0]/.4);x++)for(let y=Math.floor(s.lo[1]/.4);y<=Math.floor(s.hi[1]/.4);y++){const c=x*1000+y;if(!this.grid.has(c))this.grid.set(c,[]);this.grid.get(c).push(k)}});
  this.floor=data.floor;this.stamp=new Int32Array(this.fixed.length);this.tag=0;
  this.tools=data.tools.map(t=>{
   const I=[...t.I],pad=.02*Math.max(I[0],I[4],I[8]);I[0]+=pad;I[4]+=pad;I[8]+=pad; // keeps thin poles stable
   const I3=inv3(I),b={kind:1,id:t.id,data:t,mass:t.m,im:1/t.m,com:t.com,Ib:I3,Iw:M9(),R:M9(),p:[0,0,0],q:[0,0,0,1],v:[0,0,0],w:[0,0,0],dp:[0,0,0],dr:[0,0,0],lo:[0,0,0],hi:[0,0,0],asleep:true,still:0,ease:1,held:false,
    shapes:t.h.map(h=>Object.assign(hull(h.v.map((x,i)=>x-t.com[i%3]),h.f,h.u),{spring:h.c||null}))};
   b.reach=Math.max(...b.shapes.map(s=>{let r=0;for(let i=0;i<s.v.length;i+=3)r=Math.max(r,Math.hypot(s.v[i],s.v[i+1],s.v[i+2]));return r}));
   this.setPose(b,t.p,t.q);return b});
  this.doors=joints.map(j=>{const L=data.links[j.node],slide=j.type!=="revolute";
   const b={kind:2,id:j.node,axis:j.axis,pivot:[...j.pivot],slide,hiq:Math.max(j.hi,.001),inertia:L.m,im:1/L.m,q:0,qd:0,drive:null,damp:slide?6:Math.max(1.2,L.m*1.6),hold:slide?2.2:.35+.06*L.m,p:[...j.pivot],v:[0,0,0],w:[0,0,0],dp:[0,0,0],dr:[0,0,0],lo:[0,0,0],hi:[0,0,0],R:M9(),asleep:true,still:0,held:false,shapes:L.b.map(x=>boxHull(x,.4))};
   this.placeDoor(b);return b});
  this.softs=this.tools.filter(b=>b.data.soft).map(b=>{const d=b.data.soft,s=b.data.s?.[0];if(d.kind==="yarn"&&s)d.pole=s;return b.soft=new Soft(b,this,d)});
  this.contacts=[];this.old=new Map();this.pull=null;this.acc=0;this.lost=0}
 // pose of the asset frame; the body itself is tracked at its centre of mass
 setPose(b,p,q){b.q=[...q];quatMat(b.q,b.R);const c=b.com,R=b.R;for(let i=0;i<3;i++)b.p[i]=p[i]+R[3*i]*c[0]+R[3*i+1]*c[1]+R[3*i+2]*c[2];this.refresh(b)}
 getPose(b){const c=b.com,R=b.R;return {p:[0,1,2].map(i=>b.p[i]-R[3*i]*c[0]-R[3*i+1]*c[1]-R[3*i+2]*c[2]),q:b.q}}
 refresh(b){quatMat(b.q,b.R);const R=b.R,I=b.Ib,T=[];for(let i=0;i<3;i++)for(let j=0;j<3;j++)T[3*i+j]=R[3*i]*I[j]+R[3*i+1]*I[3+j]+R[3*i+2]*I[6+j];
  for(let i=0;i<3;i++)for(let j=0;j<3;j++)b.Iw[3*i+j]=T[3*i]*R[3*j]+T[3*i+1]*R[3*j+1]+T[3*i+2]*R[3*j+2];this.bound(b)}
 bound(b){for(let i=0;i<3;i++){b.lo[i]=1e9;b.hi[i]=-1e9}for(const s of b.shapes){placeShape(s,b.R,b.p);for(let i=0;i<3;i++){if(s.lo[i]<b.lo[i])b.lo[i]=s.lo[i];if(s.hi[i]>b.hi[i])b.hi[i]=s.hi[i]}}}
 placeDoor(b){if(b.slide)for(let i=0;i<3;i++)b.p[i]=b.pivot[i]+b.axis[i]*b.q;else axisMat(b.axis,b.q,b.R);this.bound(b)}
 near(a,b,m=.012){for(let i=0;i<3;i++)if(a.lo[i]>b.hi[i]+m||b.lo[i]>a.hi[i]+m)return false;return true}
 wake(b){if(b.kind===1&&b.held)return;b.still=0;b.ease=1;b.soft?.wake();if(!b.asleep)return;b.asleep=false;for(const t of this.tools)if(t!==b&&t.asleep&&this.near(b,t))this.wake(t)}
 wakeAround(b){for(const t of this.tools)if(t!==b&&t.asleep&&this.near(b,t))this.wake(t)}
 get busy(){return !!this.pull||this.softs.some(s=>s.awake)||this.tools.some(t=>!t.asleep)||this.doors.some(d=>!d.asleep)}
 // a tool moved by a recording: it follows the given pose and has no mass until released
 follow(b,p,q){if(this.pull?.b===b)this.release();b.held=true;b.asleep=true;b.v.fill(0);b.w.fill(0);this.setPose(b,p,q)}
 letGo(b){if(!b.held)return;b.held=false;b.asleep=true;this.wake(b)}
 reset(b){b.held=false;b.v.fill(0);b.w.fill(0);b.asleep=true;b.still=0;this.setPose(b,b.data.p,b.data.q);if(b.soft){b.soft.reset(b.data.rest);b.soft.awake=false}}
 // door moved by a click or a recording
 driveDoor(b,q){if(Math.abs(q-b.q)<1e-7)return;b.drive=q;b.asleep=false;b.still=0}
 // ---------- pulling ----------
 grab(b,point){const r=[point[0]-b.p[0],point[1]-b.p[1],point[2]-b.p[2]],R=b.R;if(b.kind===1&&b.held)this.letGo(b);
  this.pull={b,l:[0,1,2].map(i=>R[i]*r[0]+R[3+i]*r[1]+R[6+i]*r[2]),to:[...point],q:b.q||0,force:0};b.asleep=true;b.drive=null;this.wake(b)}
 pullTo(point,q){if(!this.pull)return;for(let i=0;i<3;i++)this.pull.to[i]=point[i];if(q!==undefined)this.pull.q=q} // q: wanted joint position of a door
 anchor(){const {b,l}=this.pull,R=b.R;return [0,1,2].map(i=>b.p[i]+R[3*i]*l[0]+R[3*i+1]*l[1]+R[3*i+2]*l[2])}
 release(){this.pull=null}
 solvePull(){const P=this.pull,b=P.b,R=b.R,l=P.l,r=[0,1,2].map(i=>R[3*i]*l[0]+R[3*i+1]*l[1]+R[3*i+2]*l[2]),d=b.dr;
  // current anchor = pose at the last contact search + motion since
  const rx=r[0]+d[1]*r[2]-d[2]*r[1],ry=r[1]+d[2]*r[0]-d[0]*r[2],rz=r[2]+d[0]*r[1]-d[1]*r[0];
  const c=[b.p[0]+b.dp[0]+rx-P.to[0],b.p[1]+b.dp[1]+ry-P.to[1],b.p[2]+b.dp[2]+rz-P.to[2]];
  if(b.kind===2){ // spring along the joint: at most 45 N at the grabbed point, weaker near the hinge
   const a=b.axis,arm=b.slide?1:Math.max(.25,Math.hypot(a[1]*rz-a[2]*ry,a[2]*rx-a[0]*rz,a[0]*ry-a[1]*rx)),F=World.PULL_DOOR*arm,k=F/(b.slide?.12:.3),f=Math.max(-F,Math.min(F,k*(P.q-b.q)));
   P.force=Math.abs(f)/arm;b.qd=(b.qd+H*b.im*f)/(1+H*b.im*1.6*Math.sqrt(k*b.inertia));doorVel(b);return}
  const k=170,eff=1/Math.max(1e-6,(invMass(b,rx,ry,rz,1,0,0)+invMass(b,rx,ry,rz,0,1,0)+invMass(b,rx,ry,rz,0,0,1))/3),damp=2*.75*Math.sqrt(k*Math.min(b.mass,eff*1.5)),g=1/(H*(damp+H*k)),beta=H*k/(damp+H*k)/H,F=Math.min(World.PULL,4+25*b.mass)*H;
  const I=b.Iw,m=b.im; // K = m*1 - [r] I [r] + gamma
  const S=[0,-rz,ry,rz,0,-rx,-ry,rx,0],A=[],K=[];for(let i=0;i<3;i++)for(let j=0;j<3;j++)A[3*i+j]=S[3*i]*I[j]+S[3*i+1]*I[3+j]+S[3*i+2]*I[6+j];
  for(let i=0;i<3;i++)for(let j=0;j<3;j++)K[3*i+j]=-(A[3*i]*S[j]+A[3*i+1]*S[3+j]+A[3*i+2]*S[6+j])+(i===j?m+g:0);
  const Q=inv3(K),v=b.v,w=b.w,e=[v[0]+w[1]*rz-w[2]*ry+beta*c[0],v[1]+w[2]*rx-w[0]*rz+beta*c[1],v[2]+w[0]*ry-w[1]*rx+beta*c[2]];
  const n=[0,1,2].map(i=>-(Q[3*i]*e[0]+Q[3*i+1]*e[1]+Q[3*i+2]*e[2])),L=Math.hypot(...n);if(L>F)for(let i=0;i<3;i++)n[i]*=F/L;
  push(b,rx,ry,rz,n[0],n[1],n[2]);P.force=Math.min(L,F)/H}
 // ---------- one tick: find contacts once, then a few small solver steps ----------
 step(dt){this.acc=Math.min(this.acc+dt,.034);let n=0;while(this.acc>=TICK-1e-9){this.acc-=TICK;this.tick();for(const s of this.softs)if(s.awake||!s.b.asleep){s.awake=true;s.tick(TICK)}n++}return n}
 findContacts(){
  const list=[],raw=[],seenOld=this.old;this.old=new Map();
  const add=(A,B,a,b,key,margin)=>{const n=collide(a,b,margin,raw,key,seenOld.get(key)?.n);if(!n)return;
   const [nx,ny,nz]=n,mu=B.kind?Math.sqrt(a.mu*b.mu):a.mu;let tx,ty,tz;if(Math.abs(nx)<.57){tx=0;ty=nz;tz=-ny}else{tx=-nz;ty=0;tz=nx}const l=Math.hypot(tx,ty,tz);tx/=l;ty/=l;tz/=l;
   const ux=ny*tz-nz*ty,uy=nz*tx-nx*tz,uz=nx*ty-ny*tx,pts=[],prev=seenOld.get(key);
   for(let k=0;k<raw.length;k+=4){const x=raw[k],y=raw[k+1],z=raw[k+2],q={x,y,z,s:raw[k+3],ax:x-A.p[0],ay:y-A.p[1],az:z-A.p[2],bx:x-B.p[0],by:y-B.p[1],bz:z-B.p[2],j:0,j1:0,j2:0,js:0};
    const mass=(X,Y,Z)=>{const m=invMass(A,q.ax,q.ay,q.az,X,Y,Z)+invMass(B,q.bx,q.by,q.bz,X,Y,Z);return m>0?1/m:0};q.m=mass(nx,ny,nz);q.m1=mass(tx,ty,tz);q.m2=mass(ux,uy,uz);
    if(prev&&prev.n[0]*nx+prev.n[1]*ny+prev.n[2]*nz>.97){let bd=2.5e-4,bp=null;for(const o of prev.pts){const d=(o.x-x)**2+(o.y-y)**2+(o.z-z)**2;if(d<bd){bd=d;bp=o}}if(bp){q.j=bp.j;q.js=bp.js;const f1=bp.j1*prev.t[0]+bp.j2*prev.u[0],f2=bp.j1*prev.t[1]+bp.j2*prev.u[1],f3=bp.j1*prev.t[2]+bp.j2*prev.u[2];q.j1=f1*tx+f2*ty+f3*tz;q.j2=f1*ux+f2*uy+f3*uz}}
    pts.push(q)}
   const c={A,B,n,t:[tx,ty,tz],u:[ux,uy,uz],mu,pts,spring:a.spring||b.spring};list.push(c);this.old.set(key,c)};
  this.tools.forEach((A,ia)=>{
   const sp=Math.hypot(...A.v)+Math.hypot(...A.w)*A.reach,m=.004+Math.min(sp,MAXV*2)*TICK*1.3+(this.pull?.b===A?2.5*World.PULL*A.im*TICK*TICK:0);   // look ahead as far as it can get in one tick
   if(!A.asleep){const cand=[];this.tag++;
    for(let x=Math.floor((A.lo[0]-m)/.4);x<=Math.floor((A.hi[0]+m)/.4);x++)for(let y=Math.floor((A.lo[1]-m)/.4);y<=Math.floor((A.hi[1]+m)/.4);y++)for(const k of this.grid.get(x*1000+y)||[])if(this.stamp[k]!==this.tag){this.stamp[k]=this.tag;if(this.near(A,this.fixed[k],m))cand.push(k)}
    A.shapes.forEach((a,i)=>{for(const k of cand)if(this.near(a,this.fixed[k],m))add(A,FIXED,a,this.fixed[k],ia*1e8+i*1e6+k,m)})}
   for(const D of this.doors){if(A.asleep&&D.asleep||!this.near(A,D,m+.02))continue;const mm=m+.003+Math.abs(D.qd)*TICK*1.5;const id=1e12+this.doors.indexOf(D)*1e9;
    if(A.asleep&&(Math.abs(D.qd)>.01||D.drive!==null))this.wake(A);if(A.asleep)continue;
    A.shapes.forEach((a,i)=>D.shapes.forEach((b,j)=>{if(this.near(a,b,mm))add(A,D,a,b,id+ia*1e6+i*1e3+j,mm)}))}
   for(let ib=ia+1;ib<this.tools.length;ib++){const B=this.tools[ib];if(A.asleep&&B.asleep||!this.near(A,B,m+.02))continue;
    const s2=Math.hypot(...B.v)+Math.hypot(...B.w)*B.reach,mm=m+Math.min(s2,MAXV*2)*TICK*1.3;
    A.shapes.forEach((a,i)=>B.shapes.forEach((b,j)=>{if(this.near(a,b,mm))add(A,B,a,b,2e12+(ia*16+ib)*1e6+i*1e3+j,mm)}))}});
  // a sleeping tool wakes when something moving touches it
  for(const c of list){const {A,B}=c;if(B.kind!==1||A.asleep===B.asleep)continue;const s=A.asleep?A:B,o=A.asleep?B:A;if(!s.held&&Math.hypot(...o.v)+Math.hypot(...o.w)*.3>.06&&c.pts.some(p=>p.s<.002))this.wake(s)}
  this.contacts=list}
 // last safeguard for the board and the knife: their centre may not enter a wall or a cupboard
 wallAhead(b){const p=b.p,d=b.dp;if(Math.hypot(...d)<1e-5)return false;
  for(const k of this.grid.get(Math.floor((p[0]+d[0])/.4)*1000+Math.floor((p[1]+d[1])/.4))||[]){const f=this.fixed[k];let t0=0,t1=1;
   for(let i=0;i<f.faces.length&&t0<=t1;i++){const a=3*f.faces[i][0],x=f.wn[3*i],y=f.wn[3*i+1],z=f.wn[3*i+2],o=(p[0]-f.wv[a])*x+(p[1]-f.wv[a+1])*y+(p[2]-f.wv[a+2])*z,s=d[0]*x+d[1]*y+d[2]*z;
    if(Math.abs(s)<1e-12){if(o>0)t0=2}else if(s<0)t0=Math.max(t0,-o/s);else t1=Math.min(t1,-o/s)}
   if(t0>0&&t0<=t1)return true}
  return false}
 tick(){
  let act=this.tools.filter(t=>!t.asleep&&!t.held),doors=this.doors.filter(d=>!d.asleep||this.pull?.b===d);if(!act.length&&!doors.length)return;
  if(this.pull)this.pull.b.still=0;
  for(const d of doors)if(d.drive!==null){const t=Math.max(-8,Math.min(8,(d.drive-d.q)/TICK));d.qd=t;d.im=0;d.driven=true;doorVel(d)}else d.im=1/d.inertia;
  this.findContacts();for(const c of this.contacts)if(c.B.kind===2&&c.B.asleep){c.B.asleep=false;c.B.still=.2}
  act=this.tools.filter(t=>!t.asleep&&!t.held);doors=this.doors.filter(d=>!d.asleep||this.pull?.b===d);
  // sleeping or replayed tools act as fixed objects during this tick
  const list=this.contacts.map(c=>({...c,A:c.A.asleep||c.A.held?FIXED:c.A,B:c.B.kind===1&&(c.B.asleep||c.B.held)?FIXED:c.B}));
  for(const c of list)if(c.A===FIXED||(c.B===FIXED&&c.A.kind))for(const q of c.pts){const mass=(X,Y,Z)=>{const m=invMass(c.A,q.ax,q.ay,q.az,X,Y,Z)+invMass(c.B,q.bx,q.by,q.bz,X,Y,Z);return m>0?1/m:0};q.m=mass(...c.n);q.m1=mass(...c.t);q.m2=mass(...c.u)}
  // yarn and bristles: a spring shared by all points that touch, and a hard stop when they are pressed flat
  const share=new Map();for(const c of list)if(c.spring)share.set(c.spring,(share.get(c.spring)||0)+c.pts.length);
  for(const c of list)if(c.spring)for(const q of c.pts){const k=c.spring[0]/share.get(c.spring),d=1.1*Math.sqrt(k*Math.max(q.m,1e-4));q.g=1/(H*(d+H*k));q.b=k/(d+H*k)}
  const bodies=[...act,...doors];for(const b of bodies){b.dp.fill(0);b.dr.fill(0)}
  for(let s=0;s<SUB;s++){
   for(const b of act){b.v[2]-=G*H;const pulled=this.pull?.b===b,a=1/(1+H*.08),w=1/(1+H*(pulled?2.2:.35));for(let i=0;i<3;i++){b.v[i]*=a;b.w[i]*=w}}
   for(const d of doors)if(d.drive===null){d.qd/=1+H*d.damp/d.inertia;const f=H*d.hold/d.inertia;if(this.pull?.b!==d)d.qd=Math.abs(d.qd)<f?0:d.qd-Math.sign(d.qd)*f;doorVel(d)}
   if(this.pull)this.solvePull();
   for(const c of list)for(const q of c.pts){const [nx,ny,nz]=c.n,t=c.t,u=c.u,J=q.j+q.js,x=nx*J+t[0]*q.j1+u[0]*q.j2,y=ny*J+t[1]*q.j1+u[1]*q.j2,z=nz*J+t[2]*q.j1+u[2]*q.j2;push(c.A,q.ax,q.ay,q.az,-x,-y,-z);push(c.B,q.bx,q.by,q.bz,x,y,z)}
   this.solve(list,true);this.solve(list,true);
   for(const b of act){const v=Math.hypot(...b.v),w=Math.hypot(...b.w);if(v>MAXV)for(let i=0;i<3;i++)b.v[i]*=MAXV/v;if(w>MAXW)for(let i=0;i<3;i++)b.w[i]*=MAXW/w;for(let i=0;i<3;i++){b.dp[i]+=b.v[i]*H;b.dr[i]+=b.w[i]*H}}
   for(const d of doors){let q=d.q+d.qd*H;if(d.drive===null){if(q<0){q=0;d.qd=0}if(q>d.hiq){q=d.hiq;d.qd=0}}const e=q-d.q;d.q=q;const o=d.slide?d.dp:d.dr;for(let i=0;i<3;i++)o[i]+=d.axis[i]*e;doorVel(d)}
   this.solve(list,false)}
  for(const d of doors){d.blocked=0;if(d.drive!==null){let f=0;for(const c of list)if(c.B===d)for(const q of c.pts)f+=q.j/H;d.blocked=f;d.q=d.drive;d.drive=null;d.qd=0}
   this.placeDoor(d);doorVel(d);if(this.pull?.b===d||Math.abs(d.qd)>.004)d.still=0;else if((d.still+=TICK)>.3){d.asleep=true;d.qd=0;doorVel(d)}}
  for(const b of act){const [x,y,z]=b.dr,a=Math.hypot(x,y,z);if(b.shapes.length<4&&this.wallAhead(b)){b.dp.fill(0);b.v.fill(0)}for(let i=0;i<3;i++)b.p[i]+=b.dp[i];
   if(a>1e-12){const s=Math.sin(a/2)/a,X=x*s,Y=y*s,Z=z*s,W=Math.cos(a/2),[qx,qy,qz,qw]=b.q;const q=[W*qx+X*qw+Y*qz-Z*qy,W*qy-X*qz+Y*qw+Z*qx,W*qz+X*qy-Y*qx+Z*qw,W*qw-X*qx-Y*qy-Z*qz],l=Math.hypot(...q);for(let i=0;i<4;i++)b.q[i]=q[i]/l}
   this.refresh(b);
   if(!(b.p[0]>this.lo[0]-.3&&b.p[0]<this.hi[0]+.3&&b.p[1]>this.lo[1]-.3&&b.p[1]<this.hi[1]+.3&&b.p[2]>this.lo[2]-.3&&b.p[2]<this.hi[2]+1)){if(this.pull?.b===b)this.release();this.reset(b);this.lost++;continue}
   const m=b.mark;let turn=0;if(m)for(let i=0;i<4;i++)turn+=m[3+i]*b.q[i];
   if(this.pull?.b===b||!m||Math.hypot(b.p[0]-m[0],b.p[1]-m[1],b.p[2]-m[2])>.001*b.ease||1-Math.abs(turn)>1.5e-5*b.ease*b.ease){b.still=0;b.mark=[...b.p,...b.q]}else b.still+=TICK;b.ease=this.pull?.b===b?1:Math.min(6,b.ease+TICK*.5)}
  // sleep only on something, and only when every touching tool is quiet as well
  if(!this.noSleep)for(const b of act)if(b.still>.6&&list.some(c=>(c.A===b||c.B===b)&&c.pts.some(q=>q.j+q.js>0))&&!list.some(c=>{const o=c.A===b?c.B:c.B===b?c.A:null;return o&&o.kind===1&&!o.asleep&&o.still<.3})){b.asleep=true;b.v.fill(0);b.w.fill(0)}}
 solve(list,bias){
  for(const c of list){const {A,B,n,t,u,mu}=c,flat=c.spring?c.spring[1]:0,av=A.v,aw=A.w,bv=B.v,bw=B.w,nx=n[0],ny=n[1],nz=n[2];
   for(const q of c.pts){
    let x=bv[0]+bw[1]*q.bz-bw[2]*q.by-av[0]-aw[1]*q.az+aw[2]*q.ay,y=bv[1]+bw[2]*q.bx-bw[0]*q.bz-av[1]-aw[2]*q.ax+aw[0]*q.az,z=bv[2]+bw[0]*q.by-bw[1]*q.bx-av[2]-aw[0]*q.ay+aw[1]*q.ax;
    const a=A.dp,b=B.dp,r=A.dr,s=B.dr;let sep=q.s+SLOP+nx*(b[0]+s[1]*q.bz-s[2]*q.by-a[0]-r[1]*q.az+r[2]*q.ay)+ny*(b[1]+s[2]*q.bx-s[0]*q.bz-a[1]-r[2]*q.ax+r[0]*q.az)+nz*(b[2]+s[0]*q.by-s[1]*q.bx-a[2]-r[0]*q.ay+r[1]*q.ax);
    if(flat){const js=Math.max(0,q.js-(x*nx+y*ny+z*nz+q.b*sep+q.g*q.js)*(q.m>0?1/(1/q.m+q.g):0)),d=js-q.js;q.js=js;sep+=flat;
     if(d){push(A,q.ax,q.ay,q.az,-d*nx,-d*ny,-d*nz);push(B,q.bx,q.by,q.bz,d*nx,d*ny,d*nz);x=bv[0]+bw[1]*q.bz-bw[2]*q.by-av[0]-aw[1]*q.az+aw[2]*q.ay;y=bv[1]+bw[2]*q.bx-bw[0]*q.bz-av[1]-aw[2]*q.ax+aw[0]*q.az;z=bv[2]+bw[0]*q.by-bw[1]*q.bx-av[2]-aw[0]*q.ay+aw[1]*q.ax}}
    let e=0,ms=1,is=0;if(sep>0)e=sep/H;else if(bias){e=Math.max(CS.rate*sep,-2);ms=CS.mass;is=CS.imp}
    const j=Math.max(0,q.j-q.m*ms*(x*nx+y*ny+z*nz+e)-is*q.j),d=j-q.j;q.j=j;
    if(d){push(A,q.ax,q.ay,q.az,-d*nx,-d*ny,-d*nz);push(B,q.bx,q.by,q.bz,d*nx,d*ny,d*nz)}
    x=bv[0]+bw[1]*q.bz-bw[2]*q.by-av[0]-aw[1]*q.az+aw[2]*q.ay;y=bv[1]+bw[2]*q.bx-bw[0]*q.bz-av[1]-aw[2]*q.ax+aw[0]*q.az;z=bv[2]+bw[0]*q.by-bw[1]*q.bx-av[2]-aw[0]*q.ay+aw[1]*q.ax;
    let j1=q.j1-q.m1*(x*t[0]+y*t[1]+z*t[2]),j2=q.j2-q.m2*(x*u[0]+y*u[1]+z*u[2]);const l=Math.hypot(j1,j2),mx=mu*(q.j+q.js);if(l>mx){const k=l>0?mx/l:0;j1*=k;j2*=k}
    const d1=j1-q.j1,d2=j2-q.j2;q.j1=j1;q.j2=j2;if(d1||d2){const X=d1*t[0]+d2*u[0],Y=d1*t[1]+d2*u[1],Z=d1*t[2]+d2*u[2];push(A,q.ax,q.ay,q.az,-X,-Y,-Z);push(B,q.bx,q.by,q.bz,X,Y,Z)}}}}
}
World.PULL_DOOR=45;World.PULL=16; // newtons, the most the pointer can pull a tool with; light tools get less, so that they are not forced into walls

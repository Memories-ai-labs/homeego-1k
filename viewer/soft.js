// Flexible ends of the tools: yarn and bristles. Each tool has a few guide strands (chains of points held at the head) that are simulated;
// the many strands on screen are blended from their nearest guides in the vertex shader. All stiffness values are estimates.
const G=9.81;
export class Soft{
 constructor(body,world,d){this.b=body;this.w=world;this.d=d;this.K=d.K;this.N=d.g.length/3;this.guides=this.N/d.K;this.g=Float64Array.from(d.g);
  this.X=new Float64Array(3*this.N);this.O=new Float64Array(3*this.N);this.T=new Float64Array(3*this.N);this.S=new Float64Array(3*this.N);this.len=new Float64Array(this.N);const g=this.g;
  for(let i=0;i<this.N;i++)if(i%this.K)this.len[i]=Math.hypot(g[3*i]-g[3*i-3],g[3*i+1]-g[3*i-2],g[3*i+2]-g[3*i-1]);
  this.brush=d.kind==="brush";this.r=this.brush?.002:.006;this.mu=this.brush?.35:.5;this.awake=false;this.still=0;this.box=new Float64Array(6);
  // neighbouring guides of a yarn head keep a little room between them
  this.pairs=[];if(!this.brush)for(let v=0;v<d.V;v++)for(let u=0;u<d.U-(d.wrap?0:1);u++)for(let k=2;k<d.K;k++){const a=(v*d.U+u)*d.K+k,b=(v*d.U+(u+1)%d.U)*d.K+k;this.pairs.push(a,b)}
  this.reset(body.data.rest)}
 target(){const b=this.b,R=b.R,c=b.com,g=this.g,T=this.T,px=b.p[0]-R[0]*c[0]-R[1]*c[1]-R[2]*c[2],py=b.p[1]-R[3]*c[0]-R[4]*c[1]-R[5]*c[2],pz=b.p[2]-R[6]*c[0]-R[7]*c[1]-R[8]*c[2];
  for(let i=0;i<g.length;i+=3){const x=g[i],y=g[i+1],z=g[i+2];T[i]=px+R[0]*x+R[1]*y+R[2]*z;T[i+1]=py+R[3]*x+R[4]*y+R[5]*z;T[i+2]=pz+R[6]*x+R[7]*y+R[8]*z}}
 reset(rest){this.target();this.S.set(this.T);this.X.set(rest||this.T);this.O.set(this.X);this.age=0} // rest: strand points that settled in the start pose
 wake(){this.awake=true;this.still=0;this.age=0}
 settle(n=360){this.reset();this.wake();for(let i=0;i<n;i++)this.tick(1/120);this.awake=false}
 near(){const X=this.X,w=this.w,B=this.box,m=.03;B[0]=B[1]=B[2]=1e9;B[3]=B[4]=B[5]=-1e9;for(let i=0;i<X.length;i+=3)for(let k=0;k<3;k++){const v=X[i+k];if(v<B[k])B[k]=v;if(v>B[k+3])B[k+3]=v}
  const out=[];w.tag++;for(let x=Math.floor((B[0]-m)/.4);x<=Math.floor((B[3]+m)/.4);x++)for(let y=Math.floor((B[1]-m)/.4);y<=Math.floor((B[4]+m)/.4);y++)for(const k of w.grid.get(x*1000+y)||[])if(w.stamp[k]!==w.tag){w.stamp[k]=w.tag;const f=w.fixed[k];if(f.hi[2]>w.floor+.004&&this.hit(f,m))out.push(f)}
  for(const d of w.doors)if(this.hit(d,m))for(const s of d.shapes)if(this.hit(s,m))out.push(s);return out}
 hit(f,m){const B=this.box;return f.lo[0]<B[3]+m&&f.hi[0]>B[0]-m&&f.lo[1]<B[4]+m&&f.hi[1]>B[1]-m&&f.lo[2]<B[5]+m&&f.hi[2]>B[2]-m}
 // push points out of boxes; what they may slide while touching is limited by friction
 collide(list){const {X,O,K,r,mu}=this,fl=this.w.floor+r;
  for(let i=0;i<X.length;i+=3)if(i/3%K&&X[i+2]<fl){const p=fl-X[i+2],tx=X[i]-O[i],ty=X[i+1]-O[i+1],t=Math.hypot(tx,ty),k=t<2.5e-4?1:Math.min(1,mu*p/t);X[i+2]=fl;X[i]-=tx*k;X[i+1]-=ty*k}
  for(const f of list){const n=f.faces.length,lo=f.lo,hi=f.hi,wn=f.wn,wv=f.wv;
   for(let i=0;i<X.length;i+=3){if(i/3%K===0)continue;const x=X[i],y=X[i+1],z=X[i+2];if(x<lo[0]-r||x>hi[0]+r||y<lo[1]-r||y>hi[1]+r||z<lo[2]-r||z>hi[2]+r)continue;
    let best=-1e9,id=0;for(let k=0;k<n;k++){const a=3*f.faces[k][0],s=(x-wv[a])*wn[3*k]+(y-wv[a+1])*wn[3*k+1]+(z-wv[a+2])*wn[3*k+2]-r;if(s>best){best=s;id=k;if(s>=0)break}}
    if(best>=0)continue;
    // leave through the face the point came from, so that a fast point does not pop out on the far side
    let was=-1e9;for(let k=0;k<n;k++){const a=3*f.faces[k][0],s=(O[i]-wv[a])*wn[3*k]+(O[i+1]-wv[a+1])*wn[3*k+1]+(O[i+2]-wv[a+2])*wn[3*k+2]-r;if(s>was&&s>-.004){was=s;if(s>.0005||id!==k){const q=(x-wv[a])*wn[3*k]+(y-wv[a+1])*wn[3*k+1]+(z-wv[a+2])*wn[3*k+2]-r;if(q<0&&s>0){id=k;best=q}}}}
    const nx=wn[3*id],ny=wn[3*id+1],nz=wn[3*id+2],p=-best;X[i]+=nx*p;X[i+1]+=ny*p;X[i+2]+=nz*p;
    const dx=X[i]-O[i],dy=X[i+1]-O[i+1],dz=X[i+2]-O[i+2],dn=dx*nx+dy*ny+dz*nz,tx=dx-dn*nx,ty=dy-dn*ny,tz=dz-dn*nz,t=Math.hypot(tx,ty,tz),k=t<2.5e-4?1:Math.min(1,mu*p/t);X[i]-=tx*k;X[i+1]-=ty*k;X[i+2]-=tz*k}}}
 lengths(first){const {X,K,len}=this;for(let i=1;i<this.N;i++){const k=i%K;if(!k)continue;const a=3*i-3,b=3*i,x=X[b]-X[a],y=X[b+1]-X[a+1],z=X[b+2]-X[a+2],l=Math.hypot(x,y,z)||1e-9,e=(l-len[i])/l,h=k===1||first?0:.5;
   if(h){X[a]+=x*e*h;X[a+1]+=y*e*h;X[a+2]+=z*e*h}const q=e*(1-h);X[b]-=x*q;X[b+1]-=y*q;X[b+2]-=z*q}}
 tick(h){const {X,O,T,S,K,brush}=this,hold=this.d.hold;S.set(T);this.target();const list=this.near(),drag=brush?.22:Math.min(.3,.022+.06*this.age),max=4*h;
  for(let i=0;i<X.length;i+=3){const k=i/3%K;if(!k){for(let c=0;c<3;c++){O[i+c]=X[i+c];X[i+c]=T[i+c]}continue}
   let vx=X[i]-O[i],vy=X[i+1]-O[i+1],vz=X[i+2]-O[i+2];const gx=T[i]-S[i],gy=T[i+1]-S[i+1],gz=T[i+2]-S[i+2];
   vx+=(gx-vx)*drag;vy+=(gy-vy)*drag;vz+=(gz-vz)*drag-G*h*h;const v=Math.hypot(vx,vy,vz);if(v>max){vx*=max/v;vy*=max/v;vz*=max/v}
   O[i]=X[i];O[i+1]=X[i+1];O[i+2]=X[i+2];X[i]+=vx;X[i+1]+=vy;X[i+2]+=vz;
   const s=brush?hold[0]:hold[k-1]||0;if(s){X[i]+=(T[i]-X[i])*s;X[i+1]+=(T[i+1]-X[i+1])*s;X[i+2]+=(T[i+2]-X[i+2])*s}
   if(!brush&&k>1){const a=i-3,b=i-6;for(let c=0;c<3;c++)X[i+c]+=(2*X[a+c]-X[b+c]-X[i+c])*.012}}
  const P=this.pairs;for(let q=0;q<P.length;q+=2){const a=3*P[q],b=3*P[q+1],x=X[b]-X[a],y=X[b+1]-X[a+1],z=X[b+2]-X[a+2],l=Math.hypot(x,y,z)||1e-6,m=.011;if(l<m){const e=(m-l)/l*.12;X[a]-=x*e;X[a+1]-=y*e;X[a+2]-=z*e;X[b]+=x*e;X[b+1]+=y*e;X[b+2]+=z*e}}
  if(this.d.pole)this.offPole();
  for(let n=0;n<4;n++){this.lengths(false);this.collide(list)}this.lengths(true);
  const fl=this.w.floor+this.r*.5;for(let i=5;i<X.length;i+=3)if((i-2)/3%K&&X[i]<fl)X[i]=fl;
  // rest: no point moves
  let mv=0;for(let i=0;i<X.length;i++)mv=Math.max(mv,Math.abs(X[i]-O[i]));this.move=mv;this.age+=h;
  const quiet=this.b.asleep||this.b.held;if(quiet&&(mv<6e-5||this.age>1.5&&mv<4e-4||this.age>3))this.still+=h;else this.still=0;let go=0;for(let i=0;i<T.length;i+=3*K)go=Math.max(go,Math.abs(T[i]-S[i]),Math.abs(T[i+1]-S[i+1]),Math.abs(T[i+2]-S[i+2]));if(go>4e-5)this.age=0;   // age: seconds since the head last moved
  if(this.still>.35&&!this.w.noSleep){this.awake=false;O.set(X)}}
 // yarn does not hang through the own pole
 offPole(){const b=this.b,R=b.R,c=b.com,X=this.X,p=this.d.pole,at=(x,y,z)=>[0,1,2].map(i=>b.p[i]+R[3*i]*(x-c[0])+R[3*i+1]*(y-c[1])+R[3*i+2]*(z-c[2])),A=at(p[0],p[1],p[2]),B=at(p[3],p[4],p[5]),ux=B[0]-A[0],uy=B[1]-A[1],uz=B[2]-A[2],L=ux*ux+uy*uy+uz*uz,r=.018;
  for(let i=0;i<X.length;i+=3){if(i/3%this.K<2)continue;const t=((X[i]-A[0])*ux+(X[i+1]-A[1])*uy+(X[i+2]-A[2])*uz)/L;if(t<0||t>1)continue;const x=X[i]-A[0]-t*ux,y=X[i+1]-A[1]-t*uy,z=X[i+2]-A[2]-t*uz,l=Math.hypot(x,y,z);if(l<r&&l>1e-6){const e=(r-l)/l;X[i]+=x*e;X[i+1]+=y*e;X[i+2]+=z*e}}}
 // middle line and half width of the flexible part, for picking and for the contact shadow
 bulk(){const X=this.X,n=this.guides;let a=[0,0,0],b=[0,0,0];for(let i=0;i<n;i++)for(let c=0;c<3;c++){a[c]+=X[3*i*this.K+c]/n;b[c]+=X[3*(i*this.K+this.K-1)+c]/n}
  let r=0;for(let i=0;i<n;i++){const k=3*(i*this.K+this.K-1);r+=Math.hypot(X[k]-b[0],X[k+1]-b[1],X[k+2]-b[2])/n}return {a,b,r}}
}

// ---------- the strands on screen ----------
function rnd(seed){let s=seed;return()=>{s=(s*1664525+1013904223)>>>0;return s/4294967296}}
const mix=(a,b,t)=>a.map((v,i)=>v+(b[i]-v)*t);
const LOOK={ // linear colours sampled from the reconstructed models
 spin:{base:[.115,.095,.104],vary:.45,band:[.42,.59,.28],at:[.38,.45,.76,.83]},
 cord:{base:[.014,.012,.013],vary:.3,other:[.42,.39,.39],turns:9},
 broom:{base:[.045,.043,.04],vary:.6},brown:{base:[.05,.036,.03],vary:.5},dark:{base:[.022,.018,.013],vary:.6}};
export function strands(d,small){
 const R=rnd(7),n=Math.round(d.n*(small?.6:1)),S=d.sides,Q=d.seg,look=LOOK[d.look],per=(Q+1)*S+1,NV=n*per,pos=new Float32Array(NV*3),nor=new Float32Array(NV*3),bind=new Float32Array(NV*4),dir=new Float32Array(NV*3),off=new Float32Array(NV*4),tint=new Float32Array(NV*3),idx=new Uint32Array(n*(Q*S*6+S*3));
 const g=d.g,K=d.K,U=d.U,at=(u,v,k)=>{const i=3*((v*U+u)*K+k);return [g[i],g[i+1],g[i+2]]},wide=small?1.3:1;let p=0,q=0;
 for(let s=0;s<n;s++){
  const fu=d.wrap?R()*U:R()*(U-1.0001),u0=Math.floor(fu)%U,u1=(u0+1)%U,wu=fu-Math.floor(fu),wv=R(),cut=1-(d.kind==="brush"?.05:.16)*R(),phase=R()*6.283,tone=1+look.vary*(R()-.5)*2,layer=R();
  const line=k=>mix(mix(at(u0,0,k),at(u1,0,k),wu),mix(at(u0,1,k),at(u1,1,k),wu),wv),A=line(0),B=line(Math.min(K-1,2)),D=[B[0]-A[0],B[1]-A[1],B[2]-A[2]],l=Math.hypot(...D);D[0]/=l;D[1]/=l;D[2]/=l;
  let e=Math.abs(D[2])<.8?[-D[1],D[0],0]:[0,-D[2],D[1]];const m=Math.hypot(...e);e=e.map(x=>x/m);const f=[D[1]*e[2]-D[2]*e[1],D[2]*e[0]-D[0]*e[2],D[0]*e[1]-D[1]*e[0]],ja=(R()-.5)*2*d.jit,jb=(R()-.5)*2*d.jit,first=p;
  for(let k=0;k<=Q+1;k++){const tip=k===Q+1,t=Math.min(1,k/Q)*cut,wave=d.kind==="brush"?0:.0035*Math.sin(phase+t*8),x=ja*t+wave,y=jb*t+(d.kind==="brush"?0:.0035*Math.cos(phase*1.7+t*7)),rad=d.r*wide*(d.kind==="brush"?1-.45*t:.85+.15*Math.sin(3.14*t));
   for(let i=0;i<(tip?1:S);i++){const a=i/S*6.283+(look.turns?t*look.turns*1.2:0),c=Math.cos(a),z=Math.sin(a),h=tip?0:rad;
    for(let j=0;j<3;j++){const o=e[j]*(x+c*h)+f[j]*(y+z*h);pos[3*p+j]=A[j]+o;off[4*p+j]=o;nor[3*p+j]=tip?D[j]:e[j]*c+f[j]*z;dir[3*p+j]=D[j]}
    off[4*p+3]=d.kind==="brush"?.001:.003+layer*.016;bind[4*p]=u0+(u1===0&&d.wrap?.5:0);bind[4*p+1]=wu;bind[4*p+2]=wv;bind[4*p+3]=t;
    let col=look.base,sh=tone*(d.kind==="brush"?.45+.55*t:.35+.65*Math.min(1,t*2.2));if(look.at&&(t>look.at[0]&&t<look.at[1]||t>look.at[2]&&t<look.at[3]))col=look.band;if(look.other&&(k+s)%3===0)col=look.other;
    for(let j=0;j<3;j++)tint[3*p+j]=col[j]*sh;p++}}
  for(let k=0;k<Q;k++)for(let i=0;i<S;i++){const a=first+k*S+i,b=first+k*S+(i+1)%S;idx[q++]=a;idx[q++]=b;idx[q++]=a+S;idx[q++]=b;idx[q++]=b+S;idx[q++]=a+S}
  for(let i=0;i<S;i++){idx[q++]=first+Q*S+i;idx[q++]=first+Q*S+(i+1)%S;idx[q++]=first+(Q+1)*S}}
 return {pos,nor,bind,dir,off,tint,idx}}

// vertex shader part: blend four guides (two along the head, two rows), smooth along the strand, turn the strand's cross-section with it
export const SOFT_VS=(d)=>`
attribute vec4 bind, off;
attribute vec3 dir0, tint0;
varying vec3 tint;
uniform vec3 guide[${d.g.length/3}];
uniform float ground;
vec3 G(int c,int k){return guide[c*${d.K}+k];}
vec3 curve(int c,float t,out vec3 tan){
 float x=t*${(d.K-1).toFixed(1)};int k=int(min(floor(x),${(d.K-2).toFixed(1)}));float f=x-float(k);
 vec3 b=G(c,k),e=G(c,k+1),a=k>0?G(c,k-1):2.*b-e,g=k<${d.K-2}?G(c,k+2):2.*e-b;
 vec3 m=.5*(e-a),n=.5*(g-b);float s=f*f,u=s*f;
 tan=(6.*s-6.*f)*b+(3.*s-4.*f+1.)*m+(6.*f-6.*s)*e+(3.*s-2.*f)*n;
 return (2.*u-3.*s+1.)*b+(u-2.*s+f)*m+(3.*s-2.*u)*e+(u-s)*n;
}
vec3 turn(vec3 a,vec3 b,vec3 v){ // smallest rotation from a to b, applied to v
 float c=dot(a,b);if(c<-.98)return v;vec3 x=cross(a,b);return v+cross(x,v)+cross(x,cross(x,v))/(1.+c);
}
void bend(out vec3 P,out vec3 N){
 int u0=int(floor(bind.x)),u1=int(mod(float(u0)+1.,${d.U.toFixed(1)})),r=${d.U};
 vec3 t0,t1,t2,t3;
 vec3 p=mix(mix(curve(u0,bind.w,t0),curve(u1,bind.w,t1),bind.y),mix(curve(u0+r,bind.w,t2),curve(u1+r,bind.w,t3),bind.y),bind.z);
 vec3 D=normalize(mix(mix(t0,t1,bind.y),mix(t2,t3,bind.y),bind.z)+vec3(0.,0.,1e-6)),d0=normalize(mat3(modelMatrix)*dir0);
 P=p+turn(d0,D,mat3(modelMatrix)*off.xyz);N=turn(d0,D,mat3(modelMatrix)*normal);
 P.z=max(P.z,ground+off.w*min(1.,bind.w*3.));tint=tint0;
}`;

// Offline, right-handed scene (millimetres): X forward, Y left, Z up.
// This is a pose illustration, not collision detection or a hardware kinematics model.
(() => {
  "use strict";
  const {sin, cos, sqrt, min, max, floor, ceil, PI, hypot} = Math;
  const rad = PI / 180, X = [1,0,0], Y = [0,1,0], Z = [0,0,1], O = [0,0,0];
  const mul = (a,t) => [a[0]*t,a[1]*t,a[2]*t];
  const add = (a,b) => [a[0]+b[0],a[1]+b[1],a[2]+b[2]];
  const sub = (a,b) => [a[0]-b[0],a[1]-b[1],a[2]-b[2]];
  const dot = (a,b) => a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
  const cross = (a,b) => [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
  const unit = a => mul(a,1/hypot(...a));
  function rotate([x,y,z],roll,pitch,yaw) {
    const b = y*cos(roll)-z*sin(roll), c=y*sin(roll)+z*cos(roll);
    const d=x*cos(pitch)+c*sin(pitch), e=c*cos(pitch)-x*sin(pitch);
    return [d*cos(yaw)-b*sin(yaw), d*sin(yaw)+b*cos(yaw), e];
  }
  const world = [O,X,Y,Z];
  function vector(f,[x,y,z]) {
    return [1,2,3].map((_,i)=>x*f[1][i]+y*f[2][i]+z*f[3][i]);
  }
  const point = (f,p) => add(f[0],vector(f,p));
  function frame(f,p,r=0,b=0,h=0) {
    return [point(f,p), ...[X,Y,Z].map(a=>vector(f,rotate(a,r*rad,b*rad,h*rad)))];
  }
  function along(a,b,up=Z) {
    const axis=unit(sub(b,a)), y=unit(cross(Math.abs(dot(axis,up))>.99 ? X : up,axis));
    return [a,axis,y,cross(axis,y)];
  }

  const palette=[];
  function mat(rgb,reflect=0) {
    return palette.push([rgb>>16, (rgb>>8)&255, rgb&255, reflect])-1;
  }
  const pearl=mat(0xe2e6e6,.35), porcelain=mat(0xf7f6ed,.24), gray=mat(0x9ba8b2,.38);
  const metal=mat(0x82939e,1), silver=mat(0xb4c1cb,1), dark=mat(0x303841,.34);
  const graphite=mat(0x202832,.24), black=mat(0x11171f,.12), rubber=mat(0x202125);
  const orange=mat(0xf56c25,.2), light=mat(0x51e4e2), yellow=mat(0xffbe42,.25);
  const wood=mat(0xc08a5a,.16), desk=mat(0xa47e5c,.18), slate=mat(0x344655,.1);
  const wall=mat(0x455362), floorMat=mat(0x39414b), panel=mat(0x637783,.12), tray=mat(0x27657a,.24);
  const grip=mat(0x495668,.53), fastener=mat(0x65707a,.83);
  // Indexed triangle meshes. Store position, normal and finish once at each vertex.
  function mesh() { return {v:[],t:[]}; }
  let m=mesh();
  function vertex(p,n,id) { return m.v.push(p[0],p[1],p[2],n[0],n[1],n[2],id)/7-1; }
  function bridge(start,n) {
    for (let i=0;i<n;i++) {
      const a=start+i, b=start+(i+1)%n;
      m.t.push(a,b,a+n,b,b+n,a+n);
    }
  }
  function cap(start,n,axis,id) {
    const k=m.v.length/7;
    for(let i=0;i<n;i++) {
      const j=(start+i)*7;
      vertex([m.v[j],m.v[j+1],m.v[j+2]],axis,id);
      if(i>1) m.t.push(k,k+i-1,k+i);
    }
  }
  // Lathed collars, tapering shells and joint hubs. Profile entries are [offset,radius].
  function lathe(f,profile,id,n=24) {
    const a=f[1], dirs=[];
    for (let i=0;i<n;i++) {
      const t=i*2*PI/n;
      dirs.push(add(mul(f[2],cos(t)),mul(f[3],sin(t))));
    }
    const start=m.v.length/7;
    for (let k=0;k<profile.length;k++) {
      const [x,r]=profile[k], [x0,r0]=profile[max(0,k-1)], [x1,r1]=profile[min(k+1,profile.length-1)];
      const slope=(r0-r1)/(x1-x0), center=add(f[0],mul(a,x));
      for (const d of dirs) vertex(add(center,mul(d,r)),unit(add(d,mul(a,slope))),id);
      if(k) bridge(start+(k-1)*n,n);
    }
    cap(start,n,mul(a,-1),id);
    cap(start+n*(profile.length-1),n,a,id);
  }
  function rod(f,a,b,r,id,bevel=0,n=20) {
    const d=hypot(...sub(a,b)), u=along(point(f,a),point(f,b));
    const e=min(bevel,d*.4,r*.5);
    lathe(u,e?[[0,r-e],[e,r],[d-e,r],[d,r-e]]:[[0,r],[d,r]],id,n);
  }
  function band(f,x,end,r,id,bevel=0,n=28) {
    rod(f,[x,0,0],[end,0,0],r,id,bevel,n);
  }
  // Rounded YZ profile with chamfered end caps. Small fasteners use low-sided lathes.
  function box(f,p,size,id,r=0,b=0) {
    const [a,h,d]=size.map(x=>x*.5);
    if(!r) {
      for (let k=0;k<3;k++) {
        const s=(k+1)%3,t=(k+2)%3;
        for (const dir of [-1,1]) {
          const base=m.v.length/7;
          for(const [i,j] of [[-1,-1],[-1,1],[1,1],[1,-1]]) {
            const q=p.slice();
            q[k]+=size[k]*dir*.5; q[s]+=size[s]*i*.5; q[t]+=size[t]*j*.5;
            vertex(point(f,q),mul(f[k+1],dir),id);
          }
          m.t.push(base,base+1,base+2,base,base+2,base+3);
        }
      }
      return;
    }
    const radius=min(h,d,r), chamfer=min(b,a*.48,radius*.95);
    const count=radius<5 ? 2 : 4, n=(count+1)*4;
    const base=m.v.length/7;
    for(const [x,e,ax] of (chamfer? [[-a,chamfer,-1],[-a+chamfer,0,0],[a-chamfer,0,0],[a,chamfer,1]]:[[-a,0,0],[a,0,0]])) {
      for(let k=0;k<4;k++) {
        const y=(k===1||k===2?-1:1)*(h-radius), z=(k<2?1:-1)*(d-radius);
        for(let i=0;i<=count;i++) {
          const phi=(k+i/count)*PI/2, c=cos(phi),s=sin(phi);
          const q=[x,y+c*(radius-e),z+s*(radius-e)];
          vertex(point(f,add(q,p)),vector(f,unit([ax,c,s])),id);
        }
      }
      const last=m.v.length/7-n;
      if(last!==base) bridge(last-n,n);
    }
    cap(base,n,mul(f[1],-1),id);
    cap(m.v.length/7-2*n,n,f[1],id);
  }
  function bolt(f,p,dir,r=3) {
    const loc=along(point(f,p),point(f,add(p,dir)));
    band(loc,-.7,1,r,fastener,0,10);
    band(loc,1,1.2,r*.49,black,0,6);
  }
  function wire(f,path,r,id) {
    for(let i=1;i<path.length;i++) rod(f,path[i-1],path[i],r,id,0,8);
  }

  function workcell() {
    box(world,[440,0,-648],[1800,2250,48],floorMat);
    box(world,[1180,0,100],[60,2360,2120],wall);
    for (const side of [-1,1]) box(world,[300,side*1440,0],[1800,50,2400],wall);
    // Low plinth, vertical louvers and a brushed equipment rail.
    box(world,[-538,-16,5],[30,2850,1990],wall);
    for (let i=-5;i<=5;i++) {
      box(world,[-510,200*i,50],[18,15,1720],dark);
      box(world,[-501,200*i+5,50],[3,2,1520],panel);
    }
    for (let i=-2;i<=2;i++) {
      box(world,[846+i*120,1405,440],[60,34,390],panel);
      box(world,[846+i*120,1383,440],[53,13,356],dark);
    }
    box(world,[846,1380,250],[608,34,32],graphite);
    for(let i=-4;i<=4;i++) {
      box(world,[1147,270*i,190],[10,5,2000],graphite);
      box(world,[1141,270*i-4,190],[4,2,2000],panel);
    }
    for(const z of [-110,530,742]) {
      box(world,[1110,0,z],[90,2300,43],dark);
      box(world,[1063,0,z+12],[5,2300,3],metal);
    }
    for(const y of [-698,698]) {
      box(world,[950,y,180],[50,50,1420],dark);
      box(world,[927,y,180],[10,25,1420],graphite);
      for(const z of [50,182,315,445,577]) bolt(world,[918,y,z],[-1,0,0],6);
      for(const x of [228,862]) {
        box(world,[x,y,-307],[68,68,621],dark,6,2);
        box(world,[x,y,-600],[82,82,48],black,4,2);
      }
    }
    box(world,[548,0,-34],[748,1540,35],dark,6,2);
    box(world,[548,0,-14],[756,1550,28],desk,5,2);
    box(world,[174,0,-14],[9,1542,8],wood);
    // Recessed non-slip work mat, indexing corners and two metal edge rails.
    box(world,[532,0,1],[684,1440,4],slate,2,1);
    for (const sign of [-1,1]) {
      box(world,[525,sign*734,3],[678,14,7],metal);
      for(const x of [210,520,840]) bolt(world,[x,sign*734,6],Z,3);
      for(const x of [260,804]) {
        box(world,[x,sign*308,3.5],[6,54,1],yellow);
        box(world,[x+(x<400?22:-22),sign*332,3.5],[50,6,1],yellow);
      }
    }
    // Cabinet: dark folded frame and two inset, book-matched drawer fronts.
    const unit=frame(world,[556,0,0]);
    box(unit,[167,0,184],[327,552,344],graphite,13,4);
    box(unit,[176,0,364],[365,566,26],gray,7,3);
    box(unit,[176,0,378],[351,550,4],slate,2,1);
    box(unit,[172,0,10],[344,548,14],dark,4,2);
    for (const sign of [-1,1]) {
      box(unit,[153,sign*271,185],[320,12,336],gray,5,2);
      box(unit,[167,sign*278,180],[217,3,209],panel);
      for(const x of [69,266]) for(const z of [87,273]) bolt(unit,[x,sign*280,z],[0,sign,0],4);
      for (const x of [22,318]) bolt(unit,[x,sign*252,380],Z,4);
    }
    for (const z of [100,266]) {
      box(unit,[0,0,z],[27,522,158],wood,7,3);
      for(const side of [-1,1]) {
        const y=side*114;
        rod(unit,[-13,y,z],[-20,y,z],20,black,1);
        rod(unit,[-20,y,z],[-49,y,z],12,metal,1);
        rod(unit,[-20,y,z],[-23,y,z],16,silver,1);
        rod(unit,[-49,side*104,z],[-49,side*134,z],14,silver,2,28);
        rod(unit,[-49,side*98,z],[-49,side*104,z],14,orange,1);
        bolt(unit,[-49,side*134,z],[0,side,0],7);
      }
      rod(unit,[-49,-99,z],[-49,99,z],13.7,grip,1,32);
      box(unit,[-14,-221,z+42],[2,49,22],dark,3,1);
      for (let j=0;j<(z>200?1:2);j++) box(unit,[-15.4,-235+9*j,z+42],[1,5,12],orange);
      bolt(unit,[-15,-204,z+42],[-1,0,0],2);
    }
    // A compact parts case and a divided tray on the right of the work area.
    const kit=frame(world,[693,-478,3],0,0,-7);
    box(kit,[0,0,37],[202,275,71],dark,14,7);
    box(kit,[0,0,71],[208,282,15],black,6,3);
    box(kit,[0,0,93],[204,277,34],orange,11,5);
    for(const y of [-97,97]) {
      box(kit,[-105,y,71],[15,38,52],graphite,7,2);
      box(kit,[-114,y,74],[5,26,17],metal,3,1);
      for (const x of [-75,77]) box(kit,[x,y,110],[20,72,8],orange,3,1);
    }
    for(let i=-2;i<=2;i++) box(kit,[27,i*33,111],[108,8,7],orange,3,1);
    box(kit,[-93,0,61],[13,97,20],black,6,2);
    for(const y of [-49,49]) box(kit,[-124,y,57],[57,14,18],dark,4,2);
    box(kit,[-150,0,57],[17,112,18],black,5,3);
    const bin=frame(world,[337,-456,4],0,0,8);
    box(bin,[0,0,5],[180,230,10],tray,4,1);
    for(const s of [-1,1]) {
      box(bin,[s*86,0,25],[8,228,42],tray,4,1);
      box(bin,[0,s*111,25],[180,8,42],tray,3,1);
    }
    box(bin,[0,7,22],[170,7,33],tray,3);
    for(const [x,y] of [[36,-40],[-27,-64],[-42,57],[22,66]]) {
      rod(bin,[x,y,10],[x,y,32],21,metal,0,6);
      rod(bin,[x,y,32],[x,y,32.5],12,black,0,16);
    }
    const rail=frame(world,[634,461,3],0,0,3);
    box(rail,[0,0,43],[237,220,86],dark,10,3);
    box(rail,[0,0,88],[244,225,8],gray,4,1);
    for (let i=-1;i<2;i++) for(let j=-1;j<2;j++) {
      rod(rail,[i*68,j*60,91],[i*68,j*60,102],21,black,2,16);
      rod(rail,[i*68,j*60,101],[i*68,j*60,113+i*5],16,metal,2,16);
    }
    return m;
  }
  const environment=workcell();
  function pivot(f,pos,axis,r,depth,id) {
    const q=along(point(f,pos),point(f,add(pos,axis)));
    const l=depth/2;
    band(q,-l,l,r,id,r*.15,24);
    for(const sign of [-1,1]) {
      const face=frame(q,[sign*l,0,0],0,0,sign<0?180:0);
      band(face,-2,2,r*.80,black,1,20);
      band(face,2,3.6,r*.59,metal,.5,20);
      band(face,3.6,4.2,r*.27,graphite,0,6);
      if(r>30) {
        for(let j=0;j<6;j++) bolt(face,[2, r*.69*sin(j*PI/3), r*.69*cos(j*PI/3)],X,2.4);
        box(face,[3.8,0,r*.43],[1,3,r*.22],orange);
      }
    }
  }
  function link(a,b,r,gap1,gap2) {
    const u=along(a,b), l=hypot(...sub(a,b)), end=l-gap2;
    band(u,0,l,r*.66,graphite,3);
    if(end-gap1<45) return;
    lathe(u,[[gap1,r*.76],[gap1+6,r*.94],[gap1+16,r],[end-21,r*.82],[end-7,r*.77],[end,r*.65]],pearl);
    band(u,end-10,end-5,r*.78,dark);
    band(u,gap1+15,gap1+22,r*1.01,orange,1);

    const length=end-gap1;
    for(const sign of [-1,1]) {
      const side=frame(u,[gap1+length*.44,sign*r*.98,0],0,0,sign>0?-5:5);
      box(side,[0,0,0],[length*.48,10,r*.46],dark,2,1);
      for(const x of [-1,1]) bolt(side,[x*length*.18,sign*5,0],[0,sign,0],2.5);
      box(side,[0,sign*5.2,0],[length*.23,1.2,4],metal);
      box(side,[-length*.095,sign*5.9,0],[length*.045,.8,4],orange);
    }
  }
  function finger(f,y,base,tip,middle) {
    const length=middle?56:49;
    const root=frame(f,[64,y,18],0,base,0);
    pivot(root,O,Y,14,24,graphite);
    box(root,[length/2,0,0],[length-8,21,22],dark,7,3);
    box(root,[length/2,0,8],[length-13,23,13],pearl,5,2);
    box(root,[length/2,0,14.6],[length-25,8,1.5],gray);
    const end=frame(root,[length,0,0],0,tip,0);
    pivot(end,O,Y,11.6,22,grip);
    const len=middle?48:43;
    box(end,[len*.48,0,0],[len,20,19],dark,6,3);
    box(end,[len*.5,0,6.3],[len-10,21,10],pearl,4,2);
    box(end,[len-9,0,-3],[23,23,23],rubber,9,5);
    box(end,[len*.69,0,10],[5,20,4],orange,2,1);
    for(let i=0;i<4;i++) box(end,[len-4-i*6,0,-13],[3,18,4],black);
    if(middle) {
      rod(root,[3,0,-10],[length-5,0,-12],4,fastener,1,10);
      rod(end,[0,0,-8],[23,0,-10],4,fastener,1,10);
    }
  }
  function hand(f,slots) {
    const [thumb,tip,base,middle]=slots;
    band(f,-29,1,39,graphite,3);
    band(f,-27,-22,40,metal,1);
    band(f,-17,-13,40,orange,1);
    band(f,-9,-4,40,metal,1);
    box(f,[29,0,0],[65,84,68],graphite,18,7);
    box(f,[27,0,10],[57,87,59],porcelain,14,6);
    box(f,[31,0,35],[44,57,12],dark,5,2);
    box(f,[30,0,41],[26,36,2],graphite);
    for(const y of [-16,-10,-4,2,8,14]) box(f,[29,y,42.5],[20,2,2],black);
    for(const side of [-1,1]) {
      for(const x of [16,44]) bolt(f,[x,23*side,41],Z,2.2);
      box(f,[26,35*side,36],[31,5,6],orange,2,1);
    }
    const sensor=frame(f,[-43,0,41],0,0,0);
    box(sensor,[-2,0,0],[38,55,22],graphite,7,3);
    box(sensor,[0,0,10],[26,39,6],dark,3,1);
    for(const y of [-10,10]) {
      rod(sensor,[16,y,2],[21,y,2],7,metal,.5,12);
      rod(sensor,[21,y,2],[22,y,2],5,black,0,12);
    }
    box(sensor,[-6,0,13.2],[6,19,1.5],light);
    for (const side of [-1,1]) {
      const plate=frame(f,[28,side*43,8],90,0,0);
      box(plate,[0,0,0],[40,35,4],gray,2,1);
      for(const x of [-14,14]) for(const z of [-11,11]) bolt(f,[28+x,side*45,8+z],[0,side,0],2.4);
      box(f,[29,side*46,8],[18,2,7],graphite,1);
      box(f,[30,side*47,8],[11,1,3],light);
    }
    // G3 physical slots: thumb, index tip, index base, coupled middle.
    finger(f,-22,-21+base*.80,18+tip*.79,false);
    finger(f,21,-17+middle*.75,14+middle*.85,true);
    const th=frame(f,[25,-16,-29],0,42-thumb*.72,-6);
    pivot(th,O,Y,16,32,graphite);
    box(th,[37,0,0],[68,29,23],dark,9,5);
    box(th,[41,0,-7],[54,30,14],pearl,6,3);
    const pad=frame(th,[68,0,0],0,-31,0);
    box(pad,[12,0,0],[42,32,25],rubber,10,6);
    box(pad,[16,0,-10],[6,31,8],orange,3,1);
    for(let i=0;i<4;i++) box(pad,[3+i*6,0,12],[3,24,3],black);
  }

  function robot(state) {
    m=mesh();
    const [x,y,z,roll,pitch,yaw]=state.arm;
    const [waist,knee]=state.torso;
    const kneeJoint=[-182,0,-301];
    const thigh=frame(world,kneeJoint,0,12+knee,0);
    const hip=point(thigh,[0,0,340]);
    const body=frame(world,hip,0,waist,0);
    // Lumped leg and torso links illustrate relative bending without modelling a drive base.
    box(world,[-223,0,-463],[134,211,322],graphite,28,9);
    pivot(world,kneeJoint,Y,87,221,dark);
    box(thigh,[0,0,162],[135,195,285],gray,40,12);
    box(thigh,[58,0,162],[30,151,228],dark,26,7);
    pivot(body,O,Y,92,243,dark);
    box(body,[0,0,244],[182,313,383],pearl,44,18);
    box(body,[82,0,243],[45,267,306],dark,33,10);
    for (const sign of [-1,1]) {
      box(body,[11,sign*155,220],[99,12,241],gray,6,2);
      box(body,[15,sign*161,202],[59,5,175],dark);
    }
    for(let i=0;i<7;i++) box(body,[107,0,198+i*12],[5,139,5],black);
    box(body,[110,0,319],[8,98,12],light,5);
    rod(body,[0,0,409],[0,0,506],75,graphite,6);
    box(body,[32,0,547],[164,248,129],pearl,37,10);
    box(body,[109,0,548],[48,219,94],black,30,9);
    for(const y0 of [-66,66]) {
      const f=frame(body,[132,y0,549]);
      band(f,0,7,28,metal,2);
      band(f,7,12,22,graphite,2);
      band(f,12,14,14,black);
      band(f,14,15,8,tray);
    }

    // Side panel on the stereo head and a thin status lamp.
    box(body,[24,122,550],[90,9,58],gray,4,1);
    for(let i=-2;i<=2;i++) box(body,[24+i*12,128,556],[5,3,26],dark,1);
    box(body,[24,128,534],[61,3,4],light);
    for(const x of [-38,85]) bolt(body,[x,123,550],Y,4);
    const shoulder=[76,243,348];
    const armRoot=frame(body,shoulder);
    const tool=frame(body,[335+x,123+y,245+z],roll,pitch+3,yaw-28);
    const wrist=point(tool,[-54.62,0,0]);
    const a=armRoot[0], delta=sub(wrist,a);
    const dir=unit(delta), dist=hypot(...delta);
    // Two-link swivel approximation. Preserve the requested tool pose even outside the illustrative reach.
    const length=379.4, radius=hypot(115,213);
    const bow=vector(body,[-.53,.37,-1.04]);
    const outward=unit(sub(bow,mul(dir,dot(bow,dir))));
    const reach=min(length-12,max(.08*dist,(dist*dist+length*length-radius*radius)/(2*dist)));
    const bend=sqrt(max(0,length*length-reach*reach));
    const center=add(a,mul(dir,reach));
    let elbow=add(center,mul(outward,bend));
    // Rotate the elbow's swivel plane at the worktop, keeping the hand pose fixed.
    if(elbow[2]<70 && elbow[0]>124 && bend>1 && Math.abs(dir[2])<.995) {
      const side=unit(cross(Z,dir)), up=cross(dir,side);
      const q=min(1,max(-1,(70-center[2])/(bend*up[2])));
      elbow=add(center,mul(add(mul(side,sqrt(1-q*q)),mul(up,q)),bend));
    }
    rod(armRoot,[0,-105,0],O,68,dark,7);
    pivot(armRoot,O,Y,82,104,gray);
    const elbowFrame=along(a,elbow);
    link(a,elbow,55,53,38);
    pivot(elbowFrame,[hypot(...sub(elbow,a)),0,0],Y,54,92,dark);
    link(elbow,wrist,46,40,33);
    const joint=along(elbow,wrist);
    const l=hypot(...sub(wrist,elbow));
    wire(joint,[[20,-35,0],[52,-58,0],[l-40,-53,0],[l,-20,0]],5,black);
    pivot(tool,[-54.62,0,0],Y,43,73,grip);
    hand(tool,state.hand);
    return {
      head: [point(body,[181,-181,505]),point(body,[505,33,218+waist*2.05]),body[3],55],
      wrist: [point(tool,[-24,-101,86]),point(tool,[159,2,-24]),tool[3],61],
      external: [[291,1230,440],[201,18,142],Z,54],
    };
  }
  // Screen rasterizer shared by the orthographic light and the pinhole cameras.
  // Reciprocal depth is affine across a projected triangle.
  let projected=new Float64Array(0);
  function raster(mesh,cam,w,h,zbuf,attrs) {
    const {v,t}=mesh;
    const {pos,right,up,forward,scale}=cam;
    if(projected.length<v.length) projected=new Float64Array(v.length*2);
    const q=projected;
    let clipped;
    for(let i=0;i<v.length;i+=7) {
      const x=v[i]-pos[0], y=v[i+1]-pos[1], z=v[i+2]-pos[2];
      const dz=x*forward[0]+y*forward[1]+z*forward[2];
      const k=attrs ? scale/dz : scale;
      q[i]=w*.5+k*(x*right[0]+y*right[1]+z*right[2]);
      q[i+1]=h*.5-k*(x*up[0]+y*up[1]+z*up[2]);
      q[i+2]=attrs ? (dz<8?-1:1/dz) : -dz;
      q[i+3]=dz;
    }
    for(let i=0;i<t.length;i+=3) {
      let a=t[i]*7,b=t[i+1]*7,c=t[i+2]*7;
      if(attrs && (q[a+2]<0 || q[b+2]<0 || q[c+2]<0)) {
        if(q[a+2]<0 && q[b+2]<0 && q[c+2]<0) continue;
        // Near clipping matters when the wrist looks down over a wide worktop triangle.
        if(!clipped) clipped={v:[],t:[]};
        const first=clipped.v.length/7;
        let prev=c;
        for(const next of [a,b,c]) {
          if((q[prev+2]<0)!==(q[next+2]<0)) {
            const alpha=(8.00001-q[prev+3])/(q[next+3]-q[prev+3]);
            for(let j=0;j<6;j++) clipped.v.push(v[prev+j]+alpha*(v[next+j]-v[prev+j]));
            clipped.v.push(v[prev+6]);
          }
          if(q[next+2]>0) for(let j=0;j<7;j++) clipped.v.push(v[next+j]);
          prev=next;
        }
        for(let j=first+2;j<clipped.v.length/7;j++) clipped.t.push(first,j-1,j);
        continue;
      }
      if(q[a+1]>q[b+1]){ const p=a;a=b;b=p; }
      if(q[b+1]>q[c+1]){ const p=b;b=c;c=p; }
      if(q[a+1]>q[b+1]){ const p=a;a=b;b=p; }
      const x0=q[a],y0=q[a+1], x1=q[b],y1=q[b+1], x2=q[c],y2=q[c+1];
      if(y0>h-1 || y2<0 || max(x0,x1,x2)<0 || min(x0,x1,x2)>w-1) continue;
      const dx1=x1-x0, dy1=y1-y0, dx2=x2-x0, dy2=y2-y0;
      const det=dx1*dy2-dx2*dy1;
      if(Math.abs(det)<.0001) continue;
      const inv=1/det;
      const xB=dy2*inv, yB=-dx2*inv, xC=-dy1*inv, yC=dx1*inv;
      const z0=q[a+2], z1=q[b+2]-z0,z2=q[c+2]-z0;
      const dz=xB*z1+xC*z2;
      const edge=dx2/dy2, slope1=dx1/dy1,slope2=(x2-x1)/(y2-y1);
      const end=min(h,ceil(y2));
      const ax=v[a+3],ay=v[a+4],az=v[a+5], id=v[a+6];
      const bx=v[b+3]-ax,by=v[b+4]-ay,bz=v[b+5]-az;
      const cx=v[c+3]-ax,cy=v[c+4]-ay,cz=v[c+5]-az;
      for(let j=max(0,ceil(y0));j<end;j++) {
        const dy=j-y0, left=x0+dy*edge, other=j<y1?x0+dy*slope1:x1+(j-y1)*slope2;
        const start=max(0,ceil(min(left,other))), stop=min(w,ceil(max(left,other)));
        let u=(start-x0)*xB+dy*yB, g=(start-x0)*xC+dy*yC, depth=z0+u*z1+g*z2;
        for(let px=j*w+start,limit=j*w+stop;px<limit;px++,depth+=dz,u+=xB,g+=xC) {
          if(depth<=zbuf[px]) continue;
          zbuf[px]=depth;
          if(attrs) {
            const k=4*px;
            attrs[k]=ax+u*bx+g*cx;
            attrs[k+1]=ay+u*by+g*cy;
            attrs[k+2]=az+u*bz+g*cz;
            attrs[k+3]=id;
          }
        }
      }
    }
    if(clipped) raster(clipped,cam,w,h,zbuf,attrs);
  }
  function camera(eye,aim,vertical,scale) {
    const forward=unit(sub(aim,eye)), right=unit(cross(forward,vertical));
    return {pos:eye,forward,right,up:cross(right,forward),scale};
  }
  const lamp=unit([-.58,-.48,1]), S=768, lightCamera=camera(mul(lamp,1800),O,Z,.64);
  const staticShadow=new Float32Array(S*S).fill(-5000), shadow=new Float32Array(S*S);
  lightCamera.pos=add(lightCamera.pos,[412,0,158]);
  raster(environment,lightCamera,S,S,staticShadow,null);
  let seed=1377;
  function random() {
    seed=(Math.imul(1664525,seed)+1013904223)>>>0;
    return seed/4294967296;
  }
  const grain=new Int8Array(512*512), noise=new Int8Array(65536);
  for(let i=0;i<noise.length;i++) noise[i]=(random()-.5)*14;
  for(let i=0;i<512;i++) {
    const phase=sin(i*.017)*1.25+sin(i*.058)*.32;
    for(let j=0;j<512;j++) {
      const yy=j+phase+sin(i*.023+j*.082)*1.65+sin(i*.009+j*.04)*4;
      const g=sin(yy*.32+sin(i*.011+j*.035)*3)+.6*sin(yy*.84)+.44*sin(yy*2.6);
      grain[(j<<9)+i]=g*6+noise[floor(yy*3+810)&65535]*.85+(random()-.5)*5;
    }
  }
  function softShadow(x,y,z,bias,layer,k0) {
    const l=lightCamera;
    const u=(x*l.right[0]+y*l.right[1]+z*l.right[2])*l.scale+S/2;
    const v=S/2-(x*l.up[0]+y*l.up[1]+z*l.up[2])*l.scale;
    if(u<3||v<3||u>S-4||v>S-4) return 0;
    const d=x*lamp[0]+y*lamp[1]+z*lamp[2]+bias;
    const k=floor(v)*S+floor(u);
    const a=u-floor(u), b=v-floor(v);
    const map=layer ? staticShadow : shadow;
    if(layer) {
      layer.texel[k0]=k;
      layer.limit[k0]=d;
    }
    let sum=0;
    for(let s=-1;s<=1;s++) {
      const j=k+s*S;
      const w=s===-1?1-b:s===0?1:b;
      sum+=w*((map[j-1]>d?1-a:0)+(map[j]>d?1:0)+(map[j+1]>d?a:0));
    }
    return sum*.25;
  }

  function shade(cam,w,h,zbuf,attr,out,bake=null,base=null) {
    const inv=1/cam.scale, {forward:F,right:R,up:U,pos:E}=cam;
    const lp=lightCamera.pos, ox=E[0]-lp[0],oy=E[1]-lp[1],oz=E[2]-lp[2];
    const rr=new Float32Array(w);
    for(let i=0;i<w;i++) rr[i]=(i-w/2)*inv;
    for(let j=0;j<h;j++) {
      const uy=(h/2-j)*inv;
      const x0=F[0]+U[0]*uy,y0=F[1]+U[1]*uy,z0=F[2]+U[2]*uy;
      for(let i=0;i<w;i++) {
        const k=j*w+i,p=k*4;
        const d=zbuf[k];
        // Static cabinet pixels reuse their depth, material and light coordinates.
        // The moving occluder's depth still changes for each submitted pose.
        if(base && d===base.z[k]) {
          const idx=base.texel[k], limit=base.limit[k];
          if(idx && shadow[idx]>limit && shadow[idx]>staticShadow[idx]) {
            const block=(shadow[idx-1]>limit)+(shadow[idx+1]>limit)+(shadow[idx-S]>limit)+(shadow[idx+S]>limit);
            const f=1-base.sun[k]*(.36+block*.16);
            out[p]=base.color[p]*f;
            out[p+1]=base.color[p+1]*f;
            out[p+2]=base.color[p+2]*f;
          }
          continue;
        }
        const rx=rr[i], dim=max(.34,1-.29*(uy*uy+rx*rx));
        const grit=noise[((i&255)+((j&255)<<8))]*.5;
        out[p+3]=255;
        if(!d) {out[p]=20+grit;out[p+1]=27+grit;out[p+2]=36+grit;continue;}
        const depth=1/d;
        const vx=x0+rx*R[0],vy=y0+rx*R[1],vz=z0+rx*R[2];
        const ix=vx*depth,iy=vy*depth,iz=vz*depth;
        const x=ix+E[0],y=iy+E[1],z=iz+E[2];
        let nx=attr[p],ny=attr[p+1],nz=attr[p+2];
        const n=1/sqrt(nx*nx+ny*ny+nz*nz);
        nx*=n;ny*=n;nz*=n;
        const id=attr[p+3], rgb=palette[id];
        const ndl=nx*lamp[0]+ny*lamp[1]+nz*lamp[2];
        const shade=ndl>0?softShadow(ix+ox,iy+oy,iz+oz,1.5+3*(1-ndl),bake,k):0;
        const direct=max(0,ndl)*(1-.88*shade);
        // Screen-space crevice shading from symmetric depth samples at two radii.
        let ao=0;
        if(i>=1 && j>=1 && i<w-1 && j<h-1) {
          const r=depth*cam.scale;
          for(let s=2;s<=8;s+=6) {
            const u=s*w;
            const dx=(max(0,zbuf[i+s<w?k+s:k]-d)+max(0,zbuf[i>=s?k-s:k]-d))*r/s;
            const dy=(max(0,zbuf[j+s<h?k+u:k]-d)+max(0,zbuf[j>=s?k-u:k]-d))*r/s;
            const e=(dx+dy)*.37;
            ao+=min(1,e)*max(0,1-e*.065);
          }
        }
        const env=0.54+nz*.105+ny*.036;
        const v=1/sqrt(1+rx*rx+uy*uy);
        const facing=min(1,max(0,-(vx*nx+vy*ny+vz*nz)*v));
        const hx=lamp[0]-vx*v,hy=lamp[1]-vy*v,hz=lamp[2]-vz*v;
        const nh=max(0,(nx*hx+ny*hy+nz*hz)/sqrt(hx*hx+hy*hy+hz*hz));
        const f2=nh*nh,f4=f2*f2,f8=f4*f4,f16=f8*f8,f32=f16*f16;
        const edge=1-facing;
        const highlights=rgb[3]*(direct*(36*f8+205*f32*f32)+edge*edge*75+max(0,ny*.8+nz*.5)*13);
        let tint=1,flash=0;
        if(id===wood||id===desk) {
          const gx=floor(y*1.46)&511,gy=floor((id===wood?z:x)*1.72)&511;
          tint+=grain[gx+(gy<<9)]*.0062;
          if(id===wood) {
            const dy=max(0,Math.abs(y)-106);
            const dz=min(Math.abs(z-100),Math.abs(z-266));
            tint-=max(0,1-(dy*dy+dz*dz)/1900)*.25;
            tint-=max(0,Math.abs(y)-237)*.0045;
          }
        }
        if(id===slate && z<4) {
          const grid=min(Math.abs(x-25*Math.round(x/25)),Math.abs(y-25*Math.round(y/25)));
          flash=grid<.42?10:0;
          const ax=max(0,540-x,x-900), ay=max(0,Math.abs(y)-280);
          tint-=.36*max(0,1-(ax*ax+ay*ay)/4300);
        }
        if(id===grip && x>450 && Math.abs(y)<99) {
          tint+=.047*sin(y*2.2);
        }
        if(id===light) flash=72;
        const fade=dim*(1-.19*ao)*tint;
        const exposure=direct*.72;
        if(bake) bake.sun[k]=.87*exposure/(env+exposure);
        const spec=flash+highlights*dim+grit;
        out[p]=rgb[0]*(env*.95+exposure*1.08)*fade+spec;
        out[p+1]=rgb[1]*(env+exposure)*fade+spec;
        out[p+2]=rgb[2]*(env*1.09+exposure*.90)*fade+spec+1;
      }
    }
  }

  const buffers=new WeakMap();
  let version="",rig,cameras;
  window.drawRobotScene=(canvas,view,state)=>{
    const width=canvas.width,height=canvas.height;
    if(!width||!height) return;
    const code=[...state.arm,...state.hand,...state.torso].join(",");
    if(version!==code) {
      version=code;
      cameras=robot(state);
      rig=m;
      shadow.set(staticShadow);
      raster(rig,lightCamera,S,S,shadow,null);
    }
    const factor=min(1.22,896/width,580/height);
    const w=max(1,Math.round(width*factor)),h=max(1,Math.round(height*factor));
    let cache=buffers.get(canvas);
    if(!cache || cache.w!==w || cache.h!==h) {
      const bitmap=typeof OffscreenCanvas==="function" ? new OffscreenCanvas(w,h) :
        Object.assign(document.createElement("canvas"),{width:w,height:h});
      const ctx=bitmap.getContext("2d",{alpha:false});
      cache={w,h,bitmap,ctx,pixels:ctx.createImageData(w,h),z:new Float32Array(w*h),a:new Float32Array(4*w*h)};
      buffers.set(canvas,cache);
    }
    const key=code+view;
    if(key!==cache.key) {
      const [pos,target,vertical,fov]=cameras[view];
      const scale=min(h,w/1.35)*.5/Math.tan(fov*rad*.5);
      const cam=camera(pos,target,vertical,scale);
      const count=w*h, out=cache.pixels.data;
      if(view==="wrist") {
        cache.z.fill(0);
        raster(environment,cam,w,h,cache.z,cache.a);
      } else {
        const stamp=cameras[view].join(",");
        if(!cache.base) cache.base={
          z:new Float32Array(count), color:new Uint8ClampedArray(4*count),
          texel:new Uint32Array(count), limit:new Float32Array(count), sun:new Float32Array(count)
        };
        const base=cache.base;
        if(stamp!==base.stamp) {
          base.z.fill(0);
          base.texel.fill(0);
          raster(environment,cam,w,h,base.z,cache.a);
          shade(cam,w,h,base.z,cache.a,base.color,base);
          base.stamp=stamp;
        }
        cache.z.set(base.z);
        out.set(base.color);
      }
      raster(rig,cam,w,h,cache.z,cache.a);
      shade(cam,w,h,cache.z,cache.a,out,null,view==="wrist"?null:cache.base);
      cache.ctx.putImageData(cache.pixels,0,0);
      cache.key=key;
    }
    canvas.getContext("2d").drawImage(cache.bitmap,0,0,width,height);
  };
})();


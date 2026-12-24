// Pre-generated Newton collider MJCF (atom_<id>.xml) -> MuJoCo mocap bodies + static
// OBB heightmap cache. No registration packet, no geometry creation during simulation.
import {quatRotate, quatConj, clamp} from './web_runtime.js';
const trimNums=(str,n,def)=>{
  if(!str)return def.slice();
  const v=str.trim().split(/\s+/).map(Number);
  if(v.length!==n || v.some(x=>!Number.isFinite(x)))throw Error(`expected ${n} finite numbers: ${str}`);
  return v;
};
const textEscape=s=>String(s).replace(/[&"<>]/g,c=>({'&':'&amp;','"':'&quot;','<':'&lt;','>':'&gt;'}[c]));
const signs=[-1,1];
function quatMatrix(q){
  const x=quatRotate(q,[1,0,0]),y=quatRotate(q,[0,1,0]),z=quatRotate(q,[0,0,1]);
  return [[x[0],y[0],z[0]],[x[1],y[1],z[1]],[x[2],y[2],z[2]]];
}
function upperAt(boxes,x,y){
  // Exact highest Z where a vertical world/local ray intersects an oriented box.
  let top=0,valid=false;
  for(const {pos:p,half:h,R} of boxes){
    const dx=x-p[0],dy=y-p[1];
    const ex=Math.abs(R[0][0])*h[0]+Math.abs(R[0][1])*h[1]+Math.abs(R[0][2])*h[2];
    const ey=Math.abs(R[1][0])*h[0]+Math.abs(R[1][1])*h[1]+Math.abs(R[1][2])*h[2];
    if(Math.abs(dx)>ex+1e-9||Math.abs(dy)>ey+1e-9)continue;
    let lo=-Infinity,hi=Infinity,ok=true;
    for(let j=0;j<3;j++){
      const base=dx*R[0][j]+dy*R[1][j]-p[2]*R[2][j],d=R[2][j];
      if(Math.abs(d)<1e-10){if(Math.abs(base)>h[j]+1e-9){ok=false;break;}}
      else {const a=(-h[j]-base)/d,b=(h[j]-base)/d;lo=Math.max(lo,Math.min(a,b));hi=Math.min(hi,Math.max(a,b));}
    }
    if(ok && lo<=hi+1e-9){valid=true;top=Math.max(top,hi);}
  }
  return [valid?top:0,valid];
}
export class FurnitureAsset{
 constructor(id,geoms,resolution=0.025,referenceBottom=null){
  this.id=id;this.resolution=resolution;this.geoms=geoms;
  const raw=geoms.map(g=>({...g,R:quatMatrix(g.quat)}));
  const verts=[];
  for(const {pos,half,R} of raw)for(const sx of signs)for(const sy of signs)for(const sz of signs){
   const v=[sx*half[0],sy*half[1],sz*half[2]];
   verts.push(pos.map((c,i)=>c+R[i][0]*v[0]+R[i][1]*v[1]+R[i][2]*v[2]));
  }
  this.bottom=referenceBottom??Math.min(...verts.map(v=>v[2]));
  this.boxes=raw.map(b=>({...b,pos:[b.pos[0],b.pos[1],b.pos[2]-this.bottom]}));
  const x0=Math.min(...verts.map(v=>v[0])),y0=Math.min(...verts.map(v=>v[1]));
  const x1=Math.max(...verts.map(v=>v[0])),y1=Math.max(...verts.map(v=>v[1]));
  this.origin=[Math.floor(x0/resolution)*resolution,Math.floor(y0/resolution)*resolution];
  this.nx=Math.ceil(x1/resolution)-Math.floor(x0/resolution)+1;
  this.ny=Math.ceil(y1/resolution)-Math.floor(y0/resolution)+1;
  const count=this.nx*this.ny;
  if(count>300000)throw Error(`furniture ${id}: heightmap too large: ${this.nx}x${this.ny}`);
  this.heights=new Float32Array(count);this.occupied=new Uint8Array(count);this.surface=[];this.occupiedXY=[];
  const stride=Math.max(1,Math.floor(Math.sqrt(count/3500)));
  for(let iy=0;iy<this.ny;iy++)for(let ix=0;ix<this.nx;ix++){
   const xy=[this.origin[0]+ix*resolution,this.origin[1]+iy*resolution];
   const [h,occ]=upperAt(this.boxes,xy[0],xy[1]),i=iy*this.nx+ix;
   this.heights[i]=h;this.occupied[i]=occ?1:0;
   if(occ && h>0)this.occupiedXY.push(xy);
   if(occ && h>0 && ix%stride===0 && iy%stride===0)this.surface.push([xy[0],xy[1],h,ix,iy]);
  }
  this.roots=[];
  this.buildRootPool();
 }
 buildRootPool(minHeight=0.10,maxHeight=0.75,inset=0.30,clearance=0.14){
  // Entry edge checks share the exact same height limit and local bottom
  // reference as the Root target pool. Rebuild cached edges if it changes.
  this.rootSurfaceMinHeight=minHeight;
  this.rootSurfaceMaxHeight=maxHeight;
  this.rootSurfaceClearance=clearance;
  this.rootInsetDistance=inset;
  this._raisedApproachCache=null;
  this.hasHighApproachSurface=this.heights.some(h=>h>maxHeight+1e-6);
  this._lowApproachEdges=null;
  const eligible=this.surface.filter(v=>v[2]>=minHeight-1e-6&&v[2]<=maxHeight+1e-6);
  // Preserve the original 0.30m inset when at least one candidate is valid.
  // Without any inset point, retain all eligible surface cells so the
  // controller can select the deepest point behind the current agent.
  // Do not retry 0.15m inset or preselect central surfaces.
  const insetRoots=eligible.filter(v=>{
   for(const [dx,dy] of [[inset,0],[-inset,0],[0,inset],[0,-inset]]){
    const [z,occ]=this.lookup([v[0]+dx,v[1]+dy]);
    if(!occ||z<minHeight-1e-6||z>maxHeight+1e-6)return false;
   }
   return true;
  });
  this.rootInsetUsed=insetRoots.length?inset:0;
  const roots=insetRoots.length?insetRoots:eligible;
  this.roots=roots.map(([x,y,z])=>[x,y,z+clearance]);
  return this.roots.length;
 }
 // Keep normal roots unchanged. Lazily cache an alternative pool only for
 // the connected, eligible top surface reached from the approach side.
 // Nearby lower eligible surfaces distinguish a raised rim from a flat bed.
 raisedApproachRoots(edgeLocal,rise=.10,tolerance=.05,relaxedInset=.075){
  const {nx,ny,resolution:res,origin,heights,occupied}=this;
  const ix=Math.round((edgeLocal[0]-origin[0])/res),iy=Math.round((edgeLocal[1]-origin[1])/res);
  const inside=(x,y)=>x>=0&&x<nx&&y>=0&&y<ny;
  if(!inside(ix,iy))return null;
  const seed=iy*nx+ix;
  const eligible=i=>!!occupied[i]&&heights[i]>=this.rootSurfaceMinHeight-1e-6&&heights[i]<=this.rootSurfaceMaxHeight+1e-6;
  if(!eligible(seed))return null;
  const key=[rise,tolerance,relaxedInset].join('/');
  let cache=this._raisedApproachCache;
  if(!cache||cache.key!==key){
   cache={key,labels:new Int32Array(nx*ny),pools:[null]};
   this._raisedApproachCache=cache;
  }
  const labels=cache.labels;
  if(labels[seed])return cache.pools[labels[seed]];
  const label=cache.pools.length,level=heights[seed],members=[seed];
  const dirs=[[1,0],[-1,0],[0,1],[0,-1]];
  labels[seed]=label;cache.pools.push(null);
  const sameLevel=i=>eligible(i)&&Math.abs(heights[i]-level)<=tolerance+1e-6;
  for(let k=0;k<members.length;k++){
   const i=members[k],x=i%nx,y=Math.floor(i/nx);
   for(const [dx,dy] of dirs){
    const xx=x+dx,yy=y+dy,j=yy*nx+xx;
    if(inside(xx,yy)&&!labels[j]&&sameLevel(j)){
     labels[j]=label;members.push(j);
    }
   }
  }
  // A lower seat can be separated from the rim by a small horizontal gap.
  // Never classify an ordinary flat furniture solely by its absolute height.
  const gapSteps=Math.max(1,Math.ceil(.30/res));
  let raised=false;
  for(const i of members){
   const x=i%nx,y=Math.floor(i/nx);
   for(const [dx,dy] of dirs){
    for(let k=1;k<=gapSteps;k++){
     const xx=x+dx*k,yy=y+dy*k,j=yy*nx+xx;
     if(!inside(xx,yy)||labels[j]===label)break;
     if(!occupied[j])continue;
     if(eligible(j)&&level-heights[j]>=rise-1e-6)raised=true;
     break;
    }
    if(raised)break;
   }
   if(raised)break;
  }
  if(!raised)return null;
  // Try the ordinary inset WITHIN this height component first. Then relax
  // to 7.5cm (or smaller as needed), never stepping onto a different level.
  const normal=Math.max(0,Math.ceil(this.rootInsetDistance/res-1e-6));
  const relaxed=Math.max(0,Math.ceil(relaxedInset/res-1e-6));
  const margins=[...new Set([normal,...Array.from({length:relaxed+1},(_,i)=>relaxed-i)])].sort((a,b)=>b-a);
  const hasInset=(i,n)=>{
   const x=i%nx,y=Math.floor(i/nx);
   for(const [dx,dy] of dirs)for(let k=1;k<=n;k++){
    const xx=x+dx*k,yy=y+dy*k;
    if(!inside(xx,yy)||labels[yy*nx+xx]!==label)return false;
   }
   return true;
  };
  const sampled=this.surface.filter(v=>labels[v[4]*nx+v[3]]===label).map(v=>v[4]*nx+v[3]);
  for(const margin of margins){
   let candidates=sampled.filter(i=>hasInset(i,margin));
   // A narrow rim may fall between the ordinary sparse surface samples.
   if(!candidates.length)candidates=members.filter(i=>hasInset(i,margin));
   if(candidates.length){
    const pool=candidates.map(i=>[origin[0]+i%nx*res,origin[1]+Math.floor(i/nx)*res,heights[i]+this.rootSurfaceClearance]);
    cache.pools[label]=pool;
    return pool;
   }
  }
  return null;
 }
 // Cache low exterior boundary cells with their outward local normals.
 // Only needed when the ordinary pointed approach cannot find a low edge.
 lowApproachEdges(){
  if(this._lowApproachEdges)return this._lowApproachEdges;
  const edges=[],dirs=[[1,0],[-1,0],[0,1],[0,-1]];
  const occupied=(ix,iy)=>ix>=0&&iy>=0&&ix<this.nx&&iy<this.ny&&
   this.occupied[iy*this.nx+ix]!==0;
  for(let iy=0;iy<this.ny;iy++)for(let ix=0;ix<this.nx;ix++){
   const i=iy*this.nx+ix,h=this.heights[i];
   if(!this.occupied[i]||h<=0||h>this.rootSurfaceMaxHeight+1e-6)continue;
   for(const dir of dirs){
    if(occupied(ix+dir[0],iy+dir[1]))continue;
    edges.push({local:[this.origin[0]+ix*this.resolution,this.origin[1]+iy*this.resolution],dir});
   }
  }
  this._lowApproachEdges=edges;
  return edges;
 }
 lookup([x,y]){
  const ix=Math.floor((x-this.origin[0])/this.resolution+0.5),iy=Math.floor((y-this.origin[1])/this.resolution+0.5);
  if(ix<0||iy<0||ix>=this.nx||iy>=this.ny)return [0,false];
  const i=iy*this.nx+ix;return [this.heights[i],this.occupied[i]!==0];
 }
 upperAt(x,y){return upperAt(this.boxes,x,y);}
 xmlBody(){
  const tags=this.geoms.map((g,i)=>{
   const v=(arr)=>arr.map(n=>Number(n).toPrecision(9)).join(' ');
   return `<geom name="fam_${this.id}_${i}" type="box" pos="${v(g.pos)}" quat="${v([g.quat[3],g.quat[0],g.quat[1],g.quat[2]])}" size="${v(g.half)}" contype="1" conaffinity="1" rgba="0.55 0.75 0.35 0.55" mass="${(10000/this.geoms.length).toFixed(4)}" />`;
  }).join('\n');
  return `<body name="vam_atom_${this.id}" mocap="true" pos="0 0 1000">\n${tags}\n</body>`;
 }
}
export async function loadFurnitureAssets(baseURL){
 const url=`${baseURL}furniture/manifest.json`,response=await fetch(url,{cache:'no-store'});
 if(!response.ok)throw Error(`Furniture manifest missing (${response.status}); run npm run dev again`);
 const catalog=await response.json();
 if(catalog.format!==1||!Array.isArray(catalog.files))throw Error('Unsupported furniture manifest');
 const assets=new Map();
 for(const file of catalog.files){
  const match=/^atom_(\d+)\.xml$/.exec(file);if(!match)throw Error(`Unsafe furniture filename ${file}`);
  const id=Number(match[1]);if(!Number.isSafeInteger(id)||id>0xffffff||assets.has(id))throw Error('Bad/duplicate atom ID '+id);
  const r=await fetch(`${baseURL}furniture/${file}`);
  if(!r.ok)throw Error(`Missing ${file} (HTTP ${r.status})`);
  const doc=new DOMParser().parseFromString(await r.text(),'application/xml');
  if(doc.querySelector('parsererror'))throw Error(`Bad XML: ${file}`);
  const bodies=doc.querySelectorAll('worldbody > body');
  if(bodies.length!==1||bodies[0].querySelector('body'))throw Error(`${file}: expected one compound body`);
  const geoms=[];
  for(const geom of bodies[0].children){
   if(geom.tagName!=='geom')continue;
   if(geom.getAttribute('type')!=='box')throw Error(`${file}: only box geoms supported`);
   if(['euler','axisangle','xyaxes','zaxis','fromto'].some(a=>geom.hasAttribute(a)))throw Error(`${file}: explicit box quat required`);
   const pos=trimNums(geom.getAttribute('pos'),3,[0,0,0]);
   const half=trimNums(geom.getAttribute('size'),3,[0,0,0]);
   const qwxyz=trimNums(geom.getAttribute('quat'),4,[1,0,0,0]);
   if(half.some(x=>x<=0)||Math.hypot(...qwxyz)<1e-8)throw Error(`${file}: invalid box size/quat`);
   const n=Math.hypot(...qwxyz);const quat=[qwxyz[1]/n,qwxyz[2]/n,qwxyz[3]/n,qwxyz[0]/n];
   geoms.push({pos,half,quat});
  }
  if(geoms.length<1||geoms.length>1000)throw Error(`${file}: invalid collider count`);
  // Newton FurnitureGeometry uses the original, un-simplified asset's lowest
  // vertex as the floor reference when the active asset is simplified.
  let referenceBottom=null;
  if(catalog.referenceFiles?.includes(file)){
   const refResponse=await fetch(`${baseURL}furniture/reference/${file}`);
   if(!refResponse.ok)throw Error(`${file}: missing original floor reference`);
   const refDoc=new DOMParser().parseFromString(await refResponse.text(),'application/xml');
   if(refDoc.querySelector('parsererror'))throw Error(`${file}: invalid floor reference XML`);
   const geo=refDoc.querySelectorAll('worldbody > body > geom');
   let low=Infinity;
   for(const g of geo){
    if(g.getAttribute('type')!=='box')continue;
    const pos=trimNums(g.getAttribute('pos'),3,[0,0,0]);
    const half=trimNums(g.getAttribute('size'),3,[0,0,0]);
    const qwxyz=trimNums(g.getAttribute('quat'),4,[1,0,0,0]);
    const n=Math.hypot(...qwxyz);if(n<1e-8)throw Error('Invalid reference quat');
    const R=quatMatrix([qwxyz[1]/n,qwxyz[2]/n,qwxyz[3]/n,qwxyz[0]/n]);
    low=Math.min(low,pos[2]-(Math.abs(R[2][0])*half[0]+Math.abs(R[2][1])*half[1]+Math.abs(R[2][2])*half[2]));
   }
   if(!Number.isFinite(low))throw Error(`${file}: no floor reference boxes`);
   referenceBottom=low;
  }
  const asset=new FurnitureAsset(id,geoms,0.025,referenceBottom);
  assets.set(id,asset);
  console.log(`[Furniture] registered atom=${id}, geoms=${geoms.length}, roots=${asset.roots.length}, root_inset=${asset.roots.length?(asset.rootInsetUsed===0?"rear-most":asset.rootInsetUsed.toFixed(2)+"m"):"none"}`);
 }
 return assets;
}
export function combineWithFurnitureXML(robotXML,assets){
 if(!robotXML.includes('</worldbody>'))throw Error('MuJoCo robot XML missing </worldbody>');
 const bodies=[...assets.values()].map(asset=>asset.xmlBody()).join('\n');
 return robotXML.replace('</worldbody>',`${bodies}\n</worldbody>`);
}
export class FurnitureScene{
 constructor(assets){this.assets=assets;this.active=new Map();this.mocapMap=new Map();this.model=null;this.data=null;this.warned=new Set();this.offsetZ=0.02;}
 attach(model,data,mujoco){
  this.model=model;this.data=data;this.mujoco=mujoco;
  for(const id of this.assets.keys()){
   const bodyId=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY.value,`vam_atom_${id}`);
   if(bodyId<0)throw Error(`Furniture body ${id} missing from MuJoCo`);
   const mocapId=model.body_mocapid[bodyId];
   if(mocapId<0)throw Error(`Furniture body ${id} is not a mocap body`);
   this.mocapMap.set(id,{bodyId,mocapId});
  }
  this.sync();
 }
 setPoses(poses){this.active=new Map([...poses].filter(([id])=>this.assets.has(id)));this.sync();
  for(const id of poses.keys())if(!this.assets.has(id)&&!this.warned.has(id)){
   this.warned.add(id);console.warn(`[Furniture] atom=${id}: no pre-registered XML; no proxy collision or heightmap`);
  }
 }
 sync(){
  if(!this.data)return;
  for(const [id,{mocapId}] of this.mocapMap){
   const pose=this.active.get(id);const p=pose?.pos??[0,0,1000];const q=pose?.quat??[0,0,0,1];
   const t=mocapId*3,r=mocapId*4;
   this.data.mocap_pos[t]=p[0];this.data.mocap_pos[t+1]=p[1];this.data.mocap_pos[t+2]=pose?p[2]+this.offsetZ:1000;
   this.data.mocap_quat[r]=q[3];this.data.mocap_quat[r+1]=q[0];this.data.mocap_quat[r+2]=q[1];this.data.mocap_quat[r+3]=q[2];
  }
 }
 get(id){
  const asset=this.assets.get(id),pose=this.active.get(id);
  if(!asset||!pose)return null;
  const q=pose.quat,up=quatRotate(q,[0,0,1]);
  // Newton's FurnitureInference only admits upright (non-tilted) furniture.
  if(Math.abs(up[0])>1e-3||Math.abs(up[1])>1e-3||Math.abs(up[2]-1)>1e-3)return null;
  return {asset,pose:{...pose,pos:[pose.pos[0],pose.pos[1],pose.pos[2]+this.offsetZ]},q};
 }
 localXY(f,[x,y]){
  const world=[x-f.pose.pos[0],y-f.pose.pos[1],0];return quatRotate(quatConj(f.q),world).slice(0,2);
 }
 worldXY(f,[x,y]){
  const v=quatRotate(f.q,[x,y,0]);return [v[0]+f.pose.pos[0],v[1]+f.pose.pos[1]];
 }
 lookupWorld(id,worldXY){
  const f=this.get(id);if(!f)return [0,false];
  const [h,occupied]=f.asset.lookup(this.localXY(f,worldXY));
  return [occupied?Math.max(0,h+f.pose.pos[2]+f.asset.bottom):0,occupied];
 }
 // Newton _exit_free(): outside occupancy plus distance from the full
 // registered footprint. Uses the full heightmap (including low boxes), not
 // only the sparse eligible target-surface points used by nearestSurface().
 outsideClearance(id,worldXY,clearance=0.15){
  const f=this.get(id);if(!f)return true;  // missing/tilted furniture cannot trap the router
  const a=f.asset,xy=this.localXY(f,worldXY),res=a.resolution;
  if(a.lookup(xy)[1])return false;
  const radius=Math.max(0,clearance)+res*0.5;
  const imin=Math.max(0,Math.floor((xy[0]-radius-a.origin[0])/res)-1);
  const imax=Math.min(a.nx-1,Math.ceil((xy[0]+radius-a.origin[0])/res)+1);
  const jmin=Math.max(0,Math.floor((xy[1]-radius-a.origin[1])/res)-1);
  const jmax=Math.min(a.ny-1,Math.ceil((xy[1]+radius-a.origin[1])/res)+1);
  const radiusSq=radius*radius;
  for(let j=jmin;j<=jmax;j++)for(let i=imin;i<=imax;i++){
   if(!a.occupied[j*a.nx+i])continue;
   const dx=a.origin[0]+i*res-xy[0],dy=a.origin[1]+j*res-xy[1];
   if(dx*dx+dy*dy<=radiusSq)return false;
  }
  return true;
 }
 nearestSurface(id,worldXY){
  const f=this.get(id);if(!f||f.asset.surface.length===0)return null;
  const local=this.localXY(f,worldXY);let best=null,dist=Infinity;
  for(const p of f.asset.surface){
   const d=Math.hypot(p[0]-local[0],p[1]-local[1]);if(d<dist){best=p;dist=d;}
  }
  return {dist,local:[best[0],best[1]],world:this.worldXY(f,best),h:best[2]};
 }
 // Newton's KDTree uses ALL occupied 0.025m cells, not the sparse visual
 // surface sampling. Only one furniture is queried each 30Hz policy step.
 nearestOccupied(id,worldXY){
  const f=this.get(id);if(!f||!f.asset.occupiedXY.length)return null;
  const local=this.localXY(f,worldXY);let best=null,sq=Infinity;
  for(const xy of f.asset.occupiedXY){
   const dx=xy[0]-local[0],dy=xy[1]-local[1],d=dx*dx+dy*dy;
   if(d<sq){sq=d;best=xy;}
  }
  return {dist:Math.sqrt(sq),local:best,world:this.worldXY(f,best)};
 }
 sampleHeightmap(id,rootPos,heading,radius=0.75,grid=7){
  const f=this.get(id);if(!f)return new Float32Array(grid*grid);
  const result=new Float32Array(grid*grid);const c=Math.cos(heading),s=Math.sin(heading);
  let i=0;for(let y=0;y<grid;y++)for(let x=0;x<grid;x++){
   const gx=(x/(grid-1)*2-1)*radius,gy=(y/(grid-1)*2-1)*radius;
   const world=[rootPos[0]+c*gx-s*gy,rootPos[1]+s*gx+c*gy];
   result[i++]=this.lookupWorld(id,world)[0];
  }
  return result;
 }
}

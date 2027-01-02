// Newton TaskLocationEnv HMD target placement + obstacle-aware walking target.
// Ported from mimickit/envs/task_location_env_vam.py. Physical robot/model
// and the Furniture TURN/APPROACH raw 4D observation override remain unchanged.
const dist=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
const sub=(a,b)=>[a[0]-b[0],a[1]-b[1]];
const add=(a,b)=>[a[0]+b[0],a[1]+b[1]];
const mul=(a,s)=>[a[0]*s,a[1]*s];
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1];
const cross=(a,b)=>a[0]*b[1]-a[1]*b[0];
const norm=a=>Math.hypot(a[0],a[1]);
const unit=a=>norm(a)>1e-8?mul(a,1/norm(a)):[1,0];
const bound=(n,a,b)=>Math.max(a,Math.min(b,n));
const nowSeconds=()=>performance.now()/1000;
const normalized=(x,y)=>unit([x,y]);
function convexHull(points){
 const sorted=points.map(p=>[p[0],p[1]]).sort((a,b)=>a[0]-b[0]||a[1]-b[1]);
 const uniq=sorted.filter((p,i)=>!i||dist(p,sorted[i-1])>1e-9);
 if(uniq.length<3)return uniq;
 const lo=[],hi=[];
 for(const p of uniq){while(lo.length>1&&cross(sub(lo.at(-1),lo.at(-2)),sub(p,lo.at(-1)))<=1e-10)lo.pop();lo.push(p);}
 for(let k=uniq.length-1;k>=0;k--){const p=uniq[k];while(hi.length>1&&cross(sub(hi.at(-1),hi.at(-2)),sub(p,hi.at(-1)))<=1e-10)hi.pop();hi.push(p);}
 lo.pop();hi.pop();return lo.concat(hi);
}
function bbox(poly,margin=0){const xs=poly.map(p=>p[0]),ys=poly.map(p=>p[1]);return {low:[Math.min(...xs)-margin,Math.min(...ys)-margin],high:[Math.max(...xs)+margin,Math.max(...ys)+margin]};}
function inBBox(p,b){return p[0]>=b.low[0]&&p[0]<=b.high[0]&&p[1]>=b.low[1]&&p[1]<=b.high[1];}
function aabbOverlaps(low,high,box){return !(high[0]<box.low[0]||low[0]>box.high[0]||high[1]<box.low[1]||low[1]>box.high[1]);}
function segmentPointDistance2(a,b,p){const ab=sub(b,a);const t=bound(dot(sub(p,a),ab)/Math.max(dot(ab,ab),1e-12),0,1);const d=sub(p,add(a,mul(ab,t)));return dot(d,d);}
function pointPolygonMeasure(p,poly){
 let inside=true,min2=Infinity;
 for(let i=0;i<poly.length;i++){
  const a=poly[i],b=poly[(i+1)%poly.length];
  if(cross(sub(b,a),sub(p,a))< -1e-9)inside=false;
  min2=Math.min(min2,segmentPointDistance2(a,b,p));
 }
 return {inside,d2:min2};
}
function pointFree(p,obs,clearance){const m=pointPolygonMeasure(p,obs.poly);return !m.inside&&(clearance<=0||m.d2>=clearance*clearance-1e-10);}
function segmentsIntersect(a,b,c,d){
 const ab=sub(b,a),cd=sub(d,c),ca=sub(c,a),den=cross(ab,cd);
 if(Math.abs(den)<1e-12){
  if(Math.abs(cross(ab,ca))>1e-9)return false;
  const t0=dot(ca,ab)/Math.max(dot(ab,ab),1e-12),t1=dot(sub(d,a),ab)/Math.max(dot(ab,ab),1e-12);
  return Math.max(t0,t1)>=-1e-9&&Math.min(t0,t1)<=1+1e-9;
 }
 const t=cross(ca,cd)/den,u=cross(ca,ab)/den;
 return t>=-1e-9&&t<=1+1e-9&&u>=-1e-9&&u<=1+1e-9;
}
function segmentFree(a,b,obs,clearance=.20){
 // A stationary goal (Reset or STAY) only needs point clearance. A
 // zero-length segment would otherwise appear collinear with every edge.
 if(a[0]===b[0]&&a[1]===b[1])return allFree(a,obs,clearance);
 const low=[Math.min(a[0],b[0]),Math.min(a[1],b[1])],high=[Math.max(a[0],b[0]),Math.max(a[1],b[1])];
 for(const o of obs){
  if(!aabbOverlaps(low,high,o))continue;
  if(!pointFree(a,o,clearance)||!pointFree(b,o,clearance))return false;
  for(let i=0;i<o.poly.length;i++){
   const c=o.poly[i],d=o.poly[(i+1)%o.poly.length];
   if(segmentsIntersect(a,b,c,d))return false;
   if(clearance>0){
    const c2=clearance*clearance;
    if(segmentPointDistance2(a,b,c)<c2-1e-10||segmentPointDistance2(a,b,d)<c2-1e-10||
       segmentPointDistance2(c,d,a)<c2-1e-10||segmentPointDistance2(c,d,b)<c2-1e-10)return false;
   }
  }
 }
 return true;
}
function allFree(p,obs,clearance){return obs.every(o=>!inBBox(p,o)||pointFree(p,o,clearance));}
function playerFree(p,player,radius){return !player||dist(p,player)>=radius-1e-8;}
function playerPathFree(center,p,player,radius){
 if(!player)return true;
 return dist(center,player)>=radius-1e-6?
   segmentPointDistance2(center,p,player)>=radius*radius-1e-8:
   dot(sub(p,center),sub(center,player))>=-1e-8;
}
function offsetCorners(poly,clearance,extra){
 const out=[];
 for(let i=0;i<poly.length;i++){
  const prev=unit(sub(poly[i],poly[(i+poly.length-1)%poly.length]));
  const next=unit(sub(poly[(i+1)%poly.length],poly[i]));
  const nPrev=[prev[1],-prev[0]],nNext=[next[1],-next[0]];
  const bis=unit(add(nPrev,nNext));const length=(clearance+extra)/Math.max(.15,dot(bis,nPrev));
  out.push(add(poly[i],mul(bis,length)));
 }
 return out;
}

export class HMDTargetController{
 constructor(){this.stationaryDistance=.50;this.movingDistance=.50;this.yawDeadzone=10*Math.PI/180;
  this.speedOn=.35;this.speedOff=.20;this.smoothing=.12;this.reset();}
 reset(){this.prev=null;this.placementFacing=null;this.filteredSpeed=0;this.moving=false;this.lastAt=0;}
 update(player,hmdQuat,root,frozen=false,dt=1/30){
  if(frozen||!player||!hmdQuat){this.reset();return null;}
  // Same raw quaternion XY yaw projection as Newton TaskLocationEnv.
  const facing=normalized(1-2*hmdQuat[2]*hmdQuat[2],2*hmdQuat[3]*hmdQuat[2]);
  if(!this.placementFacing)this.placementFacing=facing.slice();
  else {const prev=this.placementFacing;
   const delta=Math.atan2(cross(prev,facing),dot(prev,facing));
   const step=Math.sign(delta)*Math.max(0,Math.abs(delta)-this.yawDeadzone);
   const c=Math.cos(step),s=Math.sin(step);
   this.placementFacing=[c*prev[0]-s*prev[1],s*prev[0]+c*prev[1]];}
  const speed=this.prev?dist(player,this.prev)/Math.max(dt,1e-6):0;
  const alpha=dt/(this.smoothing+dt);this.filteredSpeed+=alpha*(speed-this.filteredSpeed);
  this.moving=this.prev!==null&&(this.moving?this.filteredSpeed>this.speedOff:this.filteredSpeed>=this.speedOn);
  this.prev=player.slice(0,2);
  const dir=this.moving?normalized(root[0]-player[0],root[1]-player[1]):this.placementFacing;
  return [player[0]+dir[0]*(this.moving?this.movingDistance:this.stationaryDistance),
          player[1]+dir[1]*(this.moving?this.movingDistance:this.stationaryDistance)];
 }
}

export class SafeTargetPlanner{
 constructor(scene){
  this.scene=scene;
  // Exact Newton amp_g1_vam_env.yaml overrides; remaining values match
  // TaskLocationEnv defaults unless the inference YAML overrides them.
  this.radius=2.00;this.directRadius=3.00;this.grid=.10;this.clearance=.25;
  this.playerRadius=.50;this.heightBelow=.80;this.heightAbove=.70;
  this.escapeSpacing=.05;this.rescueStall=1.5;this.moveThreshold=.12;
  this.goalChange=.35;this.rescueMinGoal=.55;this.routeInterval=.35;
  this.routeCornerExtra=.06;
  // On visibility-graph failure, try close-to-clearance corners first,
  // then a bounded finer grid. Both retain the exact furniture clearance.
  this.routeCornerExtraFallback=.005;
  this.rescueGridStep=.05;this.rescueGridRadius=2.50;
  this.rescueGridMaxExpanded=1800;this.rescueGridRetry=1.0;
  // A reached local waypoint is sufficient to start A* if the full basic
  // goal is still occluded, even before the usual 1.5s stall timer expires.
  this.rescueSafeReach=.25; // XY distance to the last actual Walking target (m)
  // If A* fails and the regular waypoint cannot induce movement, hold a safe
  // retreat point, retry A*, and try another direction after a retreat stall.
  this.rescueFallbackStep=.60;this.rescueFallbackMinStep=.20;
  this.rescueFallbackReach=.20;this.rescueFallbackStall=1.5;
  // Preserve the full graph path until blocked or the desired destination moves.
  this.rescueGraphRadius=6.0;this.rescueGraphMaxNodes=120;
  this.rescueCornerReach=.28;this.rescueSideSwitchPenalty=.60;
  // Walking can settle before a fixed graph corner. Lead it past the corner
  // once nearby, but keep the original graph and final goal unchanged.
  this.rescueCornerPushTrigger=.60;this.rescueCornerPushReach=.75;
  this.smoothTau=0.25;this.smoothSpeed=1.0;this.rescueMinReach=.45;
  // Near furniture, avoid a zero-distance Walking waypoint. A short move
  // strictly away from the nearest collider is allowed even while the root
  // is still inside the CLEARANCE shell (never inside the solid footprint).
  this.nearEscapeStep=.60;this.nearEscapeMargin=.15;this.nearEscapeTrigger=.22;
  this.offsets=[];for(let y=-this.radius;y<=this.radius+1e-8;y+=this.grid)
   for(let x=-this.radius;x<=this.radius+1e-8;x+=this.grid)
    if(x*x+y*y<=this.radius*this.radius+1e-8)this.offsets.push([x,y]);
  this.safe=[0,0];this.mode='DIRECT';this.obstacleCount=0;
  this.reset();
 }
 reset(){this.rescue=null;this.routeCache=null;this.routeSide=0;this.rescueFallback=null;this.rescueGridAttempt=null;this.lastStamp=null;this.hasSafe=false;this.prevFrozen=null;this.lastMode='';this.cachedObstacles=[];this.cacheAt=-Infinity;this.virtualCornerTarget=false;}
 modeSet(value){this.mode=value;
  if(value!==this.lastMode){if(['RESCUE A*','RESCUE A* NARROW','RESCUE GRID A*','RESCUE FALLBACK','CLEARANCE ESCAPE','ROOT FALLBACK'].includes(value))
   console.info(`[SafeTarget] ${value}`);this.lastMode=value;}
 }
 // The furniture collider is the original registered compound OBB, not its
 // heightmap occupancy grid. Match Newton's 2D convex-hull projection and
 // vertical root band filtering before checking any path.
 collect(now){
  if(now-this.cacheAt<.10)return this.cachedObstacles;
  const obs=[];
  if(this.scene){
   for(const id of this.scene.active.keys()){
    // Navigation must include tilted furniture too. FurnitureScene.get()
    // filters tilted assets for *policy* target generation, whereas Newton's
    // collision avoidance uses all registered VaM environment boxes.
    const pose=this.scene.active.get(id),asset=this.scene.assets?.get(id);
    if(!pose||!asset)continue;
    const f={asset,q:pose.quat,pose:{pos:[pose.pos[0],pose.pos[1],pose.pos[2]+(this.scene.offsetZ??0)]}};
    for(const g of f.asset.geoms){
     const signs=[-1,1],vertices=[];
     for(const sx of signs)for(const sy of signs)for(const sz of signs){
      const v=[sx*g.half[0],sy*g.half[1],sz*g.half[2]];
      // Geometry quaternion -> furniture quaternion, both xyzw.
      const v1=rotateQuat(g.quat,v),v2=rotateQuat(f.q,add3(g.pos,v1));
      vertices.push([v2[0]+f.pose.pos[0],v2[1]+f.pose.pos[1],v2[2]+f.pose.pos[2]]);
     }
     const poly=convexHull(vertices);if(poly.length<3)continue;
     const bb=bbox(poly,this.clearance);
     obs.push({...bb,poly,bottom:Math.min(...vertices.map(v=>v[2])),top:Math.max(...vertices.map(v=>v[2])),id});
    }
   }
  }
  this.cachedObstacles=obs;this.cacheAt=now;return obs;
 }
 // Newton's physical-HMD rear half-circle. Disabled when the basic target is
 // frozen; it uses raw HMD yaw and the shared furniture clearance.
 hmdRear(player,hmdQuat){
  if(!player||!hmdQuat)return null;
  const [z,w]=[hmdQuat[2],hmdQuat[3]],heading=unit([1-2*z*z,2*w*z]);
  const r=Math.max(.001,.40-this.clearance)/Math.cos(Math.PI/20);
  const poly=[player.slice(0,2)];
  for(let i=0;i<=10;i++){
   const a=Math.PI/2+i*Math.PI/10;
   const xy=[Math.cos(a)*r,Math.sin(a)*r];
   poly.push([player[0]+heading[0]*xy[0]-heading[1]*xy[1],player[1]+heading[1]*xy[0]+heading[0]*xy[1]]);
  }
  const hull=convexHull(poly);return {...bbox(hull,this.clearance),poly:hull,bottom:-Infinity,top:Infinity,id:'HMD'};
 }
 // Newton _hmd_adjust_basic_target: WHITE target should not be placed
 // inside furniture either. Forward ray contracts from the nominal 0.5m to
 // the configured .2m minimum; if blocked, search the 1.5m HMD annulus by
 // minimal angular deviation, then proximity to the nominal point.
 adjustBasicTarget(player,root,nominal,facing,hmdQuat,moving=false,now=nowSeconds()){
  if(!player||!facing)return nominal;
  const center=player.slice(0,2),dir=unit(facing),goal=nominal.slice(0,2);
  const relevant=this.collect(now).filter(o=>
   o.top>=root[2]-this.heightBelow&&o.bottom<=root[2]+this.heightAbove);
  const hmd=this.hmdRear(center,hmdQuat);if(hmd)relevant.push(hmd);
  if(!relevant.length||allFree(goal,relevant,this.clearance))return goal;
  const minDistance=.20,radius=1.50,step=.025;
  if(!moving){
   const distance=Math.max(dist(goal,center),minDistance);
   const n=Math.max(2,Math.ceil((distance-minDistance)/step)+1);
   for(let i=0;i<n;i++){
    const r=distance-(distance-minDistance)*i/(n-1);
    const candidate=add(center,mul(dir,r));
    if(allFree(candidate,relevant,this.clearance))return candidate;
   }
  }
  // Angle is the primary key, distance-to-nominal the secondary key.
  const n=Math.max(2,Math.ceil((radius-minDistance)/step)+1);
  for(let degrees=0;degrees<=180;degrees+=5){
   const angles=degrees===0?[0]:[-degrees*Math.PI/180,degrees*Math.PI/180];
   let best=null,score=Infinity;
   for(const angle of angles){
    const ca=Math.cos(angle),sa=Math.sin(angle),u=[ca*dir[0]-sa*dir[1],sa*dir[0]+ca*dir[1]];
    for(let i=0;i<n;i++){
     const r=minDistance+(radius-minDistance)*i/(n-1),p=add(center,mul(u,r));
     const dd=dist(p,goal);
     if(dd>=score||!allFree(p,relevant,this.clearance))continue;
     best=p;score=dd;
    }
   }
   if(best)return best;
  }
  if(!this.warnedNoWhite){console.warn('[HMD-TAR] no free white basic target within 1.5m');this.warnedNoWhite=true;}
  return goal; // Newton retains the nominal basic target on total failure.
 }
 // Strict, one-way escape from a *clearance shell*, not through collision.
 // Use only if normal LOS rejects the root, exactly as Newton does.
 clearanceEscape(start,end,obs){
  const length=dist(start,end);if(length<.10||!Number.isFinite(length))return false;
  const n=Math.min(65,Math.max(3,Math.ceil(length/this.escapeSpacing)+1));
  for(const o of obs){
   const low=[Math.min(start[0],end[0]),Math.min(start[1],end[1])];
   const high=[Math.max(start[0],end[0]),Math.max(start[1],end[1])];
   if(!aabbOverlaps(low,high,o))continue;
   let beganNear=false,escaped=false,previousDistance=0;
   for(let i=0;i<n;i++){
    const p=add(start,mul(sub(end,start),i/(n-1)));
    const m=pointPolygonMeasure(p,o.poly);
    if(m.inside)return false; // never traverse solid geometry
    const near=m.d2<this.clearance*this.clearance-1e-10;
    if(i===0){beganNear=near;previousDistance=m.d2;continue;}
    if(!beganNear&&near)return false;
    if(beganNear){
     if(!escaped){
      if(m.d2<previousDistance-1e-8)return false;
      if(!near)escaped=true;
     }else if(near)return false;
    }
    previousDistance=m.d2;
   }
   if(beganNear&&!escaped)return false;
  }
  return true;
 }
 // Check a *short, partial* escape inside the clearance shell. Unlike
 // clearanceEscape(), the .20m waypoint need not reach full clearance yet;
 // every sampled point must remain outside solids and increase (or preserve)
 // its distance from every collider whose clearance is already violated.
 shortOutwardValid(start,end,obs,player){
  if(player&&dist(start,player)>=this.playerRadius-1e-6&&
      !playerFree(end,player,this.playerRadius))return false;
  if(player&&dist(start,player)<this.playerRadius-1e-6&&
      dist(end,player)<dist(start,player)-1e-5)return false;
  for(const o of obs){
   const low=[Math.min(start[0],end[0]),Math.min(start[1],end[1])];
   const high=[Math.max(start[0],end[0]),Math.max(start[1],end[1])];
   if(!aabbOverlaps(low,high,o))continue;
   const atStart=pointPolygonMeasure(start,o.poly);
   if(atStart.inside)return false;
   const beganNear=atStart.d2<this.clearance*this.clearance-1e-10;
   let before=atStart.d2;
   for(let j=1;j<=8;j++){
    const p=add(start,mul(sub(end,start),j/8));
    const m=pointPolygonMeasure(p,o.poly);
    if(m.inside)return false;
    const near=m.d2<this.clearance*this.clearance-1e-10;
    if(beganNear){
     if(m.d2<before-1e-8)return false;
    }else if(near)return false;
    before=m.d2;
   }
  }
  return true;
 }
 nearFurnitureEscape(center,obs,player){
  // This is intentionally limited to real furniture, not the HMD rear zone.
  // Starting INSIDE solid furniture stays with the existing safe fallback.
  const sources=[];
  for(const o of obs){
   if(o.id==='HMD')continue;
   const m=pointPolygonMeasure(center,o.poly);
   if(m.inside)return null;
   const d=Math.sqrt(m.d2);
   if(d>this.clearance+this.nearEscapeMargin)continue;
   let closest=null,best=Infinity;
   for(let i=0;i<o.poly.length;i++){
    const a=o.poly[i],b=o.poly[(i+1)%o.poly.length],ab=sub(b,a);
    const t=bound(dot(sub(center,a),ab)/Math.max(1e-12,dot(ab,ab)),0,1);
    const p=add(a,mul(ab,t)),d2=dot(sub(center,p),sub(center,p));
    if(d2<best){best=d2;closest=p;}
   }
   if(closest){const v=sub(center,closest);
    sources.push({distance:d,dir:norm(v)>1e-7?unit(v):unit(sub(center,centroid(o.poly)))});}
  }
  if(!sources.length)return null;
  sources.sort((a,b)=>a.distance-b.distance);
  const base=sources[0].dir;
  // Favour the nearest exterior normal, then try sides if other furniture
  // blocks the escape direction.  No winding through an actual footprint.
  for(const deg of [0,15,-15,30,-30,45,-45,60,-60,90,-90,120,-120,180]){
   const ang=deg*Math.PI/180,c=Math.cos(ang),s=Math.sin(ang);
   const dir=[c*base[0]-s*base[1],s*base[0]+c*base[1]];
   const point=add(center,mul(dir,this.nearEscapeStep));
   if(this.shortOutwardValid(center,point,obs,player))return point;
  }
  return null;
 }
 // A retreat leg may leave an already violated clearance shell, but cannot
 // enter another one, get closer to the offending convex polygon, or cross
 // solid geometry. Projection onto a convex polygon gives an outward
 // supporting normal, so its dot product tests the whole straight segment.
 rescueFallbackValid(start,end,player,obs){
  const travel=sub(end,start);
  if(!playerFree(end,player,this.playerRadius))return false;
  if(player){
   if(dist(start,player)>=this.playerRadius-1e-6){
    if(segmentPointDistance2(start,end,player)<this.playerRadius*this.playerRadius-1e-8)return false;
   }else if(dot(sub(start,player),travel)<-1e-8)return false;
  }
  if(!allFree(end,obs,this.clearance))return false;
  if(segmentFree(start,end,obs,this.clearance))return true;
  // A normal LOS failure can only be excused for a shell violated at start.
  const low=[Math.min(start[0],end[0]),Math.min(start[1],end[1])],
        high=[Math.max(start[0],end[0]),Math.max(start[1],end[1])];
  for(const o of obs){
   if(!aabbOverlaps(low,high,o))continue;
   const m=pointPolygonMeasure(start,o.poly);
   if(m.inside)return false;
   if(m.d2>=this.clearance*this.clearance-1e-10){
    if(!segmentFree(start,end,[o],this.clearance))return false;
   }else{
    const closest=this.rescueClosestPoint(start,o.poly);
    if(!closest||dot(sub(start,closest),travel)<-1e-9||
       !segmentFree(start,end,[o],0))return false;
   }
  }
  return true;
 }
 rescueClosestPoint(center,poly){
  let chosen=null,best=Infinity;
  for(let i=0;i<poly.length;i++){
   const a=poly[i],b=poly[(i+1)%poly.length],ab=sub(b,a);
   const t=bound(dot(sub(center,a),ab)/Math.max(1e-12,dot(ab,ab)),0,1);
   const p=add(a,mul(ab,t)),d2=dot(sub(center,p),sub(center,p));
   if(d2<best){best=d2;chosen=p;}
  }
  return chosen;
 }
 // Search fixed-radius retreat rings, longest first. Prefer the direction
 // away from the closest furniture and more clearance from adjacent pieces.
 // Keep recent retreat destinations/origins out of the next choice if possible.
 findRescueFallback(center,want,player,obs,recent){
  const max=Math.min(this.radius,this.rescueFallbackStep);
  const min=Math.min(max,this.rescueFallbackMinStep);
  if(!(min>0)||!allFree(center,obs,0))return null;
  let base=unit(sub(center,want)),nearest=Infinity;
  const furniture=obs.filter(o=>o.id!=='HMD');
  for(const o of furniture){
   const closest=this.rescueClosestPoint(center,o.poly);
   if(!closest)continue;
   const delta=sub(center,closest),distance=norm(delta);
   if(distance<nearest&&distance>1e-8){nearest=distance;base=unit(delta);}
  }
  let repeated=null;
  const rings=Math.max(1,Math.ceil((max-min)/.05));
  for(let ring=0;ring<=rings;ring++){
   const step=max-(max-min)*ring/rings;
   let best=null,score=-Infinity,repeatBest=null,repeatScore=-Infinity;
   for(let k=0;k<24;k++){
    const a=k*Math.PI/12,c=Math.cos(a),s=Math.sin(a);
    const dir=[c*base[0]-s*base[1],s*base[0]+c*base[1]];
    const p=add(center,mul(dir,step));
    if(!this.rescueFallbackValid(center,p,player,obs))continue;
    let gap=.80;
    for(const o of furniture)gap=Math.min(gap,Math.sqrt(pointPolygonMeasure(p,o.poly).d2));
    const value=gap+.10*dot(dir,base);
    if(recent.some(q=>dist(p,q)<.20)){
     if(value>repeatScore){repeatScore=value;repeatBest=p;}
    }else if(value>score){score=value;best=p;}
   }
   if(best)return best;
   if(!repeated&&repeatBest)repeated=repeatBest;
  }
  return repeated;
 }
 // Lock the selected retreat point until arrival, invalidation, or a new
 // stall. The graph is retried at its existing interval during this movement.
 rescueFallbackWaypoint(center,want,player,obs,now){
  let previous=this.rescueFallback;
  if(previous&&dist(previous.want,want)>=this.goalChange){
   previous=null;this.rescueFallback=null;
  }
  if(previous?.point){
   const remaining=dist(center,previous.point);
   const reach=Math.min(this.rescueFallbackReach,previous.initialDistance*.45);
   const valid=remaining>reach&&remaining<=this.radius+1e-8&&
     this.rescueFallbackValid(center,previous.point,player,obs);
   if(valid){
    if(previous.progressDistance-remaining>=this.moveThreshold){
     previous.progressDistance=remaining;previous.progressAt=now;
    }
    if(now-previous.progressAt<this.rescueFallbackStall)return previous.point;
   }
  }else if(previous&&now-previous.at<this.routeInterval&&
            dist(center,previous.origin)<this.moveThreshold)return null;
  const recent=previous?.recent?.slice()??[];
  if(previous?.point){
   recent.push(previous.origin,previous.point);
   while(recent.length>6)recent.shift();
  }
  const point=this.findRescueFallback(center,want,player,obs,recent);
  this.rescueFallback={point,want:want.slice(),origin:center.slice(),at:now,
    progressDistance:point?dist(center,point):0,progressAt:now,recent,
    initialDistance:point?dist(center,point):0};
  return point;
 }
 rescueReset(){this.rescue=null;this.routeCache=null;this.routeSide=0;this.rescueFallback=null;this.rescueGridAttempt=null;}
 freeCandidates(start,obs,player){
  const pts=[];
  for(const offset of this.offsets){
   const p=add(start,offset);
   if(playerFree(p,player,this.playerRadius)&&allFree(p,obs,this.clearance))pts.push(p);
  }
  return pts;
 }
 // Compute a collision-free visibility graph in the nearby XY region. A*
 // searches the full route, not just the first one or two obstructing boxes.
 // This runs only on a true rescue stall or when the cached route is invalid.
 visibilityRoute(center,want,player,fullObs,cornerExtra=this.routeCornerExtra){
  if(!allFree(center,fullObs,this.clearance))return null;
  const delta=sub(want,center),distance=norm(delta);
  if(distance<.15)return null;
  const planningGoal=add(center,mul(delta,Math.min(1,this.rescueGraphRadius/distance)));
  const nearby=fullObs.filter(o=>{
   const dx=Math.max(o.low[0]-center[0],0,center[0]-o.high[0]);
   const dy=Math.max(o.low[1]-center[1],0,center[1]-o.high[1]);
   return Math.hypot(dx,dy)<=this.rescueGraphRadius+.5;
  });
  // When the requested endpoint lies inside a collider, search for a nearby
  // valid endpoint rather than inventing an edge through solid furniture.
  let goal=planningGoal;
  if(!allFree(goal,fullObs,this.clearance)||!playerFree(goal,player,this.playerRadius)){
   const radial=unit(sub(planningGoal,center));let chosen=null,best=Infinity;
   for(let ring=.25;ring<=1.50+1e-8;ring+=.25)for(let k=0;k<24;k++){
    const angle=k*Math.PI/12,dir=[radial[0]*Math.cos(angle)-radial[1]*Math.sin(angle),
                                   radial[0]*Math.sin(angle)+radial[1]*Math.cos(angle)];
    const candidate=add(planningGoal,mul(dir,ring));
    if(!allFree(candidate,fullObs,this.clearance)||
       !playerFree(candidate,player,this.playerRadius))continue;
    const cost=dist(candidate,want)+.04*dist(candidate,center);
    if(cost<best){best=cost;chosen=candidate;}
   }
   if(!chosen)return null;
   goal=chosen;
  }
  const nodes=[center,goal];
  const corners=[];
  for(const o of nearby)for(const corner of offsetCorners(o.poly,this.clearance,cornerExtra)){
   if(dist(corner,center)>this.rescueGraphRadius+cornerExtra+.5||
      !allFree(corner,fullObs,this.clearance)||
      !playerFree(corner,player,this.playerRadius))continue;
   if(corners.some(c=>dist(c,corner)<.035))continue;
   corners.push(corner);
  }
  // The nearest, most promising corners are retained under dense furniture
  // layouts; a fixed node limit bounds CPU cost and memory use on Quest.
  corners.sort((a,b)=>(dist(a,center)+dist(a,goal))-(dist(b,center)+dist(b,goal)));
  nodes.push(...corners.slice(0,this.rescueGraphMaxNodes-2));
  const length=nodes.length,edgeMemo=new Map();
  const edge=(i,j)=>{
   const key=Math.min(i,j)*length+Math.max(i,j);
   if(edgeMemo.has(key))return edgeMemo.get(key);
   const a=nodes[i],b=nodes[j];
   let ok=segmentFree(a,b,nearby,this.clearance);
   if(ok&&player&&dist(center,player)>=this.playerRadius-1e-6&&
      segmentPointDistance2(a,b,player)<this.playerRadius*this.playerRadius-1e-8)ok=false;
   edgeMemo.set(key,ok);return ok;
  };
  const g=new Float64Array(length).fill(Infinity),parents=new Int16Array(length).fill(-1),
        closed=new Uint8Array(length),open=[0];g[0]=0;
  // A* with Euclidean admissible heuristic. Bias against flipping the side of
  // the previous route when a new search is genuinely required.
  for(let visits=0;open.length&&visits<length;visits++){
   let bestAt=0,bestCost=Infinity;
   for(let k=0;k<open.length;k++){
    const idx=open[k],score=g[idx]+dist(nodes[idx],goal);
    if(score<bestCost){bestCost=score;bestAt=k;}
   }
   const i=open.splice(bestAt,1)[0];if(closed[i])continue;
   if(i===1){
    const path=[];for(let at=1;at>=0;at=parents[at]){path.push(nodes[at]);if(at===0)break;}
    path.reverse();
    if(path.length<2||dist(path[0],center)>1e-6)return null;
    const direction=sub(want,center),first=path[1],side=Math.sign(cross(direction,sub(first,center)));
    return {path:path.map(p=>p.slice()),side,cost:g[i],want:want.slice(),index:1,
      horizonLimited:distance>this.rescueGraphRadius};
   }
   closed[i]=1;
   for(let j=1;j<length;j++){
    if(i===j||closed[j]||!edge(i,j))continue;
    const side=i===0?Math.sign(cross(delta,sub(nodes[j],center))):0;
    const switchCost=i===0&&this.routeSide&&side&&side!==this.routeSide?
      this.rescueSideSwitchPenalty:0;
    const score=g[i]+dist(nodes[i],nodes[j])+switchCost;
    if(score>=g[j]-1e-8)continue;
    g[j]=score;parents[j]=i;
    if(!open.includes(j))open.push(j);
   }
  }
  return null;
 }
 // Fine grid route for a narrow passage missed by the corner graph (e.g.
 // offset corners filtered by overlapping compound collider polygons).
 // The grid does not approximate the collision clearance: every node and
 // edge still uses the original polygon checks, including diagonal edges.
 rescueGridRoute(center,want,player,fullObs){
  const step=this.rescueGridStep,radius=Math.min(this.rescueGraphRadius,this.rescueGridRadius);
  if(!(step>0&&radius>=step)||!allFree(center,fullObs,this.clearance)||
     !playerFree(center,player,this.playerRadius))return null;
  const distance=dist(center,want);
  if(distance<.15)return null;
  const goal=add(center,mul(sub(want,center),Math.min(1,radius/distance)));
  if(!allFree(goal,fullObs,this.clearance)||!playerFree(goal,player,this.playerRadius))return null;
  const half=Math.ceil(radius/step),width=2*half+1,count=width*width;
  // Bound allocation even if configuration is changed.
  if(count>50000||this.rescueGridMaxExpanded<=0)return null;
  const nearby=fullObs.filter(o=>aabbOverlaps(
    [center[0]-radius-step,center[1]-radius-step],
    [center[0]+radius+step,center[1]+radius+step],o));
  const start=half*width+half,points=new Array(count),status=new Uint8Array(count);
  const point=i=>points[i]??(points[i]=[center[0]+(i%width-half)*step,
    center[1]+(Math.floor(i/width)-half)*step]);
  const free=i=>{
   if(status[i])return status[i]===1;
   const p=point(i),ok=dist(center,p)<=radius+1e-8&&
     allFree(p,nearby,this.clearance)&&playerFree(p,player,this.playerRadius);
   status[i]=ok?1:2;return ok;
  };
  const edgeFree=(a,b)=>segmentFree(a,b,nearby,this.clearance)&&
     (!player||segmentPointDistance2(a,b,player)>=this.playerRadius*this.playerRadius-1e-8);
  const g=new Float64Array(count).fill(Infinity),parent=new Int32Array(count).fill(-1),
        closed=new Uint8Array(count),heap=[];
  // Bounded min-heap keeps fallback cost predictable on Quest.
  const push=(id,f)=>{
   let i=heap.length;heap.push([id,f]);
   while(i){const up=(i-1)>>1;if(heap[up][1]<=f)break;
    heap[i]=heap[up];i=up;}
   heap[i]=[id,f];
  };
  const pop=()=>{
   const first=heap[0],last=heap.pop();if(!heap.length)return first;
   let i=0;while(2*i+1<heap.length){
    let child=2*i+1;
    if(child+1<heap.length&&heap[child+1][1]<heap[child][1])child++;
    if(heap[child][1]>=last[1])break;
    heap[i]=heap[child];i=child;
   }
   heap[i]=last;return first;
  };
  g[start]=0;push(start,distance);
  const dirs=[[1,0],[-1,0],[0,1],[0,-1],[1,1],[1,-1],[-1,1],[-1,-1]];
  let reached=-1,expanded=0;
  while(heap.length&&expanded<this.rescueGridMaxExpanded){
   const [i]=pop();if(closed[i])continue;
   closed[i]=1;expanded++;
   const a=point(i);
   // Attach the true goal directly when visible, rather than forcing a
   // rounded final cell to fit a very narrow opening.
   if(dist(a,goal)<=step*6+1e-8&&edgeFree(a,goal)){reached=i;break;}
   const x=i%width,y=Math.floor(i/width);
   for(const [dx,dy] of dirs){
    const nx=x+dx,ny=y+dy;
    if(nx<0||ny<0||nx>=width||ny>=width)continue;
    const j=ny*width+nx;
    if(closed[j]||!free(j))continue;
    const score=g[i]+step*Math.hypot(dx,dy);
    if(score>=g[j]-1e-10||!edgeFree(a,point(j)))continue;
    g[j]=score;parent[j]=i;push(j,score+dist(point(j),goal));
   }
  }
  if(reached<0)return null;
  const raw=[];for(let i=reached;i>=0;i=parent[i]){
   raw.push(point(i));if(i===start)break;
  }
  raw.reverse();if(!raw.length||dist(raw[0],center)>1e-8)return null;
  if(dist(raw[raw.length-1],goal)>1e-8)raw.push(goal);
  // String-pull the grid path using exact clearance, so Walking receives
  // meaningful lookahead targets instead of a succession of 5cm cells.
  const path=[raw[0]];
  for(let i=0;i<raw.length-1;){
   let j=raw.length-1;while(j>i+1&&!edgeFree(raw[i],raw[j]))j--;
   path.push(raw[j]);i=j;
  }
  if(path.length<2)return null;
  const side=Math.sign(cross(sub(want,center),sub(path[1],center)));
  return {path,side,cost:g[reached]+dist(point(reached),goal),want:want.slice(),index:1,
    horizonLimited:distance>radius};
 }
 // A temporary lookahead beyond an INTERMEDIATE A* vertex. Never mutate
 // the vertex itself or extend the last destination. Prefer the incoming
 // ray, then a visible portion of the outgoing edge or a shorter ray.
 rescueCornerPush(center,vertex,next,player,obs){
  const delta=sub(vertex,center),length=norm(delta);
  const reach=Math.min(this.radius,this.rescueCornerPushReach);
  if(length>this.rescueCornerPushTrigger||reach<=length+.025)return null;
  const safe=p=>{
   if(!playerFree(p,player,this.playerRadius)||
      !allFree(p,obs,this.clearance)||
      !segmentFree(center,p,obs,this.clearance))return false;
   if(!player)return true;
   // When outside the HMD exclusion circle, don't cross it. When already
   // inside, allow only a monotonically outward escape from the player.
   return dist(center,player)>=this.playerRadius-1e-6?
     segmentPointDistance2(center,p,player)>=this.playerRadius*this.playerRadius-1e-8:
     dot(sub(p,center),sub(center,player))>=-1e-8;
  };
  const ray=length>=.07?mul(delta,1/length):null;
  if(ray){
   const p=add(center,mul(ray,reach));
   if(safe(p))return p;
  }
  let best=null,bestLength=length+.025;
  const consider=p=>{
   const d=dist(center,p);
   if(d<=bestLength||d>reach+1e-8||!safe(p))return;
   best=p;bestLength=d;
  };
  // If the straight extension is blocked, advance along the planned next
  // edge (only as far as the segment is visible and within lookahead).
  const edge=sub(next,vertex),edgeLength=norm(edge);
  if(edgeLength>1e-8){
   const span=Math.min(edgeLength,reach+length);
   for(let i=16;i>=1;i--)
    consider(add(vertex,mul(edge,(span*i/16)/edgeLength)));
  }
  if(ray){
   // A nearby second obstacle may allow only part of the extension.
   for(let i=1;i<12;i++)
    consider(add(center,mul(ray,reach-(reach-length)*i/12)));
  }
  return best;
 }
 // Last-resort virtual target on the incoming ray: only the portion AFTER
 // the original, fully clearance-checked vertex may enter furniture.
 // Do not extend a final destination, an ill-defined ray or HMD exclusion.
 // Caller must try the next reachable graph node before using this command.
 rescueVirtualCornerPush(center,vertex,player,obs){
  const delta=sub(vertex,center),length=norm(delta);
  const reach=Math.min(this.radius,this.rescueCornerPushReach);
  if(length<.07||length>this.rescueCornerPushTrigger||reach<=length+.025)return null;
  if(!playerFree(vertex,player,this.playerRadius)||
     !allFree(vertex,obs,this.clearance)||
     !segmentFree(center,vertex,obs,this.clearance))return null;
  const point=add(center,mul(delta,reach/length));
  if(!playerFree(point,player,this.playerRadius))return null;
  if(player&&(dist(center,player)>=this.playerRadius-1e-6?
      segmentPointDistance2(center,point,player)<this.playerRadius*this.playerRadius-1e-8:
      dot(sub(point,center),sub(center,player))< -1e-8))return null;
  // The rear HMD polygon is stored in the same obstacle array as furniture.
  // Keep it fully protected, even beyond the original vertex.
  const protectedObs=obs.filter(o=>o.id==='HMD');
  if(!allFree(point,protectedObs,this.clearance)||
     !segmentFree(center,point,protectedObs,this.clearance))return null;
  return point;
 }
 // Prefer the existing safe extension, unless it is too short to induce
 // walking (reuse the existing .45m minimum reach). The only new fallback
 // is a virtual command beyond a verified intermediate vertex.
 rescueCornerCommand(center,vertex,next,player,obs){
  const push=this.rescueCornerPush(center,vertex,next,player,obs);
  const minReach=Math.min(this.radius,this.rescueCornerPushReach,this.rescueMinReach);
  if(push&&dist(center,push)>=minReach-1e-8)return {point:push,virtualCorner:false};
  const virtual=this.rescueVirtualCornerPush(center,vertex,player,obs);
  if(virtual)return {point:virtual,virtualCorner:true};
  return push?{point:push,virtualCorner:false}:null;
 }
 // Keep the farthest visible A* node as the heading even when the local
 // straight segment permits a longer command. Never overshoot that node.
 rescueWaypoint(route,center,player,fullObs,limit=this.radius){
  if(!route?.path?.length||route.path.length<2)return null;
  route.virtualCorner=false;
  const first=Math.max(1,Math.min(route.path.length-1,route.index??1));
  const last=route.path.length-1;
  const strictPlayer=route.mode==='RESCUE A* NARROW'||route.mode==='RESCUE GRID A*';
  const travelFree=p=>segmentFree(center,p,fullObs,this.clearance)&&
      (!strictPlayer||playerPathFree(center,p,player,this.playerRadius));
  let index=first;
  while(index<last&&dist(center,route.path[index])<=this.rescueCornerReach)index++;
  for(let j=last;j>=index;j--){
   const target=route.path[j],length=dist(center,target);
   if(length<.07||!travelFree(target))continue;
   const toward=d=>add(center,mul(sub(target,center),Math.min(1,d/length)));
   let p=toward(limit);
   // If the extension would cross the player, retain the normal lookahead.
   if(limit>this.radius&&length>this.radius&&
      (!playerFree(p,player,this.playerRadius)||!playerPathFree(center,p,player,this.playerRadius)))
    p=toward(this.radius);
   if(!playerFree(p,player,this.playerRadius)||
      !allFree(p,fullObs,this.clearance)||
      !travelFree(p))continue;
   route.index=j;
   if(j<last){
    const push=this.rescueCornerCommand(center,target,route.path[j+1],player,fullObs);
    if(push){route.virtualCorner=push.virtualCorner;return push.point;}
   }
   return p;
  }
  // Being inside the corner reach radius does not guarantee visibility of
  // the next vertex. Try the same safe lookahead before discarding the route.
  for(let j=index-1;j>=first;j--){
   const push=this.rescueCornerCommand(center,route.path[j],route.path[j+1],player,fullObs);
   if(push){route.index=j;route.virtualCorner=push.virtualCorner;return push.point;}
  }
  return null;
 }
 // Validate not just the next command but every remaining graph
 // segment, so moving a distant piece of furniture invalidates the route
 // before the agent enters a dead-end detour.
 rescuePathValid(route,player,fullObs){
  if(!route?.path?.length)return false;
  const path=route.path,index=Math.max(1,Math.min(path.length-1,route.index??1));
  for(let i=index;i<path.length;i++){
   if(!allFree(path[i],fullObs,this.clearance)||
      !playerFree(path[i],player,this.playerRadius))return false;
   if(i>index&&(!segmentFree(path[i-1],path[i],fullObs,this.clearance)||
     ((route.mode==='RESCUE A* NARROW'||route.mode==='RESCUE GRID A*')&&player&&
       segmentPointDistance2(path[i-1],path[i],player)<this.playerRadius*this.playerRadius-1e-8)))return false;
  }
  return true;
 }
 rescueTry(center,want,player,obs,now,fullPathObs=obs,arrivedAtSafe=false,limit=this.radius){
  // Do not start rescue when the final target is fully visible. Conversely,
  // local line-of-sight alone must not cancel a multi-furniture route.
  if(dist(want,center)<this.rescueMinGoal||
      (segmentFree(center,want,fullPathObs,this.clearance)&&
       allFree(want,fullPathObs,this.clearance))){this.rescueReset();return null;}
  if(!obs.length&&!this.rescue?.active&&!arrivedAtSafe){this.rescueReset();return null;}
  if(!this.rescue){
   this.rescue={at:now,root:center.slice(),want:want.slice(),active:false};
   if(!arrivedAtSafe)return null;
  }
  const r=this.rescue;
  if(!r.active&&!arrivedAtSafe){
   if(dist(r.want,want)>=this.goalChange||dist(r.root,center)>=this.moveThreshold){
    this.rescue={at:now,root:center.slice(),want:want.slice(),active:false};return null;
   }
   if(now-r.at<this.rescueStall)return null;
  }
  if(!r.active&&arrivedAtSafe)console.info('[SafeTarget] local safe target reached; start A*');
  r.active=true;
  const cache=this.routeCache;
  const changed=!!cache?.want&&dist(cache.want,want)>=this.goalChange;
  // Once the final leg of a horizon-limited route is visible, its endpoint
  // is only a planning boundary. Slide the command with the root until a
  // real obstruction requires a new route. Never skip an outstanding turn.
  const rollingTarget=route=>{
   if(!route.horizonLimited||route.index!==route.path.length-1||
      limit!==this.directRadius||dist(center,want)<=limit)return null;
   const p=add(center,mul(unit(sub(want,center)),limit));
   if(!segmentFree(center,p,fullPathObs,this.clearance)||
      !playerFree(p,player,this.playerRadius)||
      !playerPathFree(center,p,player,this.playerRadius))return null;
   route.rolling=true;
   route.point=p;
   return {point:p,mode:route.mode,rolling:true};
  };
  if(cache?.rolling&&!changed){
   const moving=rollingTarget(cache);
   if(moving)return moving;
  }
  // If straight travel is blocked, retire the old horizon while there is
  // still lookahead left. Require progress to avoid replanning every tick
  // with a short grid horizon. Keep real corners and occupied-goal offsets.
  const end=cache?.path?.at(-1);
  const refreshEnd=end&&dist(end,want)>1e-6&&(cache.horizonLimited?
    (cache.index===cache.path.length-1&&dist(center,end)<=limit+1e-8&&
      (dist(center,cache.root)>=this.rescueMinReach||dist(center,end)<=this.rescueMinReach)):
    (dist(center,end)<=this.rescueMinReach+1e-8&&allFree(want,fullPathObs,this.clearance)&&
      playerFree(want,player,this.playerRadius)));
  const reusable=!changed&&!cache?.rolling&&!refreshEnd;
  const waypoint=cache?.path&&reusable&&this.rescuePathValid(cache,player,fullPathObs)?
    this.rescueWaypoint(cache,center,player,fullPathObs,limit):null;
  if(waypoint){
   // Keep a single side and its waypoints while the original route is safe;
   // this avoids left/right oscillation on each 30Hz control tick.
   // Never cache a virtual target as a standalone valid graph waypoint:
   // re-derive it each tick from the current reachable intermediate node.
   const moving=rollingTarget(cache);
   if(moving)return moving;
   cache.point=cache.virtualCorner?null:waypoint;
   return {point:waypoint,mode:cache.mode??'RESCUE A*',virtualCorner:cache.virtualCorner};
  }
  const cachedValid=reusable&&!!(cache?.point&&
    dist(cache.point,center)>.30&&dist(cache.point,center)<=limit+1e-6&&
    playerFree(cache.point,player,this.playerRadius)&&
    allFree(cache.point,fullPathObs,this.clearance)&&
    segmentFree(center,cache.point,fullPathObs,this.clearance)&&
    ((cache.mode!=='RESCUE A* NARROW'&&cache.mode!=='RESCUE GRID A*'&&
      dist(cache.point,center)<=this.radius+1e-6)||
     playerPathFree(center,cache.point,player,this.playerRadius)));
  // Avoid repeated graph builds if no viable route exists. A genuinely
  // blocked cached waypoint invalidates immediately, regardless of interval.
  if(cache&&!cache.path&&now-cache.at<this.routeInterval){
   return cachedValid?{point:cache.point,mode:cache.mode??'RESCUE A*'}:null;
  }
  const accept=(selection,mode)=>{
   if(!selection)return null;
   selection.mode=mode;
   const next=this.rescueWaypoint(selection,center,player,fullPathObs,limit);
   if(!next)return null;
   if(selection.side)this.routeSide=selection.side;
   this.routeCache={...selection,at:now,root:center.slice(),point:selection.virtualCorner?null:next};
   this.rescueGridAttempt=null;
   return rollingTarget(this.routeCache)??{point:next,mode,virtualCorner:selection.virtualCorner};
  };
  let result=accept(this.visibilityRoute(center,want,player,fullPathObs),'RESCUE A*');
  if(!result&&allFree(center,fullPathObs,this.clearance)){
   // Retry narrower graph corners before asking the actor to retreat.
   // Only the extra corner offset changes; all collision tests still use
   // this.clearance. If the narrow graph fails, try the actual free grid.
   if(this.routeCornerExtraFallback<this.routeCornerExtra)
    result=accept(this.visibilityRoute(center,want,player,fullPathObs,
        Math.max(0,this.routeCornerExtraFallback)),'RESCUE A* NARROW');
   const last=this.rescueGridAttempt;
   if(!result&&(!last||now-last.at>=this.rescueGridRetry||
      dist(center,last.root)>=this.moveThreshold||dist(want,last.want)>=this.goalChange)){
    this.rescueGridAttempt={at:now,root:center.slice(),want:want.slice()};
    result=accept(this.rescueGridRoute(center,want,player,fullPathObs),'RESCUE GRID A*');
   }
  }
  if(result)return result;
  // Keep a still-reachable waypoint if a transient replan fails rather than
  // snapping the command back to the root or the nearest GRID point.
  if(cachedValid)return {point:cache.point,mode:cache.mode??'RESCUE A*'};
  this.routeCache={at:now,root:center.slice(),want:want.slice(),point:null,path:null};
  return null;
 }
 smooth(prev,raw,center,player,obs,avoidance,limit,now,rolling=false){
  if(!this.hasSafe||this.lastStamp===null){this.lastStamp=now;this.hasSafe=true;return raw;}
  const dt=bound(now-this.lastStamp,.001,.15);this.lastStamp=now;
  const delta=sub(raw,prev),length=norm(delta);if(length<=1e-6)return raw;
  const alpha=this.smoothTau<=0?1:1-Math.exp(-dt/this.smoothTau);
  let p=add(prev,mul(delta,Math.min(length*alpha,this.smoothSpeed*dt)/length));
  if(this.rescue?.active&&dist(raw,center)>=this.rescueMinReach&&dist(p,center)<this.rescueMinReach)p=raw;
  // For a moving horizon, smooth the heading only. The world-space speed
  // cap must not let Walking catch up to a temporary planning boundary.
  const radial=dist(p,center);
  if(rolling&&(radial<1e-6||dot(sub(p,center),sub(raw,center))<=0))return raw;
  if(rolling||radial>limit)p=add(center,mul(sub(p,center),limit/radial));
  if(avoidance&&!playerFree(p,player,this.playerRadius))return raw;
  if(!allFree(p,obs,this.clearance)||!segmentFree(center,p,obs,this.clearance)){
   // Clearance-shell escape interpolation is valid only if it maintains the
   // same monotonically outward ray. If not, use the validated raw waypoint.
   if(!this.clearanceEscape(center,p,obs))return raw;
  }
  return p;
 }
 resolve(root,want,player=null,unfrozen=true,hmdQuat=null,now=nowSeconds()){
  const center=root.slice(0,2),goal=want.slice(0,2),physicalPlayer=player?.slice(0,2)??null;
  if(this.prevFrozen===null)this.prevFrozen=!unfrozen;
  if(this.prevFrozen!==!unfrozen){this.rescueReset();this.hasSafe=false;this.lastStamp=null;this.prevFrozen=!unfrozen;}
  const old=this.safe.slice();const diff=sub(goal,center),length=norm(diff);
  const clipped=add(center,mul(diff,Math.min(1,this.radius/Math.max(length,1e-12))));
  const direct=add(center,mul(diff,Math.min(1,this.directRadius/Math.max(length,1e-12))));
  const all=this.collect(now);
  const relevant=[],directRelevant=[],heightRelevant=[];
  for(const o of all){
   if(o.top<root[2]-this.heightBelow||o.bottom>root[2]+this.heightAbove)continue;
   heightRelevant.push(o);
   const ne=Math.hypot(Math.max(o.low[0]-center[0],0,center[0]-o.high[0]),
       Math.max(o.low[1]-center[1],0,center[1]-o.high[1]));
   if(ne<=this.directRadius)directRelevant.push(o);
   if(ne<=this.radius)relevant.push(o);
  }
  // HMD rear zone affects the safe target only when tracking is live.
  if(unfrozen&&physicalPlayer&&hmdQuat){
   const hmd=this.hmdRear(physicalPlayer,hmdQuat);
   if(hmd){const near=Math.hypot(Math.max(hmd.low[0]-center[0],0,center[0]-hmd.high[0]),
           Math.max(hmd.low[1]-center[1],0,center[1]-hmd.high[1]));
    heightRelevant.push(hmd);
    if(near<=this.directRadius)directRelevant.push(hmd);
    if(near<=this.radius)relevant.push(hmd);}
  }
  this.obstacleCount=relevant.length;
  this.latestRelevant=directRelevant;
  const wasVirtual=this.virtualCornerTarget;
  let raw=clipped,context=relevant,avoidance=false,limit=this.radius,mode='DIRECT',virtualCorner=false,rolling=false;
  // Give an actually clear, full straight path priority over any cached
  // corner/wall route. This also prevents stale Rescue state making the agent
  // detour when the furniture or user target has moved out of the path.
  const fullDirectClear=allFree(goal,heightRelevant,this.clearance)&&
      segmentFree(center,goal,heightRelevant,this.clearance);
  const rescuedBefore=!!this.rescue?.active;
  // old is the actual previously published (smoothed) green Walking target,
  // not a freshly sampled GRID candidate or the constructor's [0,0].
  const arrivedAtSafe=this.hasSafe&&!fullDirectClear&&length>=this.rescueMinGoal&&
      dist(center,old)<=this.rescueSafeReach;
  // A clear LOCAL segment may occur halfway through an active detour while
  // the full goal is still hidden behind furniture. Do not reset Rescue in
  // that case, or when arrival at the old target requests a new full route.
  const localDirectClear=segmentFree(center,direct,directRelevant,this.clearance);
  if(localDirectClear&&(fullDirectClear||(!this.rescue?.active&&!arrivedAtSafe))){
   raw=direct;context=directRelevant;limit=this.directRadius;this.rescueReset();
  }else{
   avoidance=true;
   if(segmentFree(center,clipped,relevant,this.clearance)){
    raw=clipped;mode='NEAR DIRECT';
   }else{
    let best=null,bestDist=Infinity;
    const candidates=this.freeCandidates(center,relevant,physicalPlayer);
    for(const p of candidates){
     const score=dist(p,goal);
     if(score>=bestDist)continue;
     if(segmentFree(center,p,relevant,this.clearance)){best=p;bestDist=score;}
    }
    if(best){raw=best;mode='GRID';
     if(length>.35&&dist(raw,center)<.20&&playerFree(clipped,physicalPlayer,this.playerRadius)&&
         this.clearanceEscape(center,clipped,relevant)){
      raw=clipped;mode='CLEARANCE ESCAPE';}
    }else if(length>=.10&&playerFree(clipped,physicalPlayer,this.playerRadius)&&
              this.clearanceEscape(center,clipped,relevant)){
     raw=clipped;mode='CLEARANCE ESCAPE';
    }else{
     // Previous validated safe target can still be useful when no grid
     // waypoint is reachable. Otherwise choose root; never invent a path.
     if(dist(old,center)<=this.radius&&segmentFree(center,old,relevant,this.clearance)&&
        playerFree(old,physicalPlayer,this.playerRadius)){
      raw=old;mode='PREVIOUS';
     }else{raw=center;mode='ROOT FALLBACK';}
    }
   }
   // A blocked full goal plus arrival at the last safe target requests A*
   // immediately. Otherwise retain the original movement/time stall trigger.
   // Only the clear prefix of the goal ray is needed to extend lookahead.
   // Keep A* active until the full goal opens, including on cached routes.
   const rescueLimit=localDirectClear?this.directRadius:this.radius;
   const rescue=this.rescueTry(center,goal,physicalPlayer,relevant,now,heightRelevant,arrivedAtSafe,rescueLimit);
   if(rescue){
    raw=rescue.point;mode=rescue.mode;virtualCorner=!!rescue.virtualCorner;this.rescueFallback=null;
    rolling=!!rescue.rolling;
    if(rolling||dist(center,raw)>this.radius){limit=rescueLimit;context=directRelevant;}
   }
   else if(this.rescue?.active&&this.routeCache&&!this.routeCache.path&&
          (this.rescueFallback?.point||dist(raw,center)<this.rescueMinReach)){
    // Do not replace a usable regular target just because a graph failed.
    // When no meaningful walking target remains, retreat independently of
    // the graph. The existing rescue retry loop can take over as soon as
    // the root reaches a position from which A* succeeds.
    const escape=this.rescueFallbackWaypoint(center,goal,physicalPlayer,relevant,now);
    if(escape){raw=escape;mode='RESCUE FALLBACK';context=relevant;avoidance=true;}
   }else if(!this.rescue?.active&&localDirectClear){
    // Rescue has finished: restore the direct target.
    raw=direct;context=directRelevant;limit=this.directRadius;avoidance=false;mode='DIRECT';
   }
   // A failed search may still leave a clear local approach to the goal.
   if(mode==='NEAR DIRECT'&&localDirectClear&&playerFree(direct,physicalPlayer,this.playerRadius)&&
      playerPathFree(center,direct,physicalPlayer,this.playerRadius)){
    raw=direct;context=directRelevant;limit=this.directRadius;
   }
  }
  // If all reachable regular targets are under ~20cm from the root while it
  // is beside furniture, guide the Walking actor ~20cm OUT of the clearance
  // shell instead of commanding a zero-distance point at its feet.
  // This is NOT a Furniture-policy switch or a path through furniture.
  if(length>.35&&['ROOT FALLBACK','GRID','PREVIOUS'].includes(mode)&&
      dist(raw,center)<this.nearEscapeTrigger){
   const nudge=this.nearFurnitureEscape(center,relevant,physicalPlayer);
   if(nudge){raw=nudge;mode='NEAR ESCAPE';context=relevant;avoidance=true;}
  }
  // Newton's output smoothing does not invalidate a clearance escape. Check
  // the full path again; otherwise prefer the just-validated raw waypoint.
  const rawEscape=mode==='CLEARANCE ESCAPE'||mode==='NEAR ESCAPE'||mode==='RESCUE FALLBACK';
  // A stale lateral waypoint can keep the green marker curving even after
  // the true straight path opens. Do not carry Rescue smoothing across the
  // explicit full-LOS recovery: the new direct waypoint is already validated.
  const directRecovered=rescuedBefore&&fullDirectClear&&mode==='DIRECT';
  let result;
  // The virtual command has an exact incoming-ray geometry: interpolating
  // it may cut across the protected part of the path or pull it off the ray.
  // On leaving the exception, do not blend with the prior unsafe point.
  if(rawEscape||directRecovered||virtualCorner||wasVirtual){this.lastStamp=now;this.hasSafe=true;result=raw;}
  else result=this.smooth(old,raw,center,physicalPlayer,context,avoidance,limit,now,rolling);
  if(!virtualCorner&&(mode==='RESCUE A* NARROW'||mode==='RESCUE GRID A*'||
      (avoidance&&limit>this.radius))&&
     (!segmentFree(center,result,heightRelevant,this.clearance)||
      !playerPathFree(center,result,physicalPlayer,this.playerRadius)))
   result=raw;
  this.virtualCornerTarget=virtualCorner;
  this.safe=result;this.modeSet(mode);return result;
 }
 // Diagnostic/compatibility helper: use the same polygons as the last
 // policy target resolution (not an independent collision approximation).
 routeFree(from,to){return segmentFree(from,to,this.latestRelevant??[],this.clearance);}
}
function add3(a,b){return [a[0]+b[0],a[1]+b[1],a[2]+b[2]];}
function rotateQuat(q,v){
 const uv=[q[1]*v[2]-q[2]*v[1],q[2]*v[0]-q[0]*v[2],q[0]*v[1]-q[1]*v[0]];
 const uuv=[q[1]*uv[2]-q[2]*uv[1],q[2]*uv[0]-q[0]*uv[2],q[0]*uv[1]-q[1]*uv[0]];
 return [v[0]+2*(q[3]*uv[0]+uuv[0]),v[1]+2*(q[3]*uv[1]+uuv[1]),v[2]+2*(q[3]*uv[2]+uuv[2])];
}
function centroid(poly){return poly.reduce((v,p)=>add(v,p),[0,0]).map(x=>x/poly.length);}

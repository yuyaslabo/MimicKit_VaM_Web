// Standalone offline showcase: pre-registered XML furniture on a 3 m grid.
// No extra policy or geometry; ordinary FurnitureController handles approach,
// furniture motion, exit, and entry locking. Live ENV1 always owns the scene
// whenever the Bridge WebSocket is connected.
import {quatRotate} from './web_runtime.js';

// Keep the shared XML registry intact for live Bridge sessions.
export const demoAllowsFurniture=id=>String(id)!=='8303019';

const length2=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
const unit2=v=>{const n=Math.hypot(v[0],v[1]);return n>1e-8?[v[0]/n,v[1]/n]:[1,0];};

// Demo-only Walking player direction: point from the current robot Root to
// the *white/basic* location target. This is intentionally distinct from the
// green SafeTargetPlanner result and from Furniture TURN/APPROACH overrides.
// If the Root is exactly on the white marker, use robot heading as a stable
// fallback instead of relying on the offline UI's Player direction setting.
export function demoBasicTargetDirection(root, basicTarget, fallback=[1,0]){
  const dx=basicTarget[0]-root[0], dy=basicTarget[1]-root[1];
  const n=Math.hypot(dx,dy);
  if(Number.isFinite(n) && n>1e-6)return [dx/n,dy/n];
  const f=Math.hypot(fallback[0],fallback[1]);
  return Number.isFinite(f)&&f>1e-6?[fallback[0]/f,fallback[1]/f]:[1,0];
}

export class OfflineFurnitureDemo {
 constructor({scene,controller,onTarget=()=>{},random=Math.random,spacing=3,holdSeconds=15,enabled=true}){
  this.scene=scene;this.controller=controller;this.onTarget=onTarget;
  this.random=random;this.spacing=spacing;this.holdSeconds=holdSeconds;this.enabled=enabled;
  this.active=false;this.selected=null;this.policyStartedAt=null;this.placed=0;this.phase='Waiting';
  this.remaining='—';this.atom='none';this._lastSelected=null;this._retryAfter=0;
  // Grid coordinates are stable across the demo session and do not depend on
  // furniture world-body offsets, yaw or grid origin.
  this.gridCells=new Map();
  this._selectedInCycle=new Set(); // Only successful locks count toward the current round.
 }
 _shuffle(items){
  for(let i=items.length-1;i>0;i--){const j=Math.floor(this.random()*(i+1));[items[i],items[j]]=[items[j],items[i]];}
  return items;
 }
 _layout(root){
  const eligible=[...this.scene.assets.values()].filter(asset=>demoAllowsFurniture(asset.id));
  const randomized=this._shuffle(eligible.slice());
  const slots=[];
  // Stable 3 m lattice with randomized cell assignment. Prefer nearby rings
  // so the walking policy is not required to traverse an entire large map.
  for(let ring=1;ring<=20;ring++){
   const batch=[];
   for(let ix=-ring;ix<=ring;ix++)for(let iy=-ring;iy<=ring;iy++){
    if(Math.max(Math.abs(ix),Math.abs(iy))!==ring)continue;
    batch.push([ix,iy]);
   }
   slots.push(...this._shuffle(batch));
  }
  const positions=new Map(),used=[];
  this.gridCells.clear();
  for(const asset of randomized){
   const hx=(asset.nx-1)*asset.resolution/2,hy=(asset.ny-1)*asset.resolution/2;
   const radius=Math.hypot(hx,hy); // conservative nonoverlap, including rotated boxes
   let pose=null,selectedSlot=null;
   // Prefer a connected layout for placement only. Locks can span the entire grid.
   const adjacent=used.length?slots.filter(slot=>used.some(u=>
     Math.max(Math.abs(slot[0]-u.slot[0]),Math.abs(slot[1]-u.slot[1]))===1)):[];
   const candidates=adjacent.length?[...adjacent,...slots.filter(slot=>!adjacent.includes(slot))]:slots;
   for(const slot of candidates){
    if(used.some(u=>u.slot[0]===slot[0]&&u.slot[1]===slot[1]))continue;
    const center=[root[0]+slot[0]*this.spacing,root[1]+slot[1]*this.spacing];
    if(length2(center,root)<radius+1.25)continue; // leave initial spawn clear
    if(used.some(u=>length2(center,u.center)<radius+u.radius+.4))continue;
    selectedSlot=slot;
    // Random discrete yaw; all furniture remains upright for FurnitureScene.get().
    const yaw=Math.floor(this.random()*4)*Math.PI/2;
    const quat=[0,0,Math.sin(yaw/2),Math.cos(yaw/2)];
    const localCenter=[asset.origin[0]+hx,asset.origin[1]+hy,0];
    const offset=quatRotate(quat,localCenter);
    pose={id:asset.id,
      pos:[center[0]-offset[0],center[1]-offset[1],-asset.bottom-this.scene.offsetZ],
      quat};
    break;
   }
   if(pose){
    positions.set(asset.id,pose);
    this.gridCells.set(asset.id,selectedSlot.slice());
    used.push({center:[root[0]+selectedSlot[0]*this.spacing,root[1]+selectedSlot[1]*this.spacing],radius,slot:selectedSlot});
   }else console.warn('[Demo] No nonoverlapping grid slot for atom',asset.id);
  }
  return positions;
 }
 _approach(id,root){
  const nearest=this.scene.nearestOccupied(id,root);
  if(!nearest)return null;
  // Make a virtual pointing/HMD pose from the agent side of the furniture.
  // SafePointedApproach runs Newton's outside-footprint clearance checks.
  const f=this.scene.get(id);
  const origin=f?this.scene.worldXY(f,[f.asset.origin[0]+(f.asset.nx-1)*f.asset.resolution/2,
                                f.asset.origin[1]+(f.asset.ny-1)*f.asset.resolution/2]):nearest.world;
  const outward=unit2([root[0]-nearest.world[0],root[1]-nearest.world[1]]);
  const directions=[outward,[1,0],[-1,0],[0,1],[0,-1]];
  for(const dir of directions){
   const virtualHand=[nearest.world[0]+dir[0]*3,nearest.world[1]+dir[1]*3];
   const safe=this.controller.safePointedApproach({id,world:nearest.world},virtualHand);
   if(safe)return safe;
  }
  return null;
 }
 // Match VaM Demo's random rounds, keeping the ordinary offline approach.
 // Across rounds, try the previous lock last so other usable atoms go first.
 _tryChoose(ids,root){
  const candidates=this._shuffle(ids.filter(id=>id!==this._lastSelected));
  if(ids.includes(this._lastSelected))candidates.push(this._lastSelected);
  for(const id of candidates){
   const approach=this._approach(id,root);
   if(!approach||!this._lockApproach(id,approach))continue;
   this._selectedInCycle.add(id);
   this.selected=id;this.atom=String(id);this._lastSelected=id;
   this.policyStartedAt=null;this.remaining='—';this.phase='Approaching';this._retryAfter=0;
   const cell=this.gridCells.get(id);
   console.log(`[Demo] LOCK atom=${id} cell=${cell?.join(',')??'?'} target=${approach.target.map(v=>v.toFixed(2)).join(',')}`);
   return true;
  }
  return false;
 }
 _next(root,now){
  const available=[...this.scene.active.keys()].filter(id=>demoAllowsFurniture(id)&&this.scene.get(id)?.asset.roots.length>0);
  const unselected=available.filter(id=>!this._selectedInCycle.has(id));
  if(this._tryChoose(unselected,root))return;
  // End the round if all remaining atoms were tried and none could be
  // locked. Avoid retrying the same unsuccessful candidates in this tick.
  if(this._selectedInCycle.size){
   const previous=available.filter(id=>this._selectedInCycle.has(id));
   this._selectedInCycle.clear();
   if(this._tryChoose(previous,root))return;
  }
  this.selected=null;this.policyStartedAt=null;this.atom='none';this.remaining='—';
  this.phase=available.length?'No safe approach':(this.placed?'No climbable furniture':'No furniture XML');
  this._retryAfter=now+2000;
 }
 // Shared by the offline and VaM-synchronized showcases. Do not bypass
 // FurnitureController.enter(): it queues an ordinary EXIT before transfer.
 _lockApproach(id,approach){
  if(!this.controller.enter(id))return false;
  this.controller.manualTarget=approach.target.slice();
  this.controller.manualFacing=approach.facing.slice();
  this.controller.cooldown.delete(id);
  this.onTarget(approach.target,approach.facing);
  return true;
 }
 start(root,now){
  this.active=true;this.policyStartedAt=null;this.selected=null;this._lastSelected=null;
  this._selectedInCycle.clear();this._retryAfter=0;
  this.remaining='—';this.phase='Placing';
  this.controller.reset();this.controller.cooldown.clear();
  // Random initial elevation from reclining through the forward limit.
  this.controller.demoHeadAngleRange=[0,this.controller.maxElev];
  this.controller.demoRandom=this.random;
  const poses=this._layout(root);
  this.scene.setPoses(poses);this.placed=poses.size;
  console.log(`[Demo] Offline mode ON; ${poses.size} XML furniture at ${this.spacing}m grid intervals`);
  this._next(root,now);
 }
 stop(){
  if(!this.active)return false;
  this.active=false;this.selected=null;this.policyStartedAt=null;this.atom='none';
  this.remaining='—';this.phase='Bridge connected';this.placed=0;
  this.gridCells.clear();this._lastSelected=null;this._selectedInCycle.clear();
  this.controller.reset();this.controller.cooldown.clear();
  this.controller.demoHeadAngleRange=null;
  this.controller.demoRandom=Math.random;
  // The incoming live ENV1 packet repopulates this scene; never mix the
  // random demo poses with VaM positions after a reconnect.
  this.scene.setPoses(new Map());
  console.log('[Demo] OFF: live Bridge has priority; awaiting ENV1 furniture positions');
  return true;
 }
 robotReset(root,now){
  if(!this.active)return;
  this.selected=null;this.policyStartedAt=null;this.remaining='—';
  this.controller.cooldown.clear();this._next(root,now);
 }
 update(root,now,bridgeConnected){
  if(bridgeConnected||!this.enabled){
   const stopped=this.stop();
   this.phase=bridgeConnected?'Bridge connected':'Disabled';
   return stopped?'stopped':null;
  }
  if(!this.active){this.start(root,now);return 'started';}
  return this._updateActive(root,now);
 }
 _updateActive(root,now){
  if(this.selected===null){if(now>=this._retryAfter)this._next(root,now);return null;}
  // Demo dwell starts when the SELECTED furniture's 292D policy becomes
  // active. Never require XY footprint entry: some pieces cannot be climbed.
  // Incidental furniture activations during approach must not start this timer.
  if(this.policyStartedAt===null &&
     this.controller.stage==='active' && this.controller.id===this.selected){
   this.policyStartedAt=now;
   console.log(`[Demo] FURNITURE POLICY ON atom=${this.selected}; next choice after ${this.holdSeconds}s`);
  }
  if(this.policyStartedAt!==null){
   this.phase='Furniture timer';
   const remaining=this.holdSeconds-(now-this.policyStartedAt)/1000;
   this.remaining=Math.max(0,remaining).toFixed(1)+'s';
   if(remaining<=0){
    this.phase='Next furniture';
    this._next(root,now);
   }
  }else{
   this.phase='Approaching';this.remaining='Waiting for Furniture';
   // Recover from an ordinary furniture exit/cooldown or a reset without
   // discarding the chosen target. Do not interrupt transfers or retries.
   if(this.controller.stage==='idle'&&now>=this._retryAfter){
    this._retryAfter=now+3000;
    const id=this.selected,approach=this._approach(id,root);
    if(approach)this._lockApproach(id,approach);
   }
  }
  return null;
 }
}

// VaM-synchronized showcase. Share the offline demo's approach calculation,
// policy dwell timer and retry logic, but ENV1 owns all furniture poses.
import {OfflineFurnitureDemo,demoAllowsFurniture} from './offline_demo.js';

export class VaMFurnitureDemo extends OfflineFurnitureDemo{
 constructor(options){
  super({...options,enabled:false});
  this.phase='Disabled';
  this.available=0;
  this._selectedInCycle=new Set(); // Successfully locked atom IDs in the current round.
  // Randomize only the basic Walking target at a new demo selection.
  this.approachJitterRadius=1.0; // m, max XY offset from ordinary safe target (0 = off).
  this._approachPose=null;
  this._moveRetryAfter=0;
 }
 _available(){
  return [...this.scene.active.keys()].filter(id=>
   demoAllowsFurniture(id)&&this.scene.get(id)?.asset.roots.length>0);
 }
 _rememberPose(id){
  const pose=this.scene.get(id)?.pose;
  this._approachPose=pose?{pos:pose.pos.slice(),quat:pose.quat.slice()}:null;
 }
 _lockApproach(id,approach){
  if(!super._lockApproach(id,approach))return false;
  this._rememberPose(id);
  this._moveRetryAfter=0;
  return true;
 }
 // Randomize along the constant-distance contour of the furniture footprint.
 // The ordinary safe target provides the actual gap (normally 0.70m; its
 // safety fallbacks may use a smaller gap). Preserve that exact gap, not a
 // distance to the atom origin, so only the approach position changes.
 _randomizeApproach(id,approach){
  const maxOffset=this.approachJitterRadius;
  if(!approach||!(maxOffset>0))return approach;
  const original=this.scene.nearestOccupied(id,approach.target);
  if(!original||!(original.dist>1e-8))return approach;
  const gap=original.dist, tolerance=.001; // m, numerical projection tolerance only.
  const activeIds=[...this.scene.active.keys()];
  for(let i=0;i<12;i++){
   const angle=this.random()*2*Math.PI;
   const radius=Math.sqrt(this.random())*maxOffset;
   let target=[approach.target[0]+Math.cos(angle)*radius,
               approach.target[1]+Math.sin(angle)*radius];
   // Project each random point onto the original distance contour. The
   // nearest occupied cell can change during projection (e.g. at corners),
   // so recalculate it and verify the final gap against the whole footprint.
   for(let j=0;j<6;j++){
    const near=this.scene.nearestOccupied(id,target);
    if(!near||near.dist<=1e-8||this.scene.lookupWorld(id,target)[1])break;
    if(Math.abs(near.dist-gap)<=tolerance){
     const offset=Math.hypot(target[0]-approach.target[0],target[1]-approach.target[1]);
     if(offset>maxOffset+1e-6||offset<Math.min(.025,maxOffset*.1)||
        near.dist>this.controller.near+1e-6)break;
     // Same 20cm all-furniture clearance as the ordinary safe approach.
     if(!activeIds.every(atom=>this.scene.outsideClearance(atom,target,.20)))break;
     // Contour jitter may move a valid target around a high corner. Recheck
     // the final position with exactly the same entry-edge height rule.
     if(!this.controller.approachEdgeAllowed(id,target,near))break;
     return {...approach,target};
    }
    const scale=gap/near.dist;
    target=[near.world[0]+(target[0]-near.world[0])*scale,
            near.world[1]+(target[1]-near.world[1])*scale];
   }
  }
  return approach; // No valid contour point: retain the original safe target.
 }
 // Random choice without replacement within the current round. Preserve
 // the previous immediate-repeat avoidance even at a round boundary.
 _tryChoose(ids,root){
  const others=ids.filter(id=>id!==this._lastSelected);
  const candidates=[...this._shuffle(others),
   ...ids.filter(id=>id===this._lastSelected)];
  for(const id of candidates){
   const approach=this._randomizeApproach(id,this._approach(id,root));
   if(!approach||!this._lockApproach(id,approach))continue;
   this._selectedInCycle.add(id);
   this.selected=id;this.atom=String(id);this._lastSelected=id;
   this.policyStartedAt=null;this.remaining='Waiting for Furniture';
   this.phase='Approaching';this._retryAfter=0;
   console.log(`[VaM Demo] LOCK atom=${id} target=${approach.target.map(v=>v.toFixed(2)).join(',')}`);
   return true;
  }
  return false;
 }
 _next(root,now){
  const available=this._available();
  this.available=available.length;
  const unselected=available.filter(id=>!this._selectedInCycle.has(id));
  if(this._tryChoose(unselected,root))return;
  // A round ends when no unselected atom can actually be locked: either
  // all eligible atoms were chosen or the remaining ones lack a safe
  // approach. Do not repeat failed approach calculations in this tick.
  if(this._selectedInCycle.size){
   const previouslySelected=available.filter(id=>this._selectedInCycle.has(id));
   this._selectedInCycle.clear();
   console.log('[VaM Demo] Selection history reset; starting next round');
   if(this._tryChoose(previouslySelected,root))return;
  }
  this.selected=null;this.policyStartedAt=null;this.atom='none';
  this._approachPose=null;
  this.remaining='—';
  this.phase=available.length?'No safe approach':'No climbable furniture';
  this._retryAfter=now+2000;
 }
 start(root,now){
  this.active=true;this.selected=null;this.policyStartedAt=null;
  this._selectedInCycle.clear();
  this._lastSelected=this.controller.active?this.controller.id:null;
  this.remaining='—';this.atom='none';this._retryAfter=0;
  this._approachPose=null;this._moveRetryAfter=0;
  // Enabling while seated must not reset the robot or abruptly switch away
  // from its current Furniture policy. enter() transfers via ordinary EXIT.
  if(!this.controller.active)this.controller.reset();
  this.controller.cooldown.clear();
  this.controller.demoHeadAngleRange=[0,this.controller.maxElev];
  this.controller.demoRandom=this.random;
  this._next(root,now);
  if(this.selected===null)this.onTarget(root.slice(0,2),null);
  console.log('[VaM Demo] ON; existing ENV1 poses only');
 }
 stop(root=this.controller.lastRoot,heading=this.controller.lastHeading){
  if(!this.active)return false;
  this.active=false;this.selected=null;this.policyStartedAt=null;
  this._selectedInCycle.clear();
  this.atom='none';this.remaining='—';this.phase='Disabled';
  this.available=0;this._lastSelected=null;this._approachPose=null;
  this._retryAfter=0;this._moveRetryAfter=0;
  this.controller.demoHeadAngleRange=null;
  this.controller.demoRandom=Math.random;
  // Cancel pending demo entries/transfers. Keep a seated agent in Furniture
  // so the normal VaM controls can take over; finish an exit already underway.
  if(this.controller.stage!=='active'){
   if(root)this.controller.requestExit(root,heading);
   else this.controller.reset();
  }
  console.log('[VaM Demo] OFF; live furniture poses retained');
  return true;
 }
 // ENV1 can move a selected furniture while Walking/queued EXIT is using
 // a frozen basic target. Rebuild that target only after a meaningful pose
 // change, not on every (possibly jittery) incoming packet.
 _refreshMovedApproach(root,now){
  const id=this.selected,c=this.controller,previous=this._approachPose;
  if(!previous||c.locked!==id||!c.manualTarget||now<this._moveRetryAfter)return;
  const pose=this.scene.get(id)?.pose;if(!pose)return;
  const distance=Math.hypot(pose.pos[0]-previous.pos[0],pose.pos[1]-previous.pos[1]);
  const dot=Math.abs(pose.quat.reduce((sum,v,i)=>sum+v*previous.quat[i],0));
  if(distance<.10&&dot>Math.cos(5*Math.PI/180))return;
  this._moveRetryAfter=now+500;
  const approach=this._approach(id,root);
  if(!approach)return;
  if(c.stage==='turn'||c.stage==='approach'||c.stage==='settle'){
   this._lockApproach(id,approach); // restart pending gate for the new location
  }else{
   // Do not restart an in-progress EXIT from the previous furniture.
   c.manualTarget=approach.target.slice();c.manualFacing=approach.facing.slice();
   this._rememberPose(id);
   this.onTarget(approach.target,approach.facing);
  }
 }
 update(root,now,bridgeConnected,envReady,heading){
  if(!bridgeConnected||!this.enabled||!envReady){
   const stopped=this.stop(root,heading);
   this.phase=!this.enabled?'Disabled':!bridgeConnected?'Waiting for Bridge':'Waiting for ENV1';
   return stopped?'stopped':null;
  }
  const available=this._available();
  this.available=available.length;
  // The selected furniture or previous EXIT furniture can disappear from
  // ENV1. Remove invalid controller references before attempting transfer.
  const c=this.controller;
  if(c.id!==null&&!this.scene.get(c.id))c.reset();
  else if(c.locked!==null&&!this.scene.get(c.locked)){
   c.requestExit(root,heading);
  }
  if(!this.active){this.start(root,now);return 'started';}
  if(this.selected!==null&&!available.includes(this.selected)){
   this.selected=null;this.policyStartedAt=null;this._retryAfter=0;
   this._approachPose=null;
   this._next(root,now);
   if(this.selected===null)this.onTarget(root.slice(0,2),null);
   return null;
  }
  if(this.selected!==null)this._refreshMovedApproach(root,now);
  return this._updateActive(root,now);
 }
}

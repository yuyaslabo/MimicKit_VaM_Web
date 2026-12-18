import assert from 'node:assert/strict';
import {FurnitureAsset,FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';

const id=2167911;
const scene=new FurnitureScene(new Map([[id,new FurnitureAsset(id,[
  {pos:[0,0,.225],half:[.6,.45,.225],quat:[0,0,0,1]}
])]]));
scene.active.set(id,{pos:[0,0,0],quat:[0,0,0,1]});
const ctrl=new FurnitureController(scene);
const root=[0,0,.72],heading=0;
ctrl.id=id;ctrl.stage='active';ctrl.pair=[[0,0,.72],[0,0,1.15]];
assert.equal(ctrl.exitDistance,.60,'Root-to-target minimum search radius must stay 0.60m');
assert.equal(ctrl.exitClearance,.10,'the user-adjusted stall-retry completion clearance stays 0.10m');
assert.equal(ctrl.ordinaryExitClearance,.10,'ordinary completion clearance must stay 0.10m');
assert.equal(ctrl.ordinaryExitTargetClearance,.30,'ordinary goal footprint clearance is 0.30m');

// New ordinary EXIT goal is closer to furniture than the old 0.60m clearance,
// but must still be fully clear of the footprint by >=0.30m.
assert(ctrl.requestExit(root,heading));
const ordinary=ctrl.exitPair;
assert(ordinary,'ordinary EXIT must have a goal');
assert(scene.outsideClearance(id,ordinary[0],.30),'ordinary Root goal has >=0.30m furniture XY clearance');
assert.deepEqual(ordinary[0].slice(0,2),ordinary[1].slice(0,2),'Root/Head target XY stays identical');
assert(!scene.outsideClearance(id,ordinary[0],.60),'ordinary EXIT target does NOT retain old 0.60m clearance');
assert(Math.hypot(ordinary[0][0]-root[0],ordinary[0][1]-root[1])>=.60,
  'keep previous 0.60m minimum search distance from current Root');

// Direct/retry planner remains unchanged at 0.60m furniture clearance.
const retry=ctrl.findExit(root,heading,ctrl.exitDistance);
assert(retry);
assert(scene.outsideClearance(id,retry[0],.60),'stall retry retains 0.60m furniture clearance');
assert(retry[0][0]>ordinary[0][0],'retry target is farther than ordinary target on same ray');

// Ordinary completion should still occur at 0.10m, independently of 0.30m goal.
const nearEdge=[.75,0,.72];
assert(scene.outsideClearance(id,nearEdge,.10));
assert(!scene.outsideClearance(id,nearEdge,.15));
assert.equal(ctrl.update(nearEdge,heading,1000),false,'ordinary exit completes at 0.10m');
assert.equal(ctrl.stage,'idle');

// Stall-retry exit still requires its configured 0.10m clearance AND 0.20m outward progress.
ctrl.id=id;ctrl.stage='exit';ctrl._stallExit=true;ctrl._stallExitStart=[.56,0,.72];
ctrl._stallExitDir=[1,0];ctrl.exitPair=retry;
assert.equal(ctrl.update(nearEdge,heading,2000),true,'retry exit still needs 0.20m outward progress even when the clearance is met');
assert.equal(ctrl.stage,'exit');

console.log('PASS ordinary EXIT goal clearance 0.30m; retries and exit completion threshold unchanged');

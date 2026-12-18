import assert from 'node:assert/strict';
import {FurnitureAsset,FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';
const id=2167911;
const asset=new FurnitureAsset(id,[{pos:[0,0,.25],half:[.50,.50,.25],quat:[0,0,0,1]}]);
const scene=new FurnitureScene(new Map([[id,asset]]));
scene.active.set(id,{pos:[0,0,0],quat:[0,0,0,1]});
const fc=new FurnitureController(scene);
assert.equal(fc.near,1.00,'user-adjusted proximity threshold is 1.00m');
assert.equal(fc.basicGate,.30,'Newton manual basic-target gate is 0.30m');
assert.equal(fc.turnAngleDeg,25);
assert.equal(fc.approachDistance,.20);
assert.equal(fc.switchDistance,.60);
fc.locked=id;fc.manualTarget=[-1.53,0];fc.stage='pending';
// At the white target but more than 1.00m from the furniture: no TURN.
assert.equal(fc.update([-1.53,0,.8],0,1000,[-2,0,.8],true,fc.manualTarget),false);
assert.equal(fc.stage,'pending');
assert.equal(fc.walkingOverride,null);
// Within 1.00m AND 0.30m of white target: TURN aims position at white target.
assert.equal(fc.update([-1.48,0,.8],0,1100,[-2,0,.8],true,fc.manualTarget),false);
assert.equal(fc.stage,'turn');
assert.deepEqual(fc.walkingOverride.target,fc.manualTarget);
assert(Math.abs(fc.walkingOverride.localTarget[0]-(fc.manualTarget[0]-(-1.48)))<1e-8);
const duringTurn=fc.walkingOverride.target.slice();
// Only after turning to face away from furniture does the backward target appear.
assert.equal(fc.update([-1.48,0,.8],Math.PI,1200,[-2,0,.8],true,fc.manualTarget),false);
assert.equal(fc.stage,'approach');
assert(fc.walkingOverride.target[0]>duringTurn[0]+.5);
const nearest=scene.nearestOccupied(id,[-1.48,0,.8]);
const expected=nearest.dist-fc.approachDistance;
assert(Math.abs(fc.walkingOverride.target[0]-(-1.48+expected))<.03);
// Manual basic target remains frozen through both TURN and APPROACH.
assert.deepEqual(fc.manualTarget,[-1.53,0]);
console.log('PASS user-adjusted 1.00m near gate + 0.30m basic gate; TURN then backward goal then Furniture 0.60m.');

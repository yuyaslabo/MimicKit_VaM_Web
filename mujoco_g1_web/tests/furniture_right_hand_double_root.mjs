import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {fileURLToPath} from 'node:url';
import {dirname,join} from 'node:path';
import {FurnitureAsset,FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';

// Wiring guard: the tracked RIGHT hand (already converted to MuJoCo world)
// is used for the double trigger, not the robot root or the HMD position.
const main=readFileSync(join(dirname(fileURLToPath(import.meta.url)),'../src/main.js'),'utf8');
assert.match(main,/if\(furnitureController\?\.active\)\s*\{\s*\/\/ Furniture ACTIVE:[\s\S]*?furnitureController\.requestRefresh\(hand,calcHeading\(getState\(\)\.rootRot\),true\)/);
assert.match(main,/if\(name==='left'\)[\s\S]*?else\s*\{[\s\S]*?furnitureController\.requestRefresh\(hand,/);

const id=123;
const asset=new FurnitureAsset(id,[{
  pos:[0,0,.2],half:[.75,.65,.2],quat:[0,0,0,1]
}]);
assert.equal(asset.rootInsetUsed,.30);
const scene=new FurnitureScene(new Map([[id,asset]]));
scene.active.set(id,{pos:[1.2,-1.8,.1],quat:[0,0,0,1]});
const c=new FurnitureController(scene);
c.stage='active';c.id=id;
const robotRoot=[.9,-2.0,.75];
const leftHand=[.80,-2.0,2.5];
const rightHand=[1.66,-1.40,-5]; // Deliberately absurd Z: XY-only targeting.
const localHand=scene.localXY(scene.get(id),rightHand);
const nearest=asset.roots.reduce((a,b)=>
  Math.hypot(b[0]-localHand[0],b[1]-localHand[1]) <
  Math.hypot(a[0]-localHand[0],a[1]-localHand[1]) ? b : a);

assert.equal(c.requestRefresh(robotRoot,0),true,'existing GUI refresh still works');
const original=c.pair[0].slice();
assert.equal(c.requestRefresh(rightHand,0,true),true,'right double selects nearest Root to hand XY');
for(let i=0;i<3;i++)assert(Math.abs(c.pair[0][i]-nearest[i])<1e-8,
  `hand nearest local Root coordinate ${i}: ${c.pair[0][i]} vs ${nearest[i]}`);
assert(Math.hypot(c.pair[0][0]-original[0],c.pair[0][1]-original[1])>.25,
  'hand targeting differs visibly from robot-root targeting');
const v=c.pair[1].map((n,i)=>n-c.pair[0][i]);
const elevation=Math.atan2(v[2],Math.hypot(v[0],v[1]))*180/Math.PI;
assert(Math.abs(elevation-c.maxElev)<1e-6,
  'right-double retains the existing max Head elevation');
assert.equal(c._activeWindow,null,'refresh clears active stall timer');

// Changing only the hand height must not change the chosen Root XY.
const xy=c.pair[0].slice(0,2);
assert.equal(c.requestRefresh([rightHand[0],rightHand[1],100],0,true),true);
assert.deepEqual(c.pair[0].slice(0,2),xy);

// Invalid hand tracking is ignored rather than moving Root to an arbitrary location.
const prior=c.pair;
assert.equal(c.requestRefresh([NaN,0,0],0,true),false);
assert.strictEqual(c.pair,prior);

// Furniture EXIT still ignores right-double Root/Head refresh.
c.stage='exit';
assert.equal(c.requestRefresh(rightHand,0,true),true);
assert.strictEqual(c.pair,prior);

console.log('PASS: right double updates Root to right-hand XY nearest inset candidate; Head max angle, GUI and EXIT behavior retained.');

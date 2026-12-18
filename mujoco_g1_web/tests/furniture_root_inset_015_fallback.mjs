import assert from 'node:assert/strict';
import {FurnitureAsset, FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';

const box=(x,y,halfX,halfY,top=0.4)=>({
  pos:[x,y,top/2],half:[halfX,halfY,top/2],quat:[0,0,0,1]
});
const make=(id,boxes)=>new FurnitureAsset(id,boxes,0.025);
const near=(a,b,tolerance=0.06)=>Math.abs(a-b)<tolerance;

// 1: Wide furniture still uses the original 0.30m interior pool.
const wide=make(1,[box(0,0,0.55,0.65)]);
assert.equal(wide.rootInsetUsed,0.30);
assert(wide.roots.length>0);
assert(wide.roots.every(([x,y])=>Math.abs(x)<=0.55-0.30+0.03 && Math.abs(y)<=0.65-0.30+0.03));

// 2: A 0.44m-wide surface cannot hold a 0.30m margin but can hold 0.15m.
const medium=make(2,[box(0,0,0.22,0.70)]);
assert.equal(medium.rootInsetUsed,0.15);
assert(medium.roots.length>0);
assert(medium.roots.every(([x,y])=>Math.abs(x)<=0.22-0.15+0.03 && Math.abs(y)<=0.70-0.15+0.03));

// 3: 0.20m-wide backrest: both inset searches fail. Preserve central
// points, not the entire 1.50m long edge (old behavior).
const thin=make(3,[box(0,0,.10,.75)]);
assert.equal(thin.rootInsetUsed,0);
assert(thin.roots.length>0);
assert(thin.roots.every(([x,y])=>Math.abs(x)<.055 && Math.abs(y)<.19),
  'narrow-surface fallback should favor the center line AND its midpoint');

// 4: 0.045m narrow strip still produces a valid near-center root.
const wall=make(4,[box(0,0,.0225,.83)]);
assert.equal(wall.rootInsetUsed,0);
assert(wall.roots.length>0);
assert(wall.roots.every(([x,y])=>Math.abs(x)<.035 && Math.abs(y)<.19));

// 5: Two separate narrow surfaces at different heights must EACH retain a
// center point; using the whole furniture centroid would miss one surface.
const twoLevels=make(5,[box(-.7,0,.09,.48,.35),box(.7,0,.09,.50,.60)]);
assert.equal(twoLevels.rootInsetUsed,0);
assert(twoLevels.roots.some(([x,y,z])=>near(x,-.7)&&Math.abs(y)<.18&&near(z,.35+.14)));
assert(twoLevels.roots.some(([x,y,z])=>near(x,.7)&&Math.abs(y)<.18&&near(z,.60+.14)));

// 6: Real selection should be able to choose a narrow surface target.
const scene=new FurnitureScene(new Map([[5,twoLevels]]));
scene.active.set(5,{pos:[0,0,0],quat:[0,0,0,1]});
const c=new FurnitureController(scene);
const pair=c.selectPair(5,[.8,0,.6],0);
assert(pair && pair[0][0]>.55,'agent nearest right-hand surface can still select its own central root');

// 7: No eligible top remains no pool (do not fabricate a bogus root).
const low=make(6,[box(0,0,.08,.75,.05)]);
assert.equal(low.roots.length,0);

console.log('PASS furniture root inset fallback: 0.30m -> 0.15m -> height-aware per-surface central points');

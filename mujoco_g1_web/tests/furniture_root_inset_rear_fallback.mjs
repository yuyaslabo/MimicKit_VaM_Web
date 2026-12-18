import assert from 'node:assert/strict';
import {FurnitureAsset,FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';

const box=(x,y,hx,hy,top=.40)=>({pos:[x,y,top/2],half:[hx,hy,top/2],quat:[0,0,0,1]});
const make=(id,boxes)=>new FurnitureAsset(id,boxes,.025);
const near=(a,b,tol=.027)=>Math.abs(a-b)<tol;
const sceneFor=asset=>{
 const scene=new FurnitureScene(new Map([[asset.id,asset]]));
 scene.active.set(asset.id,{pos:[0,0,0],quat:[0,0,0,1]});
 return new FurnitureController(scene);
};

// 1: Surfaces wide enough for a 0.30m margin retain the original inset pool.
const wide=make(1,[box(0,0,.55,.65)]);
assert.equal(wide.rootInsetUsed,.30);
assert(wide.roots.length>0);
assert(wide.roots.every(([x,y])=>Math.abs(x)<=.55-.30+.03&&Math.abs(y)<=.65-.30+.03));
const wideCtrl=sceneFor(wide);
const wideRoot=wideCtrl.selectPair(1,[.40,.08,.5],0)[0];
const wideNearest=wide.roots.reduce((a,b)=>Math.hypot(b[0]-.4,b[1]-.08)<Math.hypot(a[0]-.4,a[1]-.08)?b:a);
assert(near(wideRoot[0],wideNearest[0])&&near(wideRoot[1],wideNearest[1]),
 'existing nearest-root behavior should be retained on inset furniture');

// 2: On medium furniture the 0.15m inset must NOT be used anymore.
const medium=make(2,[box(0,0,.22,.70)]);
assert.equal(medium.rootInsetUsed,0,'do not retry with 0.15m');
assert(medium.roots.some(([x,y])=>x<-.19&&y<-.60),
 'keep eligible edge points, not the former 0.15m reduced candidate pool');
const mediumCtrl=sceneFor(medium);
const forward=mediumCtrl.selectPair(2,[.65,.08,.55],0)[0];
assert(near(forward[0],Math.min(...medium.roots.map(r=>r[0]))),
 'facing +X means deepest rear is the minimum X edge');
assert(Math.abs(forward[1]-.08)<.027,
 'for equally deep candidates choose the one aligned with agent lateral XY');
const reversed=mediumCtrl.selectPair(2,[-.65,-.12,.55],Math.PI)[0];
assert(near(reversed[0],Math.max(...medium.roots.map(r=>r[0]))),
 'facing -X should reverse the deepest rear edge');
assert(Math.abs(reversed[1]+.12)<.027);
const sideways=mediumCtrl.selectPair(2,[.10,.90,.55],Math.PI/2)[0];
assert(near(sideways[1],.70-.60),
 'entry along the long axis should stop 60cm from the entry edge');
assert(Math.abs(sideways[0]-.10)<.027);

// 3: Very thin backs and armrests do NOT collapse to a central point anymore.
const thin=make(3,[box(0,0,.0225,.83)]);
assert.equal(thin.rootInsetUsed,0);
assert(thin.roots.some(r=>r[1]<-.75)&&thin.roots.some(r=>r[1]>.75));
const thinCtrl=sceneFor(thin);
const thinPair=thinCtrl.selectPair(3,[0,1,.5],Math.PI/2);
assert(near(thinPair[0][1],Math.max(...thin.roots.map(r=>r[1]))-.60));

// 4: Right-double hand XY targeting is still authoritative for narrow furniture.
mediumCtrl.stage='active';mediumCtrl.id=2;
const hand=[.20,.62,123];
assert.equal(mediumCtrl.requestRefresh(hand,0,true),true);
const closest=medium.roots.reduce((a,b)=>Math.hypot(b[0]-hand[0],b[1]-hand[1])<Math.hypot(a[0]-hand[0],a[1]-hand[1])?b:a);
assert.deepEqual(mediumCtrl.pair[0],closest,
 'right hand double must choose the closest Root to the hand, even without inset');
const guiRoot=[.65,0,.6];
assert.equal(mediumCtrl.requestRefresh(guiRoot,0),true);
assert(near(mediumCtrl.pair[0][0],Math.min(...medium.roots.map(r=>r[0]))),
 'GUI refresh follows rear-most fallback unless right hand selection is explicitly requested');

// 5: A blocked Head ray must not move the chosen rear-most Root.
const rootBefore=mediumCtrl.pair[0].slice();
const lookup=medium.lookup.bind(medium);
medium.lookup=()=>[100,true]; // force all Head-ray clearance tests to fail
assert.equal(mediumCtrl.requestRefresh(guiRoot,0),true);
assert.deepEqual(mediumCtrl.pair[0],rootBefore);
medium.lookup=lookup;

// 6: Without any eligible surface, do not invent a Root.
const low=make(6,[box(0,0,.08,.75,.05)]);
assert.equal(low.roots.length,0);
assert.equal(sceneFor(low).selectPair(6,[0,0,.5],0),null);

// 7: Previously even one degree sent the Root to the opposite corner, 1.99m away.
const bench=make(7,[box(0,0,.20,1)]);
assert.equal(bench.rootInsetUsed,0);
const seat=sceneFor(bench);
for(const sign of [-1,1]){
 for(const degrees of [0,1,10,25,45]){
  const angle=sign*degrees*Math.PI/180;
  const [x,y]=seat.selectPair(7,[.70,sign*.95,.7],angle)[0];
  assert(near(x,-.20,1e-6),'reach the back edge across the 40cm seat');
  const dy=sign*.95-y,dx=.20-x;
  assert(Math.hypot(dx,dy)<=.60+1e-9,'stay local to the entry side');
  assert(Math.abs(Math.atan2(dy,dx)-angle)<=25*Math.PI/180+1e-9,'stay inside the rear sector');
  if(degrees<=1)assert(near(y,sign*.95,1e-6),'sub-grid depth differences should not pull sideways');
 }
}
// A corner approach on a translated and rotated bench, through TURN -> ACTIVE.
const yaw=.72;
seat.scene.active.set(7,{pos:[3,-2,0],quat:[0,0,Math.sin(yaw/2),Math.cos(yaw/2)]});
const world=p=>seat.scene.worldXY(seat.scene.get(7),p);
const start=[...world([.55,1.35]),.8];
seat.enter(7);
seat.update(start,yaw+Math.PI/4,1000,null,true);
assert.equal(seat.stage,'active');
const [x,y]=seat.pair[0];
assert(near(x,-.20)&&near(y,.60),'the rotated corner approach should still seat locally');
// A hand may deliberately request the other end of the same bench.
assert(seat.requestRefresh([...world([-.2,-1]),.5],yaw,true));
assert(near(seat.pair[0][1],-1,1e-6));
// An empty outward sector should keep the nearest eligible point.
const outward=seat.selectPair(7,start,yaw-3*Math.PI/4)[0];
assert(near(outward[0],.20,1e-6)&&near(outward[1],1,1e-6));

// 8: The single rear ray missed the tilted seat at both corners, even
// though the 22 degree heading error was within the TURN threshold.
const rad=Math.PI/180;
for(const sign of [-1,1]){
 const angle=sign*21*rad,co=Math.cos(angle),si=Math.sin(angle);
 const tilted=make(8,[{...box(0,0,.2,1),quat:[0,0,Math.sin(angle/2),Math.cos(angle/2)]}]);
 const ctrl=sceneFor(tilted);
 const pos=[.70*co-sign*1.01*si,.70*si+sign*1.01*co,.8];
 const entry=[-.175,sign];
 const h=Math.atan2(pos[1]-entry[1],pos[0]-entry[0])-sign*22*rad;
 ctrl.enter(8);
 ctrl.update(pos,h,1000,null,true);
 assert.equal(ctrl.stage,'active');
 const dx=entry[0]-ctrl.pair[0][0],dy=entry[1]-ctrl.pair[0][1];
 assert(Math.hypot(dx,dy)>.37 && Math.hypot(dx,dy)<=.60);
 assert(Math.abs(Math.atan2(dy,dx)-h)<=25*rad+1e-9);
}

// 9: Include the sector edges, reject deeper points just outside them,
// and keep the angular setting independent of the walking TURN threshold.
const fixture=make(9,[box(0,0,.2,1)]);
const probe=sceneFor(fixture);
probe.turnAngleDeg=60;
const point=(deg,d)=>[-d*Math.cos(deg*rad),d*Math.sin(deg*rad),.54];
for(const sign of [-1,1]){
 const edge=point(sign*25,.60);
 fixture.roots=[[0,0,.54],point(0,.601),point(sign*25.01,.59),edge,point(0,.35)];
 const select=()=>probe.selectPair(9,[.5,0,.8],0)[0];
 assert.deepEqual(select(),edge);
 fixture.roots=fixture.roots.filter(r=>r!==edge);
 assert.deepEqual(select(),point(0,.35));
}
console.log('PASS: 0.30m inset, rear sector +/-25 degrees, 0.60m radius, tilted corners and hand XY');

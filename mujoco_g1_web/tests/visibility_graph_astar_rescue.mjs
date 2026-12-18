import assert from 'node:assert/strict';
import {performance} from 'node:perf_hooks';
import {SafeTargetPlanner} from '../src/target_navigation.js';

const geom=(half)=>({pos:[0,0,0],half,quat:[0,0,0,1]});
function makeScene(rectangles){
 const active=new Map(),assets=new Map();
 rectangles.forEach(([id,x,y,hx,hy])=>{
  active.set(id,{pos:[x,y,0],quat:[0,0,0,1]});
  assets.set(id,{geoms:[geom([hx,hy,.4])]});
 });
 return {active,assets,offsetZ:.02};
}
const near=(a,b,e=.001)=>Math.abs(a-b)<e;
const distance=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
const walls=makeScene([
 [1,1.0,0,.15,1.2],
 [2,2.5,-.45,.15,.95],
 [3,3.7,.55,.15,.85],
]);
const p=new SafeTargetPlanner(walls),root=[0,0,.8],goal=[5,0];
const t0=performance.now();
const before=p.resolve(root,goal,null,true,null,1);
assert.notEqual(p.mode,'RESCUE A*','A* is not run before a genuine 1.5s stall');
const output=p.resolve(root,goal,null,true,null,2.6);
assert.equal(p.mode,'RESCUE A*');
assert(p.rescue?.active,'stall enables path-search mode');
assert(p.routeCache.path.length>=4,`multi-furniture route contains turns: ${JSON.stringify(p.routeCache.path)}`);
assert(p.routeCache.path.length<=p.rescueGraphMaxNodes,'bounded graph');
assert(distance(root,output)<=1.2+1e-8,'policy lookahead stays at most 1.2m');
assert(distance(root,output)>=.45,'rescue should not place a target at the root');
assert(p.routeFree(root,output),'immediate A* waypoint has safe line of sight');
for(let i=1;i<p.routeCache.path.length;i++){
 const a=p.routeCache.path[i-1],b=p.routeCache.path[i];
 assert(p.routeFree(a,b),`all graph edges safe: ${a} -> ${b}`);
}
const oldRoute=p.routeCache.path,oldSide=p.routeSide;
// Neither a small HMD target movement nor elapsed time should change a safe route.
p.resolve(root,[5,.08],null,true,null,5.1);
assert.strictEqual(p.routeCache.path,oldRoute,'preserve cached path despite elapsed time');
assert.equal(p.routeSide,oldSide,'preserve left/right avoidance side');
const wp1=p.routeCache.point.slice();
p.resolve(root,[5,.09],null,true,null,5.3);
assert(distance(wp1,p.routeCache.point)<1e-7,'stable reference waypoint when root does not move');
// Progress along the first A* segment: the active waypoint must advance.
const forward=[root[0]+.65*wp1[0],root[1]+.65*wp1[1],.8];
const next=p.resolve(forward,goal,null,true,null,5.5);
assert(p.routeFree(forward,next),'intermediate waypoint remains visible after forward motion');
assert(distance(next,forward)<=1.2+1e-8);
// A clear full path returns DIRECT at once, not after a new stall window.
const clear=p.resolve([0,3.5,.8],[5,3.5],null,true,null,5.8);
assert.equal(p.mode,'DIRECT');
assert.equal(p.rescue,null);
assert(near(clear[0],2)&&near(clear[1],3.5));
console.log(`PASS visibility graph/A*: 3-obstacle routing, clearance, 1.2m lookahead, 1.5s delay, path retention, advancement, immediate DIRECT; ${Math.round(performance.now()-t0)}ms`);

// A relocated furniture must invalidate a now-blocked cached path. It must
// NEVER continue to command an unsafe waypoint through the new collider.
const moving=makeScene([[4,1,0,.15,1.2]]);
const d=new SafeTargetPlanner(moving);
d.resolve(root,[3,0],null,true,null,1);
d.resolve(root,[3,0],null,true,null,2.6);
assert.equal(d.mode,'RESCUE A*');
const prevWaypoint=d.routeCache.point.slice();
moving.active.get(4).pos=[prevWaypoint[0],prevWaypoint[1],0];
const shifted=d.resolve(root,[3,0],null,true,null,3.0);
assert(distance(shifted,prevWaypoint)>.08||d.mode!=='RESCUE A*','a moved obstacle invalidates the unsafe waypoint');
assert(d.mode!=='RESCUE A*'||d.routeFree(root,shifted),'retained/replanned route is collision free');
console.log('PASS dynamic obstacle move invalidates cached unsafe route');

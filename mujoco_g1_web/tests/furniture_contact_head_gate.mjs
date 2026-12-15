import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {fileURLToPath} from 'node:url';
import {dirname,join} from 'node:path';
import {furnitureContactGate} from '../src/furniture_contact_gate.js';
import {FurnitureController} from '../src/furniture_controller.js';

// Wiring guard: test the public Furniture controller in addition to the
// classification helper, and verify that main.js uses the gated result.
const mainText=readFileSync(join(dirname(fileURLToPath(import.meta.url)),'../src/main.js'),'utf8');
assert.match(mainText,/const contact=furnitureContactGate\(/);
assert.match(mainText,/contact\.rootActive,contactNow,contact\.headAngleActive/);

// VFC1 applies only to CONTACT_BODY_MAP CPs. Head angle uses the static
// head/rArm/lArm CP identifiers (2,11,12), regardless of current CP height.
const cpBodyMap={0:0,1:15,2:16,3:30,4:23,5:12,7:27,8:20,11:26,12:19};
const bodyMap=Array.from({length:31},(_,i)=>i);
const config={enabled:true,kp:1500,legKp:1500,deadzone:.00003,maxForce:1300,timeoutMs:150};
const legCPIds=new Set([5,6,9,10,13,14,17,18]);
const packet=new Float32Array(57);
function gate(p=packet,overrides={}){
 return furnitureContactGate({packet:p,receivedAt:1000,now:1100,
  config,cpBodyMap,bodyMap,legCPIds,...overrides});
}
function setCP(i,v=.02){packet.fill(0);packet[3*i]=v;}
for (const i of [0,1,3,4,5,7,8]) {
 setCP(i);
 assert.deepEqual(gate(),{rootActive:true,headAngleActive:false},
   `CP ${i} may refresh root, not Head angle`);
}
for (const i of [2,11,12]) {
 setCP(i);
 assert.deepEqual(gate(),{rootActive:true,headAngleActive:true},
   `CP ${i} (head/rArm/lArm) may refresh Head angle`);
}
for (const i of [15,16]) {
 setCP(i);
 assert.deepEqual(gate(),{rootActive:false,headAngleActive:false},
   `unmapped shoulder CP ${i} has no physically applied VFC1 force`);
}
// Even an elevated hand/elbow does NOT become a head-angle input.
setCP(3);
assert.deepEqual(gate(),{rootActive:true,headAngleActive:false});
// Mixed contacts are permitted when at least one upper-CP force is active.
packet[3*11]=.02;
assert.deepEqual(gate(),{rootActive:true,headAngleActive:true});
setCP(2,.00001);
assert.deepEqual(gate(),{rootActive:false,headAngleActive:false},'below deadzone must not update');
setCP(2);
assert.deepEqual(gate(packet,{config:{...config,enabled:false}}),{rootActive:false,headAngleActive:false},'VFC1 disabled');
assert.deepEqual(gate(packet,{now:1251}),{rootActive:false,headAngleActive:false},'stale VFC1');
assert.deepEqual(gate(packet,{config:{...config,maxForce:0}}),{rootActive:false,headAngleActive:false},'zero actually applied force');
assert.deepEqual(gate(packet,{bodyMap:[]}),{rootActive:false,headAngleActive:false},'unmapped bodies produce no force');

// Synthetic Furniture root pool for exact elevation regression tests.
const asset={roots:[[0,0,.5],[.2,0,.5]],lookup:()=>[.5,true],bottom:0};
const f={asset,q:[0,0,0,1],pose:{pos:[0,0,0]}};
const scene={get:id=>id===1?f:null,localXY:(_f,p)=>p.slice(0,2)};
const elev=pair=>{const v=pair[1].map((x,i)=>x-pair[0][i]);return Math.atan2(v[2],Math.hypot(v[0],v[1]));};
const close=(a,b)=>assert(Math.abs(a-b)<1e-6,`${a} != ${b}`);
function active(angle,root=[0,0,.5]){
 const fc=new FurnitureController(scene);fc.id=1;fc.stage='active';
 fc.pair=[[.2,0,.5],[.2+.45*Math.cos(angle),0,.5+.45*Math.sin(angle)]];
 return fc;
}
const upright=active(0);
upright.contactRefresh([0,0,.5],[0,0,.95],0,true,1000,false);
close(elev(upright.pair),0); // Lower contact must NOT raise the target.
upright.contactRefresh([0,0,.5],[0,0,.95],0,true,1101,true);
assert(elev(upright.pair)>1.40,'head/rArm/lArm contact can raise head elevation toward 90 degrees');

const lying=active(Math.PI/2);
lying.contactRefresh([0,0,.5],[.45,0,.5],0,true,1000,false);
close(elev(lying.pair),Math.PI/2); // Lower contact must NOT lie down.
lying.contactRefresh([0,0,.5],[.45,0,.5],0,true,1101,true);
assert(elev(lying.pair)<.15,'head/rArm/lArm contact can lower head elevation toward 0 degrees');

// With only lower-body contact, the root target remains free to update.
const rootShift=active(.7);
rootShift.pair=[[.2,0,.5],[.2+.45*Math.cos(.7),0,.5+.45*Math.sin(.7)]];
rootShift.contactRefresh([0,0,.5],[.45*Math.cos(.7),0,.5+.45*Math.sin(.7)],0,true,1000,false);
close(elev(rootShift.pair),.7);
assert(Math.abs(rootShift.pair[0][0])<1e-6,'lower-body VFC1 still updates root target');

const inactive=active(0);
inactive.contactRefresh([0,0,.5],[0,0,.95],0,false,1000,true);
close(elev(inactive.pair),0);
inactive.stage='exit';
inactive.contactRefresh([0,0,.5],[0,0,.95],0,true,1101,true);
close(elev(inactive.pair),0);

console.log('PASS Furniture VFC1: static head/rArm/lArm CP gate, all mapped CPs refresh root, bidirectional 0..90 head angle');

// Browser-side MimicKit three-policy runtime and VaM bridge transport.
// Physics and 237-dimensional character observation stay in main.js.
export const VAM_BODY_NAMES = [
  'pelvis','left_hip_pitch_link','left_hip_roll_link','left_hip_yaw_link',
  'left_knee_link','left_ankle_pitch_link','left_ankle_roll_link',
  'right_hip_pitch_link','right_hip_roll_link','right_hip_yaw_link',
  'right_knee_link','right_ankle_pitch_link','right_ankle_roll_link',
  'waist_yaw_link','waist_roll_link','torso_link','head_link',
  'left_shoulder_pitch_link','left_shoulder_roll_link','left_shoulder_yaw_link',
  'left_elbow_link','left_wrist_roll_link','left_wrist_pitch_link','left_wrist_yaw_link',
  'right_shoulder_pitch_link','right_shoulder_roll_link','right_shoulder_yaw_link',
  'right_elbow_link','right_wrist_roll_link','right_wrist_pitch_link','right_wrist_yaw_link'];
const encoder = new TextEncoder();
const SQRT2PI = Math.sqrt(-2 * Math.log(0.5));
export const clamp = (x,lo,hi)=>Math.max(lo,Math.min(hi,x));
export const vecLen = v=>Math.hypot(...v);
export function norm(v){const d=Math.max(vecLen(v),1e-12);return v.map(x=>x/d);}
export function quatRotate(q,v){
 const [x,y,z,w]=q,[a,b,c]=v;
 const tx=2*(y*c-z*b),ty=2*(z*a-x*c),tz=2*(x*b-y*a);
 return [a+w*tx+y*tz-z*ty,b+w*ty+z*tx-x*tz,c+w*tz+x*ty-y*tx];
}
export function quatConj(q){return [-q[0],-q[1],-q[2],q[3]];}
export function heading(q){const f=quatRotate(q,[1,0,0]);return Math.atan2(f[1],f[0]);}
export function headingLocal(q,v){const a=heading(q),c=Math.cos(a),s=Math.sin(a);return [c*v[0]+s*v[1],-s*v[0]+c*v[1],v[2]||0];}
// Unity -> Newton is a handedness-changing basis C: (z,-x,y).
// Quaternion is an axial vector under this change: q'xyz = det(C)*C*qxyz.
export const unityPos = p=>[p[2],-p[0],p[1]];
export const unityQuat = q=>norm([-q[2],q[0],-q[1],q[3]]);
export function decodeFloats(buf, start=4){
 if ((buf.byteLength-start)%4)throw Error('Invalid float payload length');
 const view=new DataView(buf);const out=new Float32Array((buf.byteLength-start)/4);
 for(let i=0;i<out.length;i++)out[i]=view.getFloat32(start+i*4,true);
 return out;
}
const randNormal=()=>Math.sqrt(-2*Math.log(Math.max(1e-12,Math.random())))*Math.cos(2*Math.PI*Math.random());
export class PolicyRouter{
 constructor(cfg={}){
  this.fall=cfg.recovery_fall_height??0.50;
  this.stand=cfg.recovery_stand_height??0.65;
  this.standSteps=cfg.recovery_stand_steps??10;
  this.noiseEnabled=cfg.action_noise_enabled??true;
  this.noiseStd=cfg.action_noise_std??0.0025;
  this.noiseMs=cfg.action_noise_correlation_ms??180;
  this.noiseFrequency=cfg.action_noise_control_freq??30;
  this.aStd=new Array(29).fill(1);
  this.reset();
 }
 reset(){this.recovering=false;this.standing=0;this.state=new Float64Array(29);this.mode='walking';}
 resetNoise(){this.state.fill(0);}
 choose(rootZ,furnitureActive){
  // Exactly as inference_agent._decide_action: furniture overrides recovery;
  // while furniture is active recovery is cleared rather than queued.
  const was=this.recovering;
  this.recovering=(this.recovering||rootZ<this.fall)&&!furnitureActive;
  this.standing=this.recovering&&rootZ>=this.stand?this.standing+1:0;
  if(this.standing>=this.standSteps)this.recovering=false;
  this.mode=furnitureActive?'furniture':this.recovering?'recovery':'walking';
  if(was!==this.recovering)console.log(`[Policy] ${this.mode} root_z=${rootZ.toFixed(3)}`);
  return this.mode;
 }
 applyOu(unnormalizedAction, stdOverride=undefined){
  const out=Float32Array.from(unnormalizedAction);
  const std=stdOverride===undefined?this.noiseStd:stdOverride;
  if(!this.noiseEnabled||std<=0)return out;
  const tau=this.noiseMs/1000,dt=1/this.noiseFrequency;
  const rho=tau>0?Math.exp(-dt/tau):0;
  const sigma=std*Math.sqrt(1-rho*rho);
  for(let i=0;i<29;i++){
   this.state[i]=rho*this.state[i]+sigma*randNormal();
   // Python adds OU noise BEFORE _a_norm.unnormalize(); exporter already bakes action unnormalization.
   out[i]+=this.state[i]*this.aStd[i];
  }
  return out;
 }
}

export class BridgeClient{
 constructor(url='ws://127.0.0.1:8765'){
  this.url=url;this.ws=null;this.state='disconnected';this.lastError='';
  this.frames=0;this.lastPacket=new Map();this.onVR=null;this.onPoses=null;this.onShape=null;this.onContact=null;this.onConnected=null;
  this.shapes=new Map();this.poses=new Map();this.contact=new Float32Array(57);this.contactAt=-Infinity;
  this.vr=null;this.vrAt=-Infinity;this.shouldReconnect=true;this.retryTimer=null;
 }
 connect(){
  if(this.ws && (this.ws.readyState===0||this.ws.readyState===1))return;
  this.state='connecting';
  try{
   const ws=new WebSocket(this.url);ws.binaryType='arraybuffer';this.ws=ws;
   ws.onopen=()=>{if(ws!==this.ws)return;this.state='connected';this.lastError='';console.log('[Bridge] connected',this.url);this.onConnected?.();};
   ws.onmessage=e=>{if(ws===this.ws)try{this.handle(e.data);}catch(err){console.warn('[Bridge] invalid packet',err);}};
   ws.onerror=()=>{if(ws===this.ws)this.lastError='WebSocket network error';};
   ws.onclose=()=>{if(ws!==this.ws)return;this.state='disconnected';if(this.shouldReconnect)this.retryTimer=setTimeout(()=>this.connect(),1500);};
  }catch(e){this.state='disconnected';this.lastError=String(e);this.retryTimer=setTimeout(()=>this.connect(),1500);}
 }
 close(){this.shouldReconnect=false;if(this.retryTimer)clearTimeout(this.retryTimer);this.ws?.close();}
 handle(buf){
  if(!(buf instanceof ArrayBuffer)||buf.byteLength<4)return;
  const v=new Uint8Array(buf,0,4),tag=String.fromCharCode(...v);
  if(tag==='VRH1'){
   if(buf.byteLength!==4+23*4)return;
   const values=decodeFloats(buf);if(!values.every(Number.isFinite))return;
   this.vr=values;this.vrAt=performance.now();this.onVR?.(values);return;
  }
  if(tag==='ENV1'){
   const floats=decodeFloats(buf);const n=floats[0];
   if(!Number.isInteger(n)||n<0||n>1000||floats.length!==1+n*11)return;
   const next=new Map();
   for(let i=0;i<n;i++){
    const t=1+11*i,id=floats[t];if(!Number.isInteger(id)||id<0||id>16777215)return;
    const p=Array.from(floats.slice(t+1,t+4)),size=Array.from(floats.slice(t+4,t+7)),q=Array.from(floats.slice(t+7,t+11));
    if(![...p,...size,...q].every(Number.isFinite)||size.some(x=>x<=0))return;
    next.set(id,{id,unityPos:p,unitySize:size,unityQuat:q,pos:unityPos(p),quat:unityQuat(q)});
   }
   this.poses=next;this.onPoses?.(next);return;
  }
  if(tag==='ESH1'){
   const floats=decodeFloats(buf);if(floats.length<4||floats[0]!==424242||floats[1]!==1)return;
   const id=floats[2],n=floats[3];if(!Number.isInteger(id)||!Number.isInteger(n)||n<1||n>1000||floats.length!==4+12*n)return;
   const shapes=[];
   for(let i=0;i<n;i++){
    const t=4+i*12,idx=floats[t],kind=floats[t+1],p=Array.from(floats.slice(t+2,t+5)),size=Array.from(floats.slice(t+5,t+8)),q=Array.from(floats.slice(t+8,t+12));
    if(!Number.isInteger(idx)||![1,2,3,4].includes(kind)||size.some(x=>!Number.isFinite(x)||x<=0)||!q.every(Number.isFinite))return;
    shapes.push({index:idx,kind,pos:p,size,quat:q});
   }
   this.shapes.set(id,shapes);this.onShape?.(id,shapes);return;
  }
  if(tag==='VFC1'){
   if(buf.byteLength!==4+57*4)return;
   const vals=decodeFloats(buf);if(!vals.every(x=>Number.isFinite(x)&&Math.abs(x)<=2))return;
   this.contact=vals;this.contactAt=performance.now();this.onContact?.(vals);
  }
 }
  // V2 extends the unchanged pose layout with 31 nonnegative world-Z body
  // contact support forces (N). The paired Python Bridge accepts MVR1 or MVR2.
  sendMVR2(model,data,bodyIds,dofMap,supportZ){
    if(this.ws?.readyState!==WebSocket.OPEN)return;
    if(bodyIds.length!==31||dofMap.length!==29||supportZ?.length!==31)
      throw Error('MVR2 expects G1 31 body / 29 joint / 31 support Z arrays');
    const n=31*7+29+31,raw=new ArrayBuffer(8+n*4),dv=new DataView(raw);
    new Uint8Array(raw,0,4).set(encoder.encode('MVR2'));
    dv.setUint32(4,n*4,true);
    let k=8;
    for(const id of bodyIds)for(let c=0;c<3;c++){
      dv.setFloat32(k,data.xpos[3*id+c],true);k+=4;
    }
    for(const id of bodyIds)for(let c=0;c<4;c++){
      dv.setFloat32(k,data.xquat[4*id+c],true);k+=4;
    }
    for(const d of dofMap){dv.setFloat32(k,data.qpos[d.qpos],true);k+=4;}
    for(const f of supportZ){
      if(!Number.isFinite(f)||f<0)throw Error('Invalid MVR2 support force');
      dv.setFloat32(k,f,true);k+=4;
    }
    this.ws.send(raw);this.frames++;
  }
 sendMVR1(model,data,bodyIds,dofMap){
  if(this.ws?.readyState!==WebSocket.OPEN)return;
  if(bodyIds.length!==31||dofMap.length!==29)return;
  const n=31*7+29;const raw=new ArrayBuffer(8+n*4),dv=new DataView(raw);
  raw && new Uint8Array(raw,0,4).set(encoder.encode('MVR1'));dv.setUint32(4,n*4,true);
  let k=8;
  for(const id of bodyIds){for(let c=0;c<3;c++){dv.setFloat32(k,data.xpos[3*id+c],true);k+=4;}}
  for(const id of bodyIds){for(let c=0;c<4;c++){dv.setFloat32(k,data.xquat[4*id+c],true);k+=4;}}
  for(const d of dofMap){dv.setFloat32(k,data.qpos[d.qpos],true);k+=4;}
  this.ws.send(raw);this.frames++;
 }
}

// Headless validation: browser model data may be absent during imported metadata checks.
export function assertPolicyMetadata(metadata){
 const expect={walking:241,recovery:237,furniture:292};
 for(const [p,n] of Object.entries(expect)){
  const m=metadata[p];if(!m||m.obs_dim!==n||m.act_dim!==29||m.character_obs_dim!==237)
   throw Error(`${p} model metadata invalid: expected ${n}D -> 29D and character 237D`);
 }
 const j=JSON.stringify(metadata.walking.key_body_ids);
 for(const [name,m] of Object.entries(metadata)){
  if(JSON.stringify(m.key_body_ids)!==j||m.global_obs!==false)throw Error(`Mismatching ${name} observation skeleton metadata`);
 }
 const f=metadata.furniture;
 if(f.heightmap_frame!=='heading_local_xy'||f.heightmap_flatten_order!=='y_major_x_fastest'||f.heightmap_value!=='absolute_world_z_meters')
  throw Error('Furniture heightmap frame/layout mismatch');
 if(f.observation_layout!=='char237_root_error_xyz3_head_error_xyz3_heightmap49')throw Error('Furniture observation layout mismatch');
 return true;
}

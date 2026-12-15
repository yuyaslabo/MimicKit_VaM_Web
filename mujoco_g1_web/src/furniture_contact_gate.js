// Classify fresh VFC1 packets using the same mapped CPs, deadzone and force
// limits as the MuJoCo physics path. VRH1 tracking and direct grab are separate.
// Head-angle refresh is gated by CP identity, NOT by current body height.
// VaM CP order: head=2, rArm=11, lArm=12. Shoulder CPs (15,16) are not
// mapped by the existing physics force path, so they cannot enable refresh.
const HEAD_ANGLE_CP_IDS = new Set([2,11,12]);

export function furnitureContactGate({
  packet, receivedAt, now, config, cpBodyMap, bodyMap, legCPIds,
}){
  const inactive={rootActive:false,headAngleActive:false};
  if(!config?.enabled || !packet || !bodyMap ||
     !Number.isFinite(now) || !Number.isFinite(receivedAt) ||
     now-receivedAt<0 || now-receivedAt>config.timeoutMs)return inactive;

  let rootActive=false,headAngleActive=false;
  for(const [key,idx] of Object.entries(cpBodyMap)){
    const i=Number(key),b=bodyMap[idx];
    if(b===undefined)continue;
    // VFC1 packet is Unity XYZ; conversion to MuJoCo preserves error norm.
    const mag=Math.hypot(packet[i*3],packet[i*3+1],packet[i*3+2]);
    if(!(mag>config.deadzone))continue;
    const gain=legCPIds.has(i)?config.legKp:config.kp;
    const force=Math.min(config.maxForce,gain*(mag-config.deadzone));
    if(!(force>0))continue;
    rootActive=true;
    if(HEAD_ANGLE_CP_IDS.has(i)){
      headAngleActive=true;
      break;
    }
  }
  return {rootActive,headAngleActive};
}

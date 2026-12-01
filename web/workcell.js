import * as T from './vendor/three.module.js';
import {flangePose,visualToolAlignment} from './robot-kinematics.js';

export const defaultWorkcell={diameter:260,width:700,length:1120,height:620,offsetX:0,offsetY:0};
export function deriveLayout(model,points,options={}){
 const settings={...defaultWorkcell,...options};
 for(const [key,low,high] of [['diameter',120,500],['width',500,1500],['length',800,2000],['height',450,1200],['offsetX',-1000,1000],['offsetY',-1000,1000]])if(!Number.isFinite(settings[key])||settings[key]<low||settings[key]>high)throw Error('工位尺寸或偏移超出允许范围');
 if(points.length<2)throw Error('至少需要两个轨迹点');
 const alignment=visualToolAlignment(model,points);
 const pickup=flangePose(model,points[0].joints).multiply(alignment.offset);
 const installed=flangePose(model,points.at(-1).joints).multiply(alignment.offset);
 const pickPosition=new T.Vector3().setFromMatrixPosition(pickup),installPosition=new T.Vector3().setFromMatrixPosition(installed);
 // The wheel's front is -TCP Z. Position the driver's seat on that side.
 const face=new T.Vector3(0,0,-1).transformDirection(installed);
 const seatDirection=new T.Vector3(face.x,face.y,0).normalize();
 if(seatDirection.lengthSq()<.1)seatDirection.set(1,0,0);
 const yaw=Math.atan2(seatDirection.y,seatDirection.x);
 const carPose=new T.Matrix4().compose(new T.Vector3(installPosition.x+settings.offsetX/1000,installPosition.y+settings.offsetY/1000,0),new T.Quaternion().setFromAxisAngle(new T.Vector3(0,0,1),yaw),new T.Vector3(1,1,1));
 const radius=settings.diameter/2000,tube=.012;
 const up=new T.Vector3(0,0,1),axis=new T.Vector3(0,0,1).transformDirection(pickup);
 const lowerExtent=(radius-tube)*Math.sqrt(Math.max(0,1-axis.dot(up)**2))+Math.max(tube,.018*Math.abs(axis.dot(up)));
 return {settings,alignment,pickup,installed,pickPosition,installPosition,face,seatDirection,carPose,tableTop:pickPosition.z-lowerExtent-.002,radius,tube};
}

export function previewPhase(plan,time,pointCount){
 let elapsed=0;const pickupAt=plan.fromLive?plan.segments[0].duration+plan.segments[0].dwell:0;
 const installationIndex=plan.fromLive?pointCount-1:pointCount-2;
 for(let i=0;i<=installationIndex;i++)elapsed+=plan.segments[i].duration+plan.segments[i].dwell;
 if(time+1e-8>=elapsed)return 'installed';
 if(time+1e-8<pickupAt||time===0)return 'rest';
 return 'carried';
}

export function createWorkcell(base,model,onStatus=()=>{}){
 let group=null,wheel=null,layout=null,currentFlange=new T.Matrix4(),phase='rest';
 const materials={
  frame:new T.MeshStandardMaterial({color:0x537a98,metalness:.45,roughness:.48}),
  panel:new T.MeshStandardMaterial({color:0x8ba9bf,transparent:true,opacity:.18,metalness:.2,roughness:.55,depthWrite:false,side:T.DoubleSide}),
  floor:new T.MeshStandardMaterial({color:0x98a9b4,metalness:.35,roughness:.6}),
  seat:new T.MeshStandardMaterial({color:0x465462,roughness:.95}),
  rubber:new T.MeshStandardMaterial({color:0x27313b,roughness:.85}),
  metal:new T.MeshStandardMaterial({color:0xcbd3d9,metalness:.65,roughness:.35}),
  hub:new T.MeshStandardMaterial({color:0x39434e,metalness:.3,roughness:.65}),
  wood:new T.MeshStandardMaterial({color:0xc9b395,roughness:.9}),
  target:new T.MeshStandardMaterial({color:0x3c9c88,emissive:0x12362e,roughness:.5}),
 };
 function mesh(parent,geometry,material,position){const item=new T.Mesh(geometry,material);if(position)item.position.fromArray(position);item.castShadow=true;item.receiveShadow=true;parent.add(item);return item;}
 function box(parent,size,position,material=materials.frame){return mesh(parent,new T.BoxGeometry(...size),material,position);}
 function beam(parent,a,b,r=.013,material=materials.frame){const start=new T.Vector3(...a),end=new T.Vector3(...b),d=end.clone().sub(start);const item=mesh(parent,new T.CylinderGeometry(r,r,d.length(),12),material);item.position.copy(start).add(end).multiplyScalar(.5);item.quaternion.setFromUnitVectors(new T.Vector3(0,1,0),d.normalize());return item;}
 function label(parent,text,position,color='#3d596f'){
  const canvas=document.createElement('canvas');canvas.width=512;canvas.height=96;const ctx=canvas.getContext('2d');
  ctx.fillStyle='rgba(255,255,255,.91)';ctx.beginPath();ctx.roundRect(1,1,510,94,14);ctx.fill();ctx.fillStyle=color;ctx.font='500 31px "Microsoft YaHei",sans-serif';ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillText(text,256,48);
  const texture=new T.CanvasTexture(canvas),material=new T.SpriteMaterial({map:texture,depthTest:false,transparent:true});const sprite=new T.Sprite(material);sprite.position.fromArray(position);sprite.scale.set(.32,.06,1);parent.add(sprite);
 }
 function makeWheel(){const g=new T.Group();mesh(g,new T.TorusGeometry(layout.radius-layout.tube,layout.tube,12,64),materials.rubber);mesh(g,new T.CylinderGeometry(.038,.038,.034,32),materials.hub).rotation.x=Math.PI/2;
  for(let i=0;i<3;i++){const a=Math.PI/2+i*Math.PI*2/3;beam(g,[.027*Math.cos(a),.027*Math.sin(a),0],[(layout.radius-layout.tube)*Math.cos(a),(layout.radius-layout.tube)*Math.sin(a),0],.008,materials.metal);}
  const badge=mesh(g,new T.CylinderGeometry(.014,.014,.002,24),materials.metal,[0,0,-.018]);badge.rotation.x=Math.PI/2;return g;
 }
 function clear(){if(!group)return;base.remove(group);group.traverse(o=>{o.geometry?.dispose();if(o.isSprite){o.material.map?.dispose();o.material.dispose();}});}
 function setPhase(next){phase=next;const pose=phase==='carried'?currentFlange.clone().multiply(layout.alignment.offset):phase==='installed'?layout.installed:layout.pickup;pose.decompose(wheel.position,wheel.quaternion,wheel.scale);onStatus(phase,layout);}
 function configure(points,options={}){
  const next=deriveLayout(model,points,options);clear();layout=next;group=new T.Group();base.add(group);
  const p=layout.pickPosition,h=layout.tableTop,tableWidth=Math.max(.36,layout.settings.diameter/1000+.10),tableDepth=tableWidth;
  box(group,[tableWidth,tableDepth,.022],[p.x,p.y,h-.011],materials.wood);
  if(h>.024)for(const x of [-1,1])for(const y of [-1,1])box(group,[.021,.021,h-.022],[p.x+x*(tableWidth/2-.025),p.y+y*(tableDepth/2-.025),(h-.022)/2],materials.floor);
  label(group,'取料台 · P1',[p.x,p.y+.16,h+.14]);
  const car=new T.Group();layout.carPose.decompose(car.position,car.quaternion,car.scale);group.add(car);
  const w=layout.settings.width/1000,l=layout.settings.length/1000,roof=layout.settings.height/1000,front=-.28,back=front+l,near=w/2-.16,far=-w/2-.16,z=.018;
  box(car,[l,w,.018],[(front+back)/2,(near+far)/2,z],materials.floor);
  for(const y of [near,far]){beam(car,[front,y,.035],[back,y,.035],.017);beam(car,[front+.10,y,roof],[back-.04,y,roof],.015);beam(car,[front,y,.035],[front+.10,y,roof],.015);beam(car,[back,y,.035],[back-.04,y,roof],.015);}
  beam(car,[front+.10,near,roof],[front+.10,far,roof]);beam(car,[back-.04,near,roof],[back-.04,far,roof]);
  box(car,[l-.14,w,.009],[(front+back+.06)/2,(near+far)/2,roof],materials.panel);
  box(car,[.008,w,.20],[front,(near+far)/2,.14],materials.panel);
  box(car,[l,.008,.14],[(front+back)/2,far,.12],materials.panel);
  // The near side is an open door aperture; no panel crosses the entry path.
  box(car,[.065,w-.05,.10],[front+.08,(near+far)/2,Math.max(.24,layout.installPosition.z+.045)],materials.seat);
  const seatX=Math.min(.34,l-.45),seatTop=Math.max(.065,layout.installPosition.z-.105);
  for(const seatY of [0,-Math.min(.31,w*.44)]){box(car,[.24,.22,.055],[seatX,seatY,seatTop-.0275],materials.seat);box(car,[.045,.22,.25],[seatX+.10,seatY,seatTop+.10],materials.seat);}
  const pinStart=layout.installPosition.clone().addScaledVector(layout.face,-.10),pinEnd=layout.installPosition.clone().addScaledVector(layout.face,-.025);
  beam(group,pinStart.toArray(),pinEnd.toArray(),.018,materials.metal);
  const target=mesh(group,new T.TorusGeometry(.027,.003,8,32),materials.target);target.position.copy(layout.installPosition);target.quaternion.setFromUnitVectors(new T.Vector3(0,0,1),layout.face);
  label(group,'安装位 · P'+points.length,layout.installPosition.clone().add(new T.Vector3(-.12,0,.16)).toArray(),'#287867');
  label(car,'车架 · 侧面进入',[(front+back)/2,near+.02,roof+.07]);
  label(car,'驾驶座',[seatX+.1,.01,seatTop+.29]);
  wheel=makeWheel();group.add(wheel);setPhase('rest');return layout;
 }
 return {
  configure,
  applyFlange(pose){currentFlange.copy(pose);if(layout&&phase==='carried')setPhase('carried');},
  preview(plan,time,count){if(layout)setPhase(previewPhase(plan,time,count));},
  inspect(index,count){if(layout)setPhase(index===0?'rest':index===count-1?'installed':'carried');},
  reset(){if(layout)setPhase('rest');},
  live(state,points){if(!layout)return;const index=Math.max(0,state.segment-1),end=points.at(-1).joints;const arrived=Math.max(...state.joints.map((q,i)=>Math.abs(q-end[i])))<.003;
   setPhase(index>=points.length||(index===points.length-1&&arrived)?'installed':index===0?'rest':'carried');},
  get layout(){return layout;},
 };
}

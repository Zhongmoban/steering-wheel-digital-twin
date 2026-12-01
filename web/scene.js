import * as T from 'three';
import {OrbitControls} from './vendor/OrbitControls.js';
import {STLLoader} from './vendor/STLLoader.js';
import {flangePose} from './robot-kinematics.js';
import {createWorkcell} from './workcell.js';

function addDemoGeometry(model, links){
 const shell=new T.MeshStandardMaterial({color:0xd1d9e2,metalness:.45,roughness:.34});
 const joint=new T.MeshStandardMaterial({color:0x284657,metalness:.45,roughness:.42});
 const collar=new T.MeshStandardMaterial({color:0x569e9d,metalness:.35,roughness:.42});
 const up=new T.Vector3(0,1,0);
 function cylinder(group,start,end,radius,material,endRadius=radius){
  const direction=end.clone().sub(start);
  const mesh=new T.Mesh(new T.CylinderGeometry(endRadius,radius,direction.length(),32),material);
  mesh.quaternion.setFromUnitVectors(up,direction.normalize());
  mesh.position.copy(start).lerp(end,.5);
  mesh.castShadow=true;
  mesh.receiveShadow=true;
  group.add(mesh);
 }
 const v=(x=0,y=0,z=0)=>new T.Vector3(x,y,z);
 cylinder(links.Link_0,v(0,0,-.037),v(0,0,-.005),.125,joint);
 cylinder(links.Link_0,v(),v(0,0,.107),.091,shell,.080);
 for(const [i,definition] of model.joints.filter(j=>j.type!=='fixed').entries()){
  const group=links[definition.child];
  const radius=i<2?.080:i<4?.063:.046;
  cylinder(group,v(0,0,-.036),v(0,0,.036),radius,joint);
  cylinder(group,v(0,0,.033),v(0,0,.043),radius*.94,collar);
  const next=model.joints.find(j=>j.parent===definition.child);
  if(next&&next.xyz.some(Boolean)){
   const end=new T.Vector3(...next.xyz);
   cylinder(group,v(),end,radius*.80,shell,radius*.67);
  }
 }
}

export async function createScene(host,{points,settings,onAssembly,hasCad=true}={}){
 const scene=new T.Scene();scene.background=new T.Color('#14222c');
 const renderer=new T.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));renderer.outputColorSpace=T.SRGBColorSpace;renderer.shadowMap.enabled=true;renderer.shadowMap.type=T.PCFSoftShadowMap;host.appendChild(renderer.domElement);
 let needsRender=true;
 const camera=new T.PerspectiveCamera(40,1,.01,25);const controls=new OrbitControls(camera,renderer.domElement);controls.enableDamping=true;controls.minDistance=.4;controls.maxDistance=6;controls.maxPolarAngle=Math.PI*.49;
 scene.add(new T.HemisphereLight(0xffffff,0x6c7b8d,2.8));const sun=new T.DirectionalLight(0xffffff,3);sun.position.set(-1.5,3,2);sun.castShadow=true;sun.shadow.mapSize.set(1024,1024);sun.shadow.camera.left=-2;sun.shadow.camera.right=2;sun.shadow.camera.top=2;sun.shadow.camera.bottom=-2;scene.add(sun);
 const grid=new T.GridHelper(8,80,0x49697e,0x2b4455);grid.position.y=-.002;scene.add(grid);
 const plane=new T.Mesh(new T.PlaneGeometry(8,8),new T.ShadowMaterial({opacity:.1}));plane.rotation.x=-Math.PI/2;plane.position.y=-.001;plane.receiveShadow=true;scene.add(plane);
 const axes=new T.AxesHelper(.24);axes.rotation.x=-Math.PI/2;scene.add(axes);
 const model=await(await fetch('/models/jaka-zu12.json')).json();
 const links={world:new T.Group()},moving=[];model.links.forEach(l=>links[l.name]=new T.Group());
 model.joints.forEach(j=>{const o=new T.Group();o.position.fromArray(j.xyz);o.rotation.copy(new T.Euler(...j.rpy,'ZYX'));links[j.parent].add(o);const r=new T.Group();o.add(r);r.add(links[j.child]);if(j.type!=='fixed')moving.push({group:r,axis:new T.Vector3().fromArray(j.axis).normalize()});});
 const base=new T.Group();base.rotation.x=-Math.PI/2;scene.add(base);
 const root=links.world;base.add(root);
 const loader=new STLLoader();
 let modelKind='CAD 模型';
 if(hasCad){
  await Promise.all(model.links.map(async(l,i)=>{const g=await loader.loadAsync('/models/jaka-zu12/'+l.mesh);const mesh=new T.Mesh(g,new T.MeshStandardMaterial({color:[1,4,5].includes(i)?0x87364a:0xbcc5cf,metalness:.55,roughness:.4}));mesh.position.fromArray(l.xyz);mesh.rotation.copy(new T.Euler(...l.rpy,'ZYX'));mesh.castShadow=true;mesh.receiveShadow=true;links[l.name].add(mesh);}));
 }else{
  modelKind='示意模型';
  addDemoGeometry(model,links);
 }
 const workcell=createWorkcell(base,model,onAssembly);let layoutKey='';
 function configureWorkcell(route,options){const key=JSON.stringify([route,options]);if(key!==layoutKey){workcell.configure(route,options);layoutKey=key;needsRender=true;}return workcell.layout;}
 configureWorkcell(points,settings);
 let lastQ=[0,0,0,0,0,0],line=null;
 base.updateMatrixWorld(true);
 const toBase=base.matrixWorld.clone().invert(),flange=new T.Matrix4();
 function apply(q){if(!Array.isArray(q)||q.length!==6||!q.every(Number.isFinite))return;lastQ=[...q];moving.forEach((m,i)=>m.group.quaternion.setFromAxisAngle(m.axis,q[i]));root.updateMatrixWorld(true);workcell.applyFlange(flange.multiplyMatrices(toBase,links.Link_6.matrixWorld));needsRender=true;}
 function path(plan){if(line){scene.remove(line);line.geometry.dispose();line.material.dispose();line=null;}workcell.reset();needsRender=true;if(!plan)return;const restore=[...lastQ],points=[];let budget=4000;base.updateMatrixWorld(true);
  for(const segment of plan.segments){const n=Math.min(100,Math.max(2,Math.ceil(Math.max(...segment.start.map((q,i)=>Math.abs(q-segment.end[i])))*15)));for(let i=0;i<=n&&budget>0;i++,budget--){const t=i/n,q=segment.start.map((q,j)=>q+(segment.end[j]-q)*t);const tcp=flangePose(model,q).multiply(workcell.layout.alignment.offset);points.push(new T.Vector3().setFromMatrixPosition(tcp).applyMatrix4(base.matrixWorld));}}
  line=new T.Line(new T.BufferGeometry().setFromPoints(points),new T.LineBasicMaterial({color:0x7ae3ce,transparent:true,opacity:.8}));scene.add(line);apply(restore);
 }
 function view(kind='home'){if(kind==='top'){camera.position.set(-.20,3.2,.461);controls.target.set(-.20,.10,.46);}else if(kind==='front'){camera.position.set(2.2,.85,.52);controls.target.set(-.2,.28,.46);}else{camera.position.set(1.45,1.30,-1.55);controls.target.set(-.20,.28,.43);}controls.update();}
 const observer=new ResizeObserver(()=>{const w=host.clientWidth,h=host.clientHeight;if(!w||!h)return;renderer.setSize(w,h);camera.aspect=w/h;camera.updateProjectionMatrix();needsRender=true;});observer.observe(host);view();
 controls.addEventListener('change',()=>{needsRender=true;});
 function render(){requestAnimationFrame(render);controls.update();if(needsRender){renderer.render(scene,camera);needsRender=false;}}render();
 return {apply,path,view,modelKind,configureWorkcell,inspectPoint:(i,count)=>workcell.inspect(i,count),previewMotion:(plan,time,count)=>workcell.preview(plan,time,count),liveMotion:(state,route)=>workcell.live(state,route),hidePath(){if(line&&line.visible){line.visible=false;needsRender=true;}}};
}

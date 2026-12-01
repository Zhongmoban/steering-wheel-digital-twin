import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import * as T from '../web/vendor/three.module.js';
import {deriveLayout,previewPhase} from '../web/workcell.js';
import {flangePose} from '../web/robot-kinematics.js';

const model=JSON.parse(fs.readFileSync(new URL('../web/models/jaka-zu12.json',import.meta.url)));
const text=fs.readFileSync(new URL('../reference/机械臂移动顺序：从外到内.txt',import.meta.url),'utf8');
const points=text.trim().split(/\r?\n\s*\r?\n/).map(block=>{const lines=block.split(/\r?\n/);return {joints:[...lines[3].matchAll(/J\d=([-.\d]+)/g)].map(m=>+m[1]*Math.PI/180),tcp:[...[...lines[1].matchAll(/[XYZ]=([-.\d]+)/g)].map(m=>+m[1]),...[...lines[2].matchAll(/R[xyz]=([-.\d]+)/g)].map(m=>+m[1])],speed:5,dwell:0};});
const layout=deriveLayout(model,points);
test('按最新四点定位取料与安装，图形对齐误差低于2mm',()=>{
 assert.equal(points.length,4);
 assert.ok(layout.alignment.positionError<.002);
 assert.ok(layout.alignment.angleError<.001);
 assert.ok(layout.pickPosition.distanceTo(new T.Vector3(...points[0].tcp.slice(0,3)).multiplyScalar(.001))<.002);
 assert.ok(layout.installPosition.distanceTo(new T.Vector3(...points.at(-1).tcp.slice(0,3)).multiplyScalar(.001))<.002);
});
test('方向盘取料时平放且在台面上方，安装面朝向座椅',()=>{
 const axis=new T.Vector3(0,0,1).transformDirection(layout.pickup);
 assert.ok(Math.abs(axis.z)>.999);
 assert.ok(layout.tableTop>0&&layout.tableTop<layout.pickPosition.z-.018);
 assert.ok(layout.face.dot(layout.seatDirection)>.99);
 const seat=new T.Vector3(.34,0,.08).applyMatrix4(layout.carPose);
 assert.ok(seat.clone().sub(layout.installPosition).dot(layout.face)>.3);
});
test('P2在侧面外，P3和P4位于车架入口内',()=>{
 const inv=layout.carPose.clone().invert();const p2=new T.Vector3(...points[1].tcp.slice(0,3)).multiplyScalar(.001).applyMatrix4(inv),p3=new T.Vector3(...points[2].tcp.slice(0,3)).multiplyScalar(.001).applyMatrix4(inv);
 const near=layout.settings.width/2000-.16;
 assert.ok(p2.y>near);assert.ok(p3.y<near);assert.ok(Math.abs(p3.y)<.16);
});
function plan(live){const q0=points[0].joints.map((x,i)=>x+(i===0?.05:0)),qs=points.map(p=>p.joints);const path=live?[q0,...qs,...qs.slice(0,-1).reverse(),q0]:[...qs,...qs.slice(0,-1).reverse()];return {fromLive:live,segments:path.slice(1).map((q,i)=>({start:path[i],end:q,duration:Math.max(...q.map((v,j)=>Math.abs(v-path[i][j])))/(.1),dwell:0}))};}
test('预览含首段时先待料，取料后随动，到末点安装，全部返程保持安装',()=>{
 for(const live of [false,true]){const p=plan(live),pickupAt=live?p.segments[0].duration:0,installAt=p.segments.slice(0,live?4:3).reduce((s,v)=>s+v.duration,0),end=p.segments.reduce((s,v)=>s+v.duration,0);
 assert.equal(previewPhase(p,0,4),'rest');if(live)assert.equal(previewPhase(p,pickupAt*.5,4),'rest');
 assert.equal(previewPhase(p,(pickupAt+installAt)/2,4),'carried');assert.equal(previewPhase(p,installAt,4),'installed');assert.equal(previewPhase(p,end,4),'installed');
 }
});
test('所有预览点使用同一法兰偏置，不按TCP直线伪造机械臂运动',()=>{
 for(const p of points){const pose=flangePose(model,p.joints).multiply(layout.alignment.offset),reference=new T.Vector3(...p.tcp.slice(0,3)).multiplyScalar(.001);assert.ok(new T.Vector3().setFromMatrixPosition(pose).distanceTo(reference)<.002);}
 assert.throws(()=>deriveLayout(model,points,{diameter:0}));
});

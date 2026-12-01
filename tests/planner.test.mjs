import test from 'node:test';import assert from 'node:assert/strict';
import {sample,originConfirmation,totalDuration} from '../web/planner.js';
const plan={fromLive:true,segments:[{start:[0,0,0,0,0,0],end:[0,0,0,0,4,0],duration:4,dwell:1,name:'P1'},{start:[0,0,0,0,4,0],end:[0,0,0,0,0,0],duration:4,dwell:0,name:'起点0'}]};
test('保留大角度圈数与停留，不取最短角',()=>{assert.equal(sample(plan,2).q[4],2);assert.equal(sample(plan,4.5).q[4],4);assert.equal(sample(plan,7).q[4],2);assert.equal(totalDuration(plan),9);assert.equal(sample(plan,9).done,true);});
test('确认条件明确，完成后无需退出预览',()=>{assert.match(originConfirmation({plan:null}),/先选择/);assert.match(originConfirmation({plan,complete:false}),/完整播放/);assert.match(originConfirmation({plan,complete:true,reviewed:false}),/确认/);assert.equal(originConfirmation({plan,complete:true,reviewed:true,busy:false}),'');assert.match(originConfirmation({plan:{...plan,fromLive:false},complete:true,reviewed:true}),/离线/);});

import * as T from './vendor/three.module.js';

const scale=new T.Vector3(1,1,1);
export function flangePose(model,q){
 const pose=new T.Matrix4();let i=0;
 for(const joint of model.joints){
  pose.multiply(new T.Matrix4().compose(new T.Vector3(...joint.xyz),new T.Quaternion().setFromEuler(new T.Euler(...joint.rpy,'ZYX')),scale));
  if(joint.type!=='fixed')pose.multiply(new T.Matrix4().makeRotationAxis(new T.Vector3(...joint.axis).normalize(),q[i++]));
 }
 return pose;
}
export function recordedPose(point){
 return new T.Matrix4().compose(new T.Vector3(...point.tcp.slice(0,3)).multiplyScalar(.001),new T.Quaternion().setFromEuler(new T.Euler(...point.tcp.slice(3),'ZYX')),scale);
}
// This is a graphics alignment only. It is never sent to the controller.
export function visualToolAlignment(model,points){
 const transforms=points.map(p=>flangePose(model,p.joints).invert().multiply(recordedPose(p)));
 const position=new T.Vector3(),sum=new T.Vector4(0,0,0,0),reference=new T.Quaternion().setFromRotationMatrix(transforms[0]);
 for(const m of transforms){position.add(new T.Vector3().setFromMatrixPosition(m));const q=new T.Quaternion().setFromRotationMatrix(m);const sign=q.dot(reference)<0?-1:1;sum.add(new T.Vector4(q.x,q.y,q.z,q.w).multiplyScalar(sign));}
 position.divideScalar(points.length);sum.normalize();
 const offset=new T.Matrix4().compose(position,new T.Quaternion(sum.x,sum.y,sum.z,sum.w),scale);
 let positionError=0,angleError=0;
 for(const point of points){const fitted=flangePose(model,point.joints).multiply(offset),recorded=recordedPose(point);positionError=Math.max(positionError,new T.Vector3().setFromMatrixPosition(fitted).distanceTo(new T.Vector3().setFromMatrixPosition(recorded)));angleError=Math.max(angleError,new T.Quaternion().setFromRotationMatrix(fitted).angleTo(new T.Quaternion().setFromRotationMatrix(recorded)));}
 return {offset,positionError,angleError};
}

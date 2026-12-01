export function totalDuration(plan){return plan.segments.reduce((sum,s)=>sum+s.duration+s.dwell,0);}
export function sample(plan,seconds){
 const segments=plan.segments;let remaining=Math.max(0,seconds);
 for(let i=0;i<segments.length;i++){
  const s=segments[i],duration=s.duration+s.dwell;
  if(remaining<duration||i===segments.length-1){const t=s.duration?Math.min(1,remaining/s.duration):1;return {q:s.start.map((a,j)=>a+(s.end[j]-a)*t),segment:i+1,name:s.name,done:i===segments.length-1&&remaining>=duration};}
  remaining-=duration;
 }
 return {q:segments.at(-1).end,segment:segments.length,name:'完成',done:true};
}
export function originConfirmation({plan,complete,reviewed,busy}){
 if(busy)return '正在处理，请稍候';
 if(!plan)return '先选择轨迹并播放预览';
 if(!complete)return '请完整播放预览，或继续已暂停的预览';
 if(!reviewed)return '预览已完成，请确认检查结果';
 if(!plan.fromLive)return '当前为离线预览。执行前请读取设备起点并重新预览';
 return '';
}

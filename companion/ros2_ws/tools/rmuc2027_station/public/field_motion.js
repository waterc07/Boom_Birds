// 与 FieldDrive::travel 一致，t 是 Gazebo 绝对仿真秒。按当前时间求值，允许暂停和倒放。
export function displacement(name, config, t){
  if(!config||!Number.isFinite(t))return 0;
  t=Math.max(0,t);
  if(name.startsWith('dart_')){
    const half=.28;
    return half-Math.abs((config.speed*t+half)%(4*half)-2*half);
  }
  if(name.startsWith('outpost_')){
    t=Math.min(t,config.stops[name==='outpost_blue'?0:1]);
    return config.outpost*.8*Math.PI*(t<5?t*t/10:t-2.5);
  }
  let angle=t*Math.PI/3;
  for(const [start,duration,amplitude,frequency] of config.windows){
    if(t<=start)break;
    const u=Math.min(t-start,duration);
    angle+=(2.090-amplitude-Math.PI/3)*u+amplitude*(1-Math.cos(frequency*u))/frequency;
  }
  return config.energy*angle;
}

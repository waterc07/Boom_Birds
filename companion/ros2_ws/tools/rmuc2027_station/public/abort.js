// 只用中止时刻的遥测拆分旧版共用的退出码。last_alt 是高度被导航采用后的间隔。
const reasons={
  waypoint_aiding_lost:'航点辅助定位中断',return_aiding_lost:'返航辅助定位中断',
  flow_or_range_lost:'光流或高度更新超时',initial_vio_missing:'起飞时 VIO 未就绪',
  early_vio_loss:'VIO 提前中断',relock_timeout:'重定位超时',telemetry_stall:'遥测停滞',
  imu_age:'IMU 数据过期',control_lost:'解锁或外部控制状态丢失',no_arm:'无法解锁',
  no_auto_disarm:'未自动上锁',tag_missing:'进近未确认机位标签',tag_lost:'下降时标签丢失',
  tag_alignment_timeout:'机位对准超时',dock_heading_timeout:'降落朝向调整超时',
  brake_timeout:'制动超时',not_stationary:'未能稳定悬停',waypoint_timeout:'航点超时',
  rtl_brake_timeout:'回库前制动超时',rtl_before_arm:'解锁前已请求回库',
  no_moving_trigger:'未满足运动中断流条件',mission_timeout:'任务超时',timeout:'仿真超时'
};

function classify(code,row){
  const general=Object.hasOwn(reasons,code)?reasons[code]:'任务中止';
  const relock=code==='flow_or_range_lost';
  if(!row||(!relock&&code!=='waypoint_aiding_lost'&&code!=='return_aiding_lost'))return general;
  const height=row.last_alt>.65;
  const flow=row.last_flow>.42&&(relock||(row.last_coupled>.25&&row.last_fix>.25));
  if(height&&flow)return '高度和光流更新超时';
  if(height)return '高度更新超时';
  if(flow)return relock?'光流更新超时':'光流超时且水平辅助不足';
  return general;
}

export function abortInfo(flight,rows){
  const events=flight.events||[],stop=events.findLast(e=>e[1]==='abort');
  const code=stop?.[2]||flight.summary?.abort_reason;
  if(!code&&!stop)return null;
  const last=rows.at(-1);
  const row=last?.stage==='abort'&&(!stop||Math.abs(stop[0]-last.t)<.00001)?last:null;
  const reason=classify(code,row);
  const details=[];
  if(flight.mission){
    const leg=events.findLast(e=>['out','back_entry','wp_return','home'].includes(e[1]));
    if(leg?.[1]==='out'&&Number(leg[2])>0)details.push('飞往航点 '+leg[2]);
    else if(leg&&leg[1]!=='out')details.push('返航');
    if(events.some(e=>e[1]==='vio_off')||Number.isFinite(flight.summary?.fault_s))
      details.push('已注入 VIO 断流');
    else if(flight.mission.fault===0)details.push('未启用故障注入');
  }
  if(row){
    const ages=[];
    for(const [key,label] of [['last_alt','高度'],['last_flow','光流'],['last_coupled','VIO 融合'],['last_fix','地图']]){
      const age=row[key];
      if(Number.isFinite(age)&&age>=0)ages.push(label+(age>row.t?'无记录':' '+Math.round(age*1000)+' ms'));
    }
    if(ages.length)details.push('距上次有效更新　'+ages.join('，'));
    if(row.vio_ok===1)details.push('中止时 VIO 可用');
    else if(row.vio_ok===0)details.push('中止时 VIO 未通过融合判定');
  }
  if(code)details.push(code);
  return {reason,detail:details.join('。')};
}

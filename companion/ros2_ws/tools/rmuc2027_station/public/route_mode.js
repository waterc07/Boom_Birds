// 两套编辑器只在本机生成任务包，机载模式没有硬件传输接口。
(()=>{
  const select=document.getElementById('routeModeSelect');
  const terrain=select.dataset.terrain;
  const offline=new URLSearchParams(location.search).get('mode')==='offline';
  const modes=[
    ['27uc',false,'27UC · 仿真','/?page=plan'],
    ['flat',false,'空地 · 仿真','/flat.html'],
    ['27uc',true,'27UC · 机载离线','/?page=plan&mode=offline'],
    ['flat',true,'空地 · 机载离线','/flat.html?mode=offline']
  ];
  const current=modes.findIndex(([t,o])=>t===terrain&&o===offline);
  for(const [,,name,url] of modes)select.add(new Option(name,url));
  select.selectedIndex=current;
  select.onchange=()=>{
    const next=select.value;
    select.selectedIndex=current;
    if(confirm('切换模式会重新载入页面。请先保存需要保留的航线，继续切换？'))location.assign(next);
  };
  if(offline){
    document.body.classList.add('routeOffline');
    document.querySelector('.logo small').textContent='机载任务 · 仅离线';
    document.title='Boom Birds · 机载任务离线校验';
  }
  async function verify(mission,token){
    const response=await fetch('/api/offline',{method:'POST',
      headers:{'Content-Type':'application/json','X-BB-Token':token},
      body:JSON.stringify({terrain,mission}),signal:AbortSignal.timeout(25000)});
    const plan=await response.json();
    if(!response.ok)throw Error(plan.error||'校验未通过');
    if(plan.schema!=='boom-birds.route.v1'||plan.terrain!==terrain)throw Error('任务版本或场地不一致');
    return plan;
  }
  const modes27={waypoints:'普通航点',moving:'移动避障',crossing:'三箱横穿',manual:'手动布障'};
  function restore(plan){
    if(plan?.schema!=='boom-birds.route.v1'||!Array.isArray(plan.requirements)||
        !plan.requirements.every(v=>typeof v==='string')||!Array.isArray(plan.mission?.points)||
        Object.keys(plan).some(k=>!['schema','terrain','mission','requirements','guidance'].includes(k)))
      throw Error('请选择上位机导出的航线 JSON。');
    if(plan.terrain!==terrain)throw Error('场地不匹配，请先切换到对应场地再导入。');
    if(terrain==='flat'){
      if('guidance' in plan)throw Error('空地任务不能使用 27UC 控制模式。');
      return plan.mission;
    }
    if('guidance' in plan&&(typeof plan.guidance!=='string'||!Object.hasOwn(modes27,plan.guidance)))
      throw Error('控制模式无效。');
    const m={...plan.mission};
    const keys=['name','team','points','tmf_size','observe','observe_side','editable','radar_board'];
    if(Object.keys(m).some(k=>!keys.includes(k)))throw Error('任务含不支持的字段，未载入。');
    // 固定观测模板不接受覆盖 TMF 配置，规范化包会显式写入默认值。
    if(m.observe&&!m.editable&&m.tmf_size===32)delete m.tmf_size;
    return {...m,fault:0,gap:2.2};
  }
  function bindImport({apply,status,ready}){
    const input=document.getElementById('routeFile');
    const button=document.getElementById('importRoute');
    button.onclick=()=>{if(ready())input.click()};
    input.onchange=async()=>{
      const file=input.files[0];
      input.value='';
      if(!file||!ready())return;
      button.disabled=true;
      try{
        if(file.size>65536)throw Error('航线包不能超过 64 KiB。');
        const original=JSON.parse(await file.text());
        const mission=restore(original);
        const auth=await fetch('/api/runs',{cache:'no-store'});
        if(!auth.ok)throw Error('本机校验服务不可用。');
        const result=await verify(mission,(await auth.json()).token);
        const checked=restore(result);
        if(!ready())return;
        const warning=original.guidance&&original.guidance!==result.guidance?
          '原包为「'+modes27[original.guidance]+'」，未包含仿真障碍。导入后按普通航点处理，复跑或导出前请重新设置障碍和控制模式。\n':'';
        if(!confirm(warning+'用「'+checked.name+'」替换当前草稿？共 '+checked.points.length+' 个航点。仅载入编辑器，不启动飞行。'))return;
        await apply(checked);
      }catch(error){status(error instanceof SyntaxError?'JSON 格式无效，未载入。':error.message,true)}
      finally{button.disabled=false}
    };
  }
  globalThis.routeMode={offline,bindImport,async exportPlan(mission,token){
    const plan=await verify(mission,token);
    const note=(plan.guidance?'控制模式 · '+modes27[plan.guidance]+'\n':'')+plan.requirements.join('\n');
    if(!confirm('导出 '+plan.mission.name+'？\n'+note+'\n仅保存 JSON，不连接飞机。'))return false;
    const link=document.createElement('a');
    link.download=terrain+'-'+plan.mission.name+'.json';
    link.href=URL.createObjectURL(new Blob([JSON.stringify(plan,null,2)],{type:'application/json'}));
    link.click();
    setTimeout(()=>URL.revokeObjectURL(link.href),10000);
    return true;
  }};
})();

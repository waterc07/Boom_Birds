const $=id=>document.getElementById(id);
const dims=['sx','sy','sz'],motion=['axis','amp','period','phase'];
const fields=['x','y',...motion,...dims];

export function preset(n,team){
  const sign=team==='red'?-1:1;
  const amp=[.26,.32,.38][n-1],period=[4.4,5,6][n-1];
  return [[.1216,2.0303],[-.2513,2.5131],[-.6242,2.9958]].map(([x,y])=>({
    x:sign*x,y:sign*y,amp,period,axis:sign<0?-142.32:37.68,phase:0,sx:.3,sy:.3,sz:.74
  }));
}
export function sameBoxes(a,b){
  if(!a&&!b)return true;
  return !!a?.length&&a.length===b?.length&&a.every((p,i)=>p.z===b[i].z&&fields.every(k=>p[k]===b[i][k]));
}
export function boxDescription(n,boxes,team){
  if(!boxes)return '旧版首箱横移 ±'+[12,13,14][n-1]+' cm，周期 '+['5.6','4.8','4.0'][n-1]+' s';
  const b=boxes[0];
  if(!sameBoxes(boxes,preset(n,team)))return '手动布设 · '+boxes.filter(p=>p.amp>0).length+' 动 / '+boxes.filter(p=>!p.amp).length+' 静';
  return '同步横穿 ±'+Math.round(b.amp*100)+' cm，周期 '+b.period.toFixed(1)+' s';
}

export function createBoxEditor({current,refresh,fit,remember,drag,say,display}){
  const inputs=[...$('boxFields').querySelectorAll('[data-field]')];
  const pickers=[...$('boxPicker').querySelectorAll('button')];
  let selected=0,editing=true,played=null,frame=null,start;
  const clock=$('boxTime'),play=$('animateBoxes');
  const boxes=()=>current().crossing;
  const selectedIndex=()=>editing&&boxes()?selected:-1;
  function time(t){
    played=t;display(t);
    clock.value=t??0;
    $('boxClock').textContent=t==null?'中心':t.toFixed(2)+' s';
  }
  function stop(t=null){
    if(frame!=null)cancelAnimationFrame(frame);
    frame=null;
    play.textContent='▶ 预演';play.setAttribute('aria-pressed',false);
    time(t);
  }
  function animate(now){
    if(!boxes()||$('planner').hidden||!editing)return stop();
    const t=Math.max(0,(now-start)/1000);
    if(t>=Number(clock.max))return stop(Number(clock.max));
    time(t);
    frame=requestAnimationFrame(animate);
  }
  play.onclick=()=>{
    if(frame!=null)return stop(played);
    play.textContent='Ⅱ 暂停';play.setAttribute('aria-pressed',true);
    start=performance.now()-1000*(played===Number(clock.max)?0:(played??0));
    frame=requestAnimationFrame(animate);
  };
  clock.oninput=()=>stop(clock.valueAsNumber);
  $('centerBoxes').onclick=()=>stop();
  function select(i){
    if(!boxes()?.[i])return;
    selected=i;editing=true;stop();refresh();
  }
  function move(i,x,y){
    const b=boxes()?.[i];if(!b)return;
    const limit=(n,max)=>Math.max(-max,Math.min(max,Math.round(n*100)/100));
    x=limit(x,13.9);y=limit(y,7.4);
    if(b.x===x&&b.y===y)return;
    drag();selected=i;Object.assign(b,{x,y});refresh();
  }
  function setMode(i=0,edit=true){
    stop();selected=i;editing=edit;
  }
  $('pointTab').onclick=()=>{setMode(selected,false);refresh()};
  $('boxTab').onclick=()=>select(selected);
  pickers.forEach((button,i)=>button.onclick=()=>select(i));
  $('resetBoxes').onclick=()=>{
    remember();stop();current().crossing=preset(current().moving,current().team);refresh();fit();
  };
  $('syncBoxes').onclick=()=>{
    remember();stop();
    const source=boxes()[selected];
    for(const b of boxes())for(const key of [...dims,...motion])b[key]=source[key];
    refresh();fit();say('全部箱体已采用 '+ 'ABC'[selected]+' 的运动参数和尺寸。各自中心未变。');
  };
  for(const input of inputs){
    const k=input.dataset.field;
    input.onchange=()=>{
      const b=boxes()?.[selected];if(!b)return;
      if(!input.validity.valid||!Number.isFinite(Number(input.value))){
        input.value=b[k];say('请输入 '+input.min+' 至 '+input.max+' 之间的数字。已恢复原值。',true);
        return;
      }
      if(b[k]===Number(input.value))return;
      remember();stop();b[k]=Number(input.value);refresh();fit();
    };
  }
  function mark(button,on){
    button.classList.toggle('selected',on);
    button.setAttribute('aria-pressed',on);
  }
  function render(){
    if(boxes())selected=Math.min(selected,boxes().length-1);
    const edit=selectedIndex()>=0;
    $('addBox').hidden=!!boxes();
    $('addAnother').hidden=(boxes()?.length??0)>=3;
    $('resetBoxes').hidden=!!current().manual;
    $('boxHeight').hidden=!current().manual;
    $('boxHeightHint').textContent=current().manual?'箱心 Z 为场地绝对高度。P01 静置质心 Z = 1.842 m。':'箱心 Z 固定 2.422 m。';
    $('syncBoxes').hidden=boxes()?.length<2;
    $('syncBoxes').textContent='运动及尺寸应用到全部箱体';
    $('editorTabs').hidden=!boxes();
    $('pointHelp').hidden=edit;
    $('addPoint').hidden=$('addHome').hidden=$('pointList').hidden=edit;
    $('obstacleBox').hidden=!!boxes();
    $('boxFields').hidden=$('motionPreview').hidden=!edit;
    mark($('boxTab'),edit);mark($('pointTab'),!edit);
    $('movingKey').textContent=edit?'拖动箱体或点击空白处设中心。白线为行程，虚框为选中箱。':'粉色方块为箱体，白线为中心行程。';
    if(!edit){if(played!=null||frame!=null)stop();return}
    const b=boxes()[selected];
    pickers.forEach((button,i)=>{button.hidden=i>=boxes().length;mark(button,i===selected)});
    $('removeBox').textContent='移除 '+ 'ABC'[selected];
    for(const input of inputs)input.value=b[input.dataset.field]??2.422;
    const speed=b.amp*2*Math.PI/b.period;
    const travel=b.amp?'全行程 '+(2*b.amp).toFixed(2)+' m · 峰速 '+speed.toFixed(2)+' m/s':'固定';
    $('boxSummary').textContent='箱 '+ 'ABC'[selected]+' · '+travel+'\n'+boxDescription(current().moving,boxes(),current().team);
    $('boxRule').textContent=sameBoxes(boxes(),preset(current().moving,current().team))?
      '预设每隔 '+(b.period/2).toFixed(1)+' s 同步越线。':'手动布设不参与全项 30 s 评定。';
  }
  return {select,move,render,setMode,selectedIndex,pause:()=>stop(played),preview:()=>played,snapshot:()=>[selected,editing]};
}

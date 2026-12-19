'use strict';
const canvas=document.getElementById('monitor'),ctx=canvas.getContext('2d');
let latest={scan:null,task:null};
const colors={background:'#0b1117',panel:'#101820',line:'#33434e',grid:'#26343d',text:'#d8e3e9',muted:'#899ca7',scan:'#83e4c1',radar:'#ef7773',body:'#6faeff',origin:'#83e3c0',pose:'#f5be63',estimate:'#e58ebc',target:'#a7b6ff'};
Object.assign(colors,{curve:'#ffbf69',straight:'#55d8ff',actual:'#94a3b8'});
let monitorConnected=true;
function pathInBody(task,vehicle){
  if(vehicle&&(task?.stage==='TABLE_RETURN'||task?.stage==='WAIT_SOFT_PAUSE'&&task?.return_reference&&task?.return_mode==='table_direct')){
    const r=task.return_reference;
    const straight=r?.map===task?.vehicle?.map?[r.start,r.target].filter(p=>Array.isArray(p)&&p.every(Number.isFinite)).map(p=>mapPoseToBody(p,vehicle)):[];
    const actual=(task.actual_trajectory||[]).filter(p=>Array.isArray(p)&&p.every(Number.isFinite)).map(p=>mapPoseToBody(p,vehicle));
    return {curve:[],straight,actual};
  }
  const path=task?.planned_path;
  if(!vehicle||!path?.valid||path.map!==task?.vehicle?.map)return {curve:[],straight:[],actual:[]};
  const curve=[],straight=[];
  for(const p of path.points||[]){
    if(!Array.isArray(p.pose)||!p.pose.every(Number.isFinite))continue;
    const q=mapPoseToBody(p.pose,vehicle);
    if(p.remaining_m>=path.terminal_straight_m-1e-8)curve.push(q);
    if(p.remaining_m<=path.terminal_straight_m+1e-8)straight.push(q);
  }
  const actual=(task.actual_trajectory||[]).filter(p=>Array.isArray(p)&&p.every(Number.isFinite)).map(p=>mapPoseToBody(p,vehicle));
  return {curve,straight,actual};
}
function drawPolyline(points,xy,color,dashed=false){
  if(points.length<2)return;
  ctx.strokeStyle=color;ctx.lineWidth=2.5;ctx.lineJoin='round';ctx.setLineDash(dashed?[5,4]:[]);ctx.beginPath();
  points.forEach((p,i)=>{const q=xy(p);if(i)ctx.lineTo(q[0],q[1]);else ctx.moveTo(q[0],q[1]);});
  ctx.stroke();ctx.setLineDash([]);
}
function pathStatus(task){
  if(task?.stage==='WAIT_SOFT_PAUSE')return '外部软急停 · 等待解除后继续运行';
  if(task?.stage==='TABLE_RETURN')return 'TABLE直线返程 · 当前取货点 → 配置目标 · '+(task.return_reference?'路线已提交':'准备路线');
  const path=task?.planned_path,actual=task?.vehicle?.motion_feedback_raw?.[1];
  const deg=v=>Number.isFinite(v)?(v*180/Math.PI).toFixed(1)+'°':'—';
  if(!path)return '等待规划路径';
  return (task.busy?(task.stage==='REMOTE_RETURN'?'去程规划（当前遥控返程）':'当前去程规划'):'历史去程规划')+' · '+path.algorithm+' · 版本 '+path.version+' · '+(task.path_frozen?'已冻结':'目标更新前保持')+
    ' · 末段 '+path.terminal_straight_m.toFixed(3)+' m · 峰值规划舵角 '+deg(path.maximum_steering_rad)+
    ' · 参考 '+deg(task.reference_steering_rad)+' / 实测 '+deg(actual)+(task.turning_rate_limited?' · 转舵需求限速':'')+
    (!task.busy&&task.result==='complete'?' · 已完成，等待启动':'');
}

function scanPoints(scan,extrinsics){
  if(!scan?.ranges)return [];
  const flip=extrinsics?.upside_down?-1:1,points=[];
  scan.ranges.forEach((r,i)=>{if(!Number.isFinite(r)||r<=0||r<scan.range_min||r>scan.range_max)return;
    const a=scan.angle_min+i*scan.angle_increment;points.push([r*Math.cos(a),flip*r*Math.sin(a)]);});
  return points;
}
function bodyPoint(p,e){
  const d=Math.PI/180,roll=(e.roll_deg||0)*d,pitch=(e.pitch_deg||0)*d,yaw=(e.yaw_deg||0)*d;
  const cr=Math.cos(roll),sr=Math.sin(roll),cp=Math.cos(pitch),sp=Math.sin(pitch),cy=Math.cos(yaw),sy=Math.sin(yaw);
  const x=cy*cp*p[0]+(cy*sp*sr-sy*cr)*p[1];
  const y=sy*cp*p[0]+(sy*sp*sr+cy*cr)*p[1];
  return [x+e.translation_m[0],y+e.translation_m[1]];
}
function mapPoseToBody(pose,vehicle){
  const dx=pose[0]-vehicle[0],dy=pose[1]-vehicle[1],c=Math.cos(vehicle[2]+Math.PI),s=Math.sin(vehicle[2]+Math.PI);
  return [c*dx+s*dy,-s*dx+c*dy,Math.atan2(Math.sin(pose[2]-vehicle[2]),Math.cos(pose[2]-vehicle[2]))];
}
function radarPosition(extrinsics){
  const p=extrinsics?.translation_m;
  return Array.isArray(p)&&p.length===3&&p.every(Number.isFinite)?p:null;
}
function fit(points,width,height,padding){
  let minX=Infinity,maxX=-Infinity,minY=Infinity,maxY=-Infinity;
  for(const p of points){minX=Math.min(minX,p[0]);maxX=Math.max(maxX,p[0]);minY=Math.min(minY,p[1]);maxY=Math.max(maxY,p[1]);}
  if(!points.length){minX=-1;maxX=1;minY=-1;maxY=1;}
  if(maxX-minX<.2){minX-=.5;maxX+=.5;}if(maxY-minY<.2){minY-=.5;maxY+=.5;}
  const scale=Math.min((width-padding*2)/(maxX-minX),(height-padding*2)/(maxY-minY));
  const cx=(minX+maxX)/2,cy=(minY+maxY)/2;
  return p=>[width/2+(p[0]-cx)*scale,height/2-(p[1]-cy)*scale];
}
function drawPolygon(points,xy,color,dashed){
  if(!points?.length)return;
  ctx.strokeStyle=color;ctx.lineWidth=2;ctx.lineJoin='round';ctx.setLineDash(dashed?[5,4]:[]);ctx.beginPath();
  points.forEach((p,i)=>{const q=xy(p);if(i)ctx.lineTo(q[0],q[1]);else ctx.moveTo(q[0],q[1]);});
  ctx.closePath();ctx.stroke();ctx.setLineDash([]);
}
function drawPose(entry,xy){
  const [label,p,color]=entry,q=xy(p),direction=p[2];
  ctx.fillStyle=color;ctx.strokeStyle=color;ctx.lineWidth=1.5;ctx.beginPath();ctx.arc(q[0],q[1],4,0,Math.PI*2);ctx.fill();
  ctx.beginPath();ctx.moveTo(q[0],q[1]);ctx.lineTo(q[0]+16*Math.cos(direction),q[1]-16*Math.sin(direction));ctx.stroke();
  ctx.font='10px system-ui, sans-serif';ctx.fillText(label,q[0]+7,q[1]-7);
}
function roundedRect(x,y,w,h,r){ctx.beginPath();ctx.roundRect(x,y,w,h,r);ctx.fill();ctx.stroke();}
function drawScene(state,task){
  const scan=state?.scan,extrinsics=state?.extrinsics,points=scanPoints(scan,extrinsics).map(p=>extrinsics?bodyPoint(p,extrinsics):p);
  const radarRoi=(state?.roi?.radar_corners||[]).map(p=>extrinsics?bodyPoint(p,extrinsics):p);
  const bodyRoi=state?.roi?.body_corners||[],vehicle=task?.vehicle?.pose_head_map;
  const radar=radarPosition(extrinsics),entries=[];
  const paths=pathInBody(task,vehicle),path=task?.planned_path;
  if(vehicle){
    entries.push(['真实定位 0x100',[0,0,0],colors.pose]);
    for(const [label,pose,color] of [['固定起点',task?.origin?.pose_head_map,colors.origin],['命令估算位置',task?.estimate?.pose_head_map,colors.estimate],['采用目标',task?.target?.pose_head_map,colors.target]])
      if(pose)entries.push([label,mapPoseToBody(pose,vehicle),color]);
  }
  if(vehicle&&path?.valid&&path.map===task?.vehicle?.map){
    for(const [label,pose,color] of [['曲直衔接',path.completion_pose,colors.straight],['货架端面中心',path.rack_face_pose,colors.radar]])
      if(pose)entries.push([label,mapPoseToBody(pose,vehicle),color]);
  }
  const mapPoints=entries.map(v=>v[1]),extent=points.concat(radarRoi,bodyRoi,mapPoints,paths.curve,paths.straight,paths.actual,radar?[radar]:[],[[0,0]]);
  const rect=canvas.getBoundingClientRect(),edge=10;
  ctx.fillStyle=colors.background;ctx.fillRect(0,0,rect.width,rect.height);
  ctx.fillStyle=colors.panel;ctx.strokeStyle=colors.line;ctx.lineWidth=1;roundedRect(edge+.5,edge+.5,rect.width-edge*2-1,rect.height-edge*2-1,5);
  ctx.fillStyle=colors.text;ctx.font='600 13px system-ui, sans-serif';ctx.fillText('统一空间视图 · 车体 B 坐标',edge+14,edge+22);
  ctx.fillStyle=colors.muted;ctx.font='11px system-ui, sans-serif';
  ctx.fillText(vehicle?'雷达点云与地图标记按最新 0x100 定位对齐':'等待真实定位；当前显示车体局部点云与 ROI',edge+14,edge+40);
  ctx.fillStyle=colors.radar;ctx.font='11px system-ui, sans-serif';
  ctx.fillText(radar?'雷达 B: X='+radar[0].toFixed(3)+'  Y='+radar[1].toFixed(3)+'  Z='+radar[2].toFixed(3)+' m':'雷达坐标不可用',edge+14,edge+57);
  const plot={x:edge+12,y:edge+68,w:rect.width-edge*2-24,h:rect.height-edge-80};
  ctx.save();ctx.beginPath();ctx.rect(plot.x,plot.y,plot.w,plot.h);ctx.clip();
  const local=fit(extent,plot.w,plot.h,24),xy=p=>{const q=local(p);return [plot.x+q[0],plot.y+q[1]];};
  ctx.strokeStyle=colors.grid;ctx.lineWidth=1;
  const zeroX=xy([0,0])[0],zeroY=xy([0,0])[1];
  if(zeroX>=plot.x&&zeroX<=plot.x+plot.w){ctx.beginPath();ctx.moveTo(zeroX,plot.y);ctx.lineTo(zeroX,plot.y+plot.h);ctx.stroke();}
  if(zeroY>=plot.y&&zeroY<=plot.y+plot.h){ctx.beginPath();ctx.moveTo(plot.x,zeroY);ctx.lineTo(plot.x+plot.w,zeroY);ctx.stroke();}
  ctx.fillStyle=colors.scan;
  for(const p of points){const q=xy(p);ctx.beginPath();ctx.arc(q[0],q[1],2,0,Math.PI*2);ctx.fill();}
  drawPolygon(bodyRoi,xy,colors.body,false);drawPolygon(radarRoi,xy,colors.radar,true);
  ctx.save();if(!monitorConnected)ctx.globalAlpha=.4;
  drawPolyline(paths.actual,xy,colors.actual,true);drawPolyline(paths.curve,xy,colors.curve);drawPolyline(paths.straight,xy,colors.straight);
  ctx.restore();
  for(const entry of entries)drawPose(entry,xy);
  if(!vehicle){const q=xy([0,0]);ctx.fillStyle=colors.pose;ctx.beginPath();ctx.arc(q[0],q[1],4,0,Math.PI*2);ctx.fill();}
  if(radar){
    const q=xy(radar);ctx.strokeStyle=colors.radar;ctx.lineWidth=2;
    ctx.beginPath();ctx.arc(q[0],q[1],6,0,Math.PI*2);ctx.moveTo(q[0]-9,q[1]);ctx.lineTo(q[0]+9,q[1]);
    ctx.moveTo(q[0],q[1]-9);ctx.lineTo(q[0],q[1]+9);ctx.stroke();
    ctx.fillStyle=colors.radar;ctx.font='10px system-ui, sans-serif';
    ctx.fillText('雷达',Math.max(plot.x+2,Math.min(q[0]+10,plot.x+plot.w-30)),Math.max(plot.y+12,Math.min(q[1]+18,plot.y+plot.h-3)));
  }
  ctx.restore();
  ctx.fillStyle=colors.muted;ctx.font='10px system-ui, sans-serif';ctx.fillText('X 前向 (m)',edge+13,rect.height-14);ctx.fillText('Y 左向 (m)',edge+85,rect.height-14);
}
function render(){
  const rect=canvas.getBoundingClientRect(),dpr=window.devicePixelRatio||1;
  if(!rect.width||!rect.height)return;
  const width=Math.round(rect.width*dpr),height=Math.round(rect.height*dpr);
  if(canvas.width!==width||canvas.height!==height){canvas.width=width;canvas.height=height;}
  ctx.setTransform(dpr,0,0,dpr,0,0);drawScene(latest.scan,latest.task);
}
const resizeObserver=new ResizeObserver(render);resizeObserver.observe(canvas);
function pickupErrorStatus(task){
  const arrival=task?.pickup_arrival,b=arrival?.body_error_m,m=arrival?.map_error_m;
  if(!Array.isArray(b)||!Array.isArray(m)||b.length!==2||m.length!==2||![...b,...m].every(Number.isFinite))return '本轮尚无取货到点误差';
  const signed=value=>(value<0?'':'+')+value.toFixed(3)+' m';
  return `第${arrival.cycle}轮取货到点误差（AGV−目标，停稳实测）：车体系 X ${signed(b[0])} · Y ${signed(b[1])}；地图 X ${signed(m[0])} · Y ${signed(m[1])}。返程期间保留此值`;
}
async function poll(){
  try{
    const response=await fetch('/api/snapshot',{signal:AbortSignal.timeout(2000),cache:'no-store'});if(!response.ok)throw new Error(`HTTP ${response.status}`);
    const state=await response.json(),raw=state.scan,task=state.task;
    latest={scan:raw,task};monitorConnected=true;
    document.getElementById('mode').textContent=task?`${task.mode==='shadow'?'影子检查（只读）':'实车模式'} · ${task.stage} · 返程 ${task.return_mode||'未知'} · 轮次 ${task.cycle} · 完成 ${task.completed_cycles}`+((task.stage==='REMOTE_RETURN'||task.stage==='TABLE_RETURN')&&Number.isFinite(task.progress)?` · 返程进度 ${(Math.max(0,Math.min(1,task.progress))*100).toFixed(0)}%`:''):'扫描诊断';
    document.getElementById('health').textContent=(task?.vehicle?.telemetry_scope==='pose_only'?'TABLE定位遥测 · 运行/结束依据211，故障依据212/213 · ':(task?.vehicle?'贴货0x55 '+(task.vehicle.contact_valid?(task.vehicle.contact_input===1?'1 已贴合':'0 未贴合'):'反馈无效')+' · ':''))+(raw?.scan_healthy?'扫描新鲜':'等待扫描或扫描已过期')+(task?.return_controller_completed&&!task?.return_stop_verified?' · TABLE控制器已完成（未作实测停稳验收）':'')+(task?.message?` · ${task.message}`:'');
    const dot=document.getElementById('health-dot');dot.className='status-dot'+(raw?.scan_healthy?' healthy':response.ok?'':' error');
    render();
    document.getElementById('prediction').textContent=task?.estimate?'来源 '+task.estimate.source+' · 真实定位年龄 '+task.estimate.real_pose_age_s.toFixed(3)+' s · 校正 '+task.estimate.correction_m.toFixed(3)+' m / '+(task.estimate.correction_rad*180/Math.PI).toFixed(2)+'° · 重规划 '+task.replan_sequence:'暂无估算位置';
    document.getElementById('path-status').textContent=pathStatus(task);
    document.getElementById('pickup-error').textContent=pickupErrorStatus(task);
    document.getElementById('state').textContent=JSON.stringify(state,(key,value)=>['ranges','points','actual_trajectory'].includes(key)?undefined:value,2);
  }catch(error){monitorConnected=false;document.getElementById('pickup-error').textContent=pickupErrorStatus(latest.task)+'（连接中断，历史值）';document.getElementById('path-status').textContent='连接中断：保留最后路径，仅供历史参考';latest={scan:null,task:latest.task};render();document.getElementById('health-dot').className='status-dot error';document.getElementById('health').textContent=`监控连接中断：${error.message}`;}
  setTimeout(poll,500);
}
render();poll();

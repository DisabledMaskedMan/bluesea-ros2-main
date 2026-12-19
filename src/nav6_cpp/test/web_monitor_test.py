"""Execute the actual monitor JavaScript with a recording canvas (no vehicle I/O)."""
import ctypes
import ctypes.util
import json
from pathlib import Path
import shutil
import subprocess
import sys

source=Path(sys.argv[1]).read_text()
harness=r"""
const labels=[],marks=[];let viewport={width:1200,height:700};
const context=new Proxy({}, {get:(o,k)=>o[k]||(o[k]=(...a)=>{if(k==='fillText')labels.push(a);if(k==='arc')marks.push(a);})});
const canvasObject={getContext:()=>context,getBoundingClientRect:()=>viewport};
const document={getElementById:id=>id==='monitor'?canvasObject:{}};
const window={devicePixelRatio:2};
const ResizeObserver=class {observe(){}};
const AbortSignal={timeout:()=>null};
const fetch=()=>new Promise(()=>{});
const setTimeout=()=>{};
"""
tests=r"""
function require(ok,message){if(!ok)throw new Error(message);}
function near(a,b){return Math.abs(a-b)<1e-8;}
const vehicle=[-.18077898,.46661454,-.0030910664],target=[-5.20656266709,.373827711375,.284003104216];
const actual=mapPoseToBody(target,vehicle);
require(near(actual[0],5.025472867411211)&&near(actual[1],.108321391700699),'real recorded target sign regression');
require(near(actual[2],target[2]-vehicle[2]),'fork arrow must not receive an extra pi');
for(const yaw of [0,Math.PI/2,-Math.PI/2,Math.PI]){
 const v=[2,-3,yaw],b=[4,.7,.2],a=yaw+Math.PI;
 const p=[v[0]+Math.cos(a)*b[0]-Math.sin(a)*b[1],v[1]+Math.sin(a)*b[0]+Math.cos(a)*b[1],yaw+b[2]];
 const q=mapPoseToBody(p,v);require(q.every((x,i)=>near(x,b[i])),'body/map roundtrip');
}
const ext={translation_m:[.48,-.236429124909,.17],yaw_deg:3.24465932182,upside_down:true};
require(radarPosition(ext)===ext.translation_m,'radar must use API extrinsics');
require(radarPosition(null)===null&&radarPosition({translation_m:[1,2]})===null,'missing extrinsics');
const roi=[[.92,-2],[8.57,-2],[8.57,2],[.92,2]];
const inverse=p=>{const a=ext.yaw_deg*Math.PI/180,dx=p[0]-ext.translation_m[0],dy=p[1]-ext.translation_m[1];return [Math.cos(a)*dx+Math.sin(a)*dy,-Math.sin(a)*dx+Math.cos(a)*dy];};
roi.forEach(p=>{const q=bodyPoint(inverse(p),ext);require(near(p[0],q[0])&&near(p[1],q[1]),'dual ROI alignment');});
const scan={ranges:[1,2,null,-1,Infinity],angle_min:0,angle_increment:.2,range_min:.1,range_max:10};
require(scanPoints(scan,ext).length===2,'scan filtering');
const state={scan,extrinsics:ext,roi:{body_corners:roi,radar_corners:roi.map(inverse)}};
for(const width of [1200,320]){
 viewport={width,height:600};labels.length=0;marks.length=0;
 drawScene(state,{vehicle:{pose_head_map:vehicle},target:{pose_head_map:target},origin:{pose_head_map:vehicle},estimate:{pose_head_map:vehicle}});
 require(labels.some(x=>x[0].includes('X=0.480')&&x[0].includes('Y=-0.236')&&x[0].includes('Z=0.170')),'radar coordinates missing');
 require(labels.some(x=>x[0]==='采用目标')&&labels.some(x=>x[0]==='雷达'),'target/radar labels missing');
 require(marks.length>=7&&marks.every(a=>a.slice(0,3).every(Number.isFinite)),'point cloud and markers not drawn');
 labels.length=0;drawScene(state,null);require(labels.some(x=>x[0]==='雷达'),'radar needs no real localization');
 drawScene({extrinsics:ext},null);drawScene({},null);
}

const plannedTask={vehicle:{pose_head_map:vehicle,map:'test'},busy:true,path_frozen:true,reference_steering_rad:.2,planned_path:{valid:true,map:'test',version:7,algorithm:'fixed_terminal_quintic_v3',terminal_straight_m:1.563,maximum_steering_rad:.5,completion_pose:target,rack_face_pose:target,points:[{pose:vehicle,remaining_m:3},{pose:target,remaining_m:1.563},{pose:target,remaining_m:0}]},actual_trajectory:[vehicle,target]};
const projected=pathInBody(plannedTask,vehicle);
require(projected.curve.length===2&&projected.straight.length===2&&projected.actual.length===2,'path segments not split at shared join');
require(projected.curve.every(p=>p.every(Number.isFinite)),'nonfinite map projection');
require(pathInBody({...plannedTask,vehicle:{pose_head_map:vehicle,map:'other'}},vehicle).curve.length===0,'cross-map path rendered');
const tableTask={...plannedTask,stage:'TABLE_RETURN',return_mode:'table_direct',return_reference:{map:'test',start:vehicle,target}};
require(pathInBody(tableTask,vehicle).curve.length===0&&pathInBody(tableTask,vehicle).straight.length===2,'TABLE reference mixed with outbound curve');
require(pathStatus(tableTask).includes('TABLE直线返程'),'TABLE mode label missing');
require(pathStatus(plannedTask).includes('已冻结')&&pathStatus({...plannedTask,busy:false,result:'complete'}).includes('等待启动'),'path state labels');
labels.length=0;drawScene(state,plannedTask);
require(labels.some(x=>x[0]==='曲直衔接')&&labels.some(x=>x[0]==='货架端面中心'),'path markers missing');
monitorConnected=false;drawScene(state,plannedTask);monitorConnected=true;
require(pickupErrorStatus(null).includes('尚无'),'missing arrival must not show zero');
require(pickupErrorStatus({pickup_arrival:{body_error_m:[NaN,0],map_error_m:[0,0]}}).includes('尚无'),'invalid arrival must not show zero');
const arrivalTask={pickup_arrival:{cycle:2,body_error_m:[-.012,.023],map_error_m:[.012,-.023]}};
const arrivalText=pickupErrorStatus(arrivalTask);
require(arrivalText.includes('第2轮')&&arrivalText.includes('X -0.012 m')&&arrivalText.includes('Y +0.023 m')&&arrivalText.includes('AGV−目标'),'pickup error sign/units/frame');
require(pickupErrorStatus({...arrivalTask,vehicle:{pose_head_map:[100,100,0]},stage:'TABLE_RETURN'})===arrivalText,'return pose overwrote pickup error');
'web monitor coordinate/render checks passed';
"""
program=harness+source+tests
node=shutil.which('node') or shutil.which('nodejs')
if node:
 result=subprocess.run([node,'-e',program],text=True,capture_output=True)
 print(result.stdout+result.stderr,end='');sys.exit(result.returncode)
name=ctypes.util.find_library('javascriptcoregtk-4.0') or ctypes.util.find_library('javascriptcoregtk-4.1')
if not name:
 print('SKIP: no Node.js or JavaScriptCore runtime');sys.exit(77)
lib=ctypes.CDLL(name);ptr=ctypes.c_void_p
lib.JSGlobalContextCreate.argtypes=[ptr];lib.JSGlobalContextCreate.restype=ptr
lib.JSStringCreateWithUTF8CString.argtypes=[ctypes.c_char_p];lib.JSStringCreateWithUTF8CString.restype=ptr
lib.JSEvaluateScript.argtypes=[ptr,ptr,ptr,ptr,ctypes.c_int,ctypes.POINTER(ptr)];lib.JSEvaluateScript.restype=ptr
lib.JSValueToStringCopy.argtypes=[ptr,ptr,ctypes.POINTER(ptr)];lib.JSValueToStringCopy.restype=ptr
lib.JSStringGetMaximumUTF8CStringSize.argtypes=[ptr];lib.JSStringGetMaximumUTF8CStringSize.restype=ctypes.c_size_t
lib.JSStringGetUTF8CString.argtypes=[ptr,ctypes.c_char_p,ctypes.c_size_t];lib.JSStringGetUTF8CString.restype=ctypes.c_size_t
lib.JSStringRelease.argtypes=[ptr];lib.JSGlobalContextRelease.argtypes=[ptr]
ctx=lib.JSGlobalContextCreate(None);code=lib.JSStringCreateWithUTF8CString(program.encode());error=ptr()
result=lib.JSEvaluateScript(ctx,code,None,None,1,ctypes.byref(error))
value=lib.JSValueToStringCopy(ctx,error.value or result,None)
size=lib.JSStringGetMaximumUTF8CStringSize(value);buf=ctypes.create_string_buffer(size)
lib.JSStringGetUTF8CString(value,buf,size);print(buf.value.decode())
lib.JSStringRelease(value);lib.JSStringRelease(code);lib.JSGlobalContextRelease(ctx)
sys.exit(1 if error.value else 0)

"use strict";
const $ = id => document.getElementById(id);
let snapshot = null, token = "", posting = false, connected = false, lastSignature = "";
const active = s => ["starting", "running", "cancelling"].includes(s);
const statusNames = {idle:"尚未运行",starting:"准备中",running:"执行中",cancelling:"取消中",completed:"任务完成",failed:"任务失败",budget_exhausted:"达到上限",cancelled:"已取消",command_uncertain:"状态待核实"};
const phases = {IDLE:"等待任务",PLANNING:"从当前状态规划路径",STARTING:"建立独立执行端",SUBMITTING:"提交当前目标参考",WAITING_ACTION:"等待 P1 执行结果",VERIFYING_STEP:"核验本次目标",VERIFYING_TASK:"核验整个任务",CHOOSING_RECOVERY:"选择允许的恢复方式",RECOVERING_REFERENCE:"重新跟踪原参考",STOPPING:"停止与收尾核验",FINISHED:"本次任务已结束"};
const reasons = {GOAL_VERIFIED:"所有目标均已核验",RECOVERY_LIMIT:"重试一次仍失败，按上限退出",STOP_UNVERIFIED:"缺少有效证据，未宣称停稳",CANCELLED:"已响应取消请求",COMMAND_UNCERTAIN:"运动受理状态不确定，禁止续跑",TIME_LIMIT:"达到任务时间上限",STEP_LIMIT:"达到执行步数上限",DEMO_RUN_ERROR:"演示运行出错",DEMO_CLEANUP_ERROR:"收尾未完成",DEMO_PERSIST_ERROR:"运行结果未能保存",P1_SOURCE_CHANGED_RESTART_DEMO:"P1源码已变化，请重启演示服务",IO_TIMEOUT:"执行端等待超时"};
const actionNames = {accepted:"已受理",running:"跟踪中",succeeded:"成功",failed:"失败",cancelled:"已取消",timed_out:"超时",interrupted:"已中断"};
const scenarioHelp = {normal:"车辆依次到达目标并停稳，P2 核验后推进下一步。",recoverable:"P1 模式：无进展触发任务停止与停稳核验，不派发后续目标。脚本模式保留旧恢复测试。",unrecoverable:"P1 模式：执行失败后停止任务，不将无进展直接判为障碍。",stale:"提供方观测无效；不提交运动，也不把停车回执当作停稳证明。"};
const errors = {DEMO_BUSY:"已有任务正在运行，请等待或取消。",NO_MATCHING_ACTIVE_RUN:"当前任务已经结束，请刷新状态。",P1_SOURCE_REQUIRED:"未找到相邻 P1 源码，请使用完整源码包或 --backend script。",INVALID_TASK:"任务输入无效。",DEMO_FORWARD_ORDER_REQUIRED:"此直线演示只支持 A → B → C 的前向顺序。",INVALID_SESSION:"页面会话已失效，请刷新页面。"};

function text(id, value) { $(id).textContent = value; }
function node(tag, content, className) { const el = document.createElement(tag); if (content !== undefined) el.textContent = content; if (className) el.className=className; return el; }
function eventText(event) {
  if (event.event === "path_plan") return `目标 ${event.point_id} 路径规划：${event.status}`;
  if (["passive_decision","execution_decision"].includes(event.event)) return `${event.trigger} → ${event.decision}`;
  if (event.event === "phase") return (phases[event.phase] || event.phase) + (event.point_id ? ` · ${event.point_id}` : "");
  if (event.event === "step_verified") return `目标 ${event.point_id} 到达与停稳核验通过`;
  if (event.event === "recovery_decision") return event.skill === "RETRY_REFERENCE" ? "规则策略选择：有限原参考重试" : "策略选择结束任务";
  if (event.event === "intent") return ({navigate_to:"提交目标路径",request_replan:"请求原参考重跟踪",inspect_checkpoint:"查询检查点证据",finish_task:"汇总任务完成证据",get_action:"查询当前动作状态"})[event.tool] || "提交允许的操作";
  if (event.event === "cleanup") return event.stop_verified ? "收尾：停稳已核验" : "收尾：停稳未核验，不宣称安全完成";
  if (event.event === "finished") return (statusNames[event.state] || event.state) + " · " + (reasons[event.reason] || event.reason);
  return "P1 动作" + (actionNames[event.state] || event.state || "更新") + (event.reason ? ` · ${event.reason}` : "");
}

function render() {
  const s = snapshot; if (!s) return;
  const busy = active(s.status);
  $("start").disabled = !connected || posting || busy || (s.backend === "p1" && !s.p1_available);
  $("cancel").disabled = !connected || posting || !busy || s.status === "cancelling";
  $("task").disabled = busy; $("scenario").disabled = busy;
  if(busy){$("task").value=s.task;$("scenario").value=s.scenario;text("scenario-help",scenarioHelp[s.scenario]);}
  $("connection").className = "connection" + (connected ? " online" : "");
  text("connection", connected ? "本机已连接" : "连接中断");
  text("status", statusNames[s.status] || s.status);
  $("status").className = s.status === "completed" ? "status-success" : ["failed","budget_exhausted","command_uncertain"].includes(s.status) ? "status-failure" : "";
  text("reason", s.result ? (reasons[s.result.reason] || s.result.reason) : busy ? "执行结果决定下一阶段" : "准备好后点击开始");
  text("calls", `${s.calls} 次`); text("recoveries", `${s.recoveries} / ${s.backend === "p1" ? 0 : 1}`);
  text("elapsed", `${s.wall_elapsed_s.toFixed(1)} s`);
  text("phase", phases[s.phase] || s.phase);
  text("completion", `${s.verified.length} / ${s.points.length} 个目标`);
  $("progress").value = s.points.length ? s.verified.length/s.points.length : 0;
  const steps = $("steps"); steps.replaceChildren();
  if (!s.points.length) steps.append(node("span","尚未提交任务","empty"));
  s.points.forEach((p,i) => { const done=s.verified.includes(p), current=!done && busy && s.point_id===p, unfinished=!done&&!busy&&s.point_id===p;
    const el=node("div",undefined,"step"+(done?" done":current?" active":""));
    el.append(node("span",done?"✓":String(i+1),"step-mark"),node("span",`到达 ${p} · ${done?"已核验":current?"当前目标":unfinished?"未完成":"待执行"}`)); steps.append(el);
  });
  const w=s.world, o=w?.observation;
  text("backend", w?.backend_label || (s.backend==="p1"?"P1 数学执行端":"脚本替身"));
  text("sim-time", `仿真时间 ${(o?.sim_time_s || 0).toFixed(1)} s`);
  text("speedup", w?.speedup ? `数学仿真 ×${w.speedup}` : s.backend==="script" ? "脚本状态 · 无物理运动" : "固定空旷直线路段");
  text("position", `${(o?.vehicle_state?.x_m || 0).toFixed(2)} m`);
  text("speed", `${(o?.vehicle_state?.speed_mps || 0).toFixed(2)} m/s`);
  text("action", actionNames[w?.action?.state] || "空闲");
  const telemetry=s.telemetry||s.result?.state_snapshot;
  text("state-health",telemetry?`独立状态采集：${telemetry.usable?"有效":"不可用"} · 样本版本 ${telemetry.revision} · ${telemetry.collector.running?"采集中":"已停止"}；规划使用合成静态地图，无实时障碍感知。`:"状态采集：等待 P1 数学任务；脚本模式不启用独立采集。");
  $("stop").className="stop "+(s.stop_verified===true?"good":s.stop_verified===false?"bad":"neutral");
  text("stop", s.stop_verified===true?"停稳已核验":s.stop_verified===false?"停稳未核验":"停稳待核验");
  text("run-id",s.run_id?`RUN ${s.run_id.slice(0,8)}`:"独立任务 · 不自动续跑");
  const events=$("events");events.replaceChildren();
  const meaningful=s.events.filter(e=>!(e.event==="intent" && e.tool==="get_action")).slice(-12).reverse();
  if (!meaningful.length) events.append(node("li","启动后显示任务阶段、恢复选择和核验结果。","empty"));
  meaningful.forEach(e=>{const warning=(e.event==="finished" && e.state!=="completed")||(e.event==="cleanup"&&!e.stop_verified)||(e.event==="result"&&e.state==="failed");const li=node("li",undefined,warning?"warning":["step_verified","finished"].includes(e.event)?"important":"");li.append(node("time",e.at_s.toFixed(1)+"s"),node("span",eventText(e)));events.append(li);});
  ["trace","result","profile"].forEach(k=>$("download-"+k).disabled=!s.downloads[k]);
  draw();
}

function draw() {
  const canvas=$("map"), rect=canvas.getBoundingClientRect(), ratio=window.devicePixelRatio||1;
  const width=rect.width,height=rect.height;if(!width||!height)return;
  if(canvas.width!==Math.round(width*ratio)||canvas.height!==Math.round(height*ratio)){canvas.width=Math.round(width*ratio);canvas.height=Math.round(height*ratio);}
  const c=canvas.getContext("2d");c.setTransform(ratio,0,0,ratio,0,0);c.clearRect(0,0,width,height);
  const s=snapshot,w=s?.world, targets=w?.targets||(s?.backend==="script"?{A:[1,0],B:[2,0],C:[3,0]}:{A:[2,0],B:[4,0],C:[6,0]});
  const end=Math.max(...Object.values(targets).map(p=>p[0]))+.6, left=38,right=width-25,mid=height*.54;
  const X=x=>left+(right-left)*x/end,Y=y=>mid-y*45;
  c.strokeStyle="#eef3ee";c.lineWidth=1;
  for(let x=0;x<=end;x+=.5){c.beginPath();c.moveTo(X(x),20);c.lineTo(X(x),height-28);c.stroke();}
  for(let y=25;y<height-20;y+=25){c.beginPath();c.moveTo(12,y);c.lineTo(width-8,y);c.stroke();}
  c.fillStyle="#f0f4ef";c.beginPath();c.roundRect(16,mid-28,width-25,56,10);c.fill();
  c.strokeStyle="#dbe6da";c.setLineDash([5,6]);c.beginPath();c.moveTo(16,mid);c.lineTo(width-9,mid);c.stroke();c.setLineDash([]);
  c.font='10px "Segoe UI",sans-serif';c.textAlign="center";c.fillStyle="#a0afa2";
  for(let x=0;x<=end;x+=1)c.fillText(x+"m",X(x),height-12);
  c.fillStyle="#7a9180";c.fillText("起点",X(0),mid+52);
  function line(points,color,dash,lw){if(!points?.length)return;c.strokeStyle=color;c.lineWidth=lw;c.setLineDash(dash);c.beginPath();points.forEach((p,i)=>i?c.lineTo(X(p[0]),Y(p[1])):c.moveTo(X(p[0]),Y(p[1])));c.stroke();c.setLineDash([]);}
  line(w?.reference,"#8faf94",[7,5],3);line(w?.trajectory,"#2d8866",[],2.5);
  Object.entries(targets).forEach(([id,p])=>{const done=s?.verified.includes(id),current=s?.point_id===id&&!done;const x=X(p[0]);
    c.strokeStyle=done?"#398966":current?"#6f9e7b":"#cad8c8";c.lineWidth=1.5;c.beginPath();c.moveTo(x,mid-31);c.lineTo(x,mid-57);c.stroke();
    c.fillStyle=done?"#277f57":current?"#eef6ec":"#f6f8f3";c.beginPath();c.roundRect(x-15,mid-82,30,27,6);c.fill();c.stroke();
    c.fillStyle=done?"#fff":"#62836a";c.font='bold 12px "Segoe UI",sans-serif';c.fillText(id,x,mid-64);
    c.font='9px "Microsoft YaHei",sans-serif';c.fillStyle=done?"#45825c":"#9aaa9a";c.fillText(done?"已核验":current?"当前目标":"检查点",x,mid+53);
  });
  const state=w?.observation?.vehicle_state||{x_m:0,y_m:0,yaw_rad:0};
  c.save();c.translate(X(state.x_m),Y(state.y_m));c.rotate(-state.yaw_rad);
  c.fillStyle="#244b3b";[[-12,-12],[-12,9],[9,-12],[9,9]].forEach(p=>c.fillRect(p[0],p[1],8,4));
  c.fillStyle="#277c59";c.beginPath();c.roundRect(-18,-9,39,18,6);c.fill();c.fillStyle="#c1dfc9";c.beginPath();c.roundRect(4,-6,8,12,2);c.fill();c.fillStyle="#e4f1df";c.fillRect(18,-6,2,3);c.fillRect(18,3,2,3);c.restore();
}

async function post(path,body){posting=true;render();try{const response=await fetch(path,{method:"POST",headers:{"Content-Type":"application/json","X-Demo-Token":token},body:JSON.stringify(body)});const data=await response.json();if(!response.ok)throw new Error(errors[data.error]||"请求未完成，请查看当前状态。");text("message","");await refresh(false);}catch(error){text("message",error.message||"本地服务连接失败。");}finally{posting=false;render();}}
async function refresh(schedule=true){try{const response=await fetch("/api/state",{cache:"no-store"});if(!response.ok)throw new Error();const next=await response.json(),signature=JSON.stringify(next),changed=signature!==lastSignature||!connected;snapshot=next;lastSignature=signature;token=snapshot.session_token;connected=true;if(snapshot.backend==="p1"&&!snapshot.p1_available)text("message",errors.P1_SOURCE_REQUIRED);if(changed)render();}catch(_){connected=false;$("start").disabled=true;$("cancel").disabled=true;$("connection").className="connection";text("connection","服务未连接");}finally{if(schedule)setTimeout(refresh,connected&&active(snapshot?.status)?160:650);}}
$("start").addEventListener("click",()=>post("/api/run",{task:$("task").value,scenario:$("scenario").value}));
$("cancel").addEventListener("click",()=>post("/api/cancel",{run_id:snapshot?.run_id}));
$("scenario").addEventListener("change",()=>text("scenario-help",scenarioHelp[$("scenario").value]));
["trace","result","profile"].forEach(kind=>$("download-"+kind).addEventListener("click",()=>{window.location.href="/api/export?kind="+kind;}));
window.addEventListener("resize",draw);draw();refresh();

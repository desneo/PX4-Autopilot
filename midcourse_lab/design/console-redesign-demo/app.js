const $ = (selector) => document.querySelector(selector);
const state = {
  mode: "idle", startedAt: 0, history: 0, target: { model: "xiaomotuo", direction: "east_west", speed: 40, altitude: 100, distance: 2000 },
  camera: { yaw: -0.48, pitch: 0.43, zoom: 1, dragging: false, x: 0, y: 0 },
  planePath: [], targetPath: [], logLines: 0, animation: null, preparationTimer: null,
};

const profiles = {
  xiaomotuo: { name: "小摩托", range: [25, 65], defaultSpeed: 40 },
  xiaobianfu: { name: "小蝙蝠", range: [10, 30], defaultSpeed: 18 },
};

function now() { return new Date().toLocaleTimeString("zh-CN", { hour12: false }); }
function setText(selector, value) { $(selector).textContent = value; }
function toast(message, type = "") { const node = $("#toast"); node.textContent = message; node.className = `toast show ${type}`; window.clearTimeout(toast.timer); toast.timer = window.setTimeout(() => node.className = "toast", 3300); }
function formatDistance(meters) { return meters >= 1000 ? `${(meters / 1000).toFixed(2)} km` : `${Math.round(meters)} m`; }

function addLog(text, kind = "") {
  const terminal = $("#terminal");
  const row = document.createElement("div"); row.className = "terminal-line";
  const escaped = text.replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/>/g, "&gt;");
  const highlighted = escaped.replace(/\[midcourse\]/g, '<span class="algo">[midcourse]</span>').replace(/(AntiUav|Arm|Takeoff|Midcourse|Offboard)/g, '<span class="event">$1</span>');
  row.innerHTML = `<span class="time">${now()}</span> ${highlighted}`;
  terminal.appendChild(row); terminal.scrollTop = terminal.scrollHeight;
  state.logLines += 1; setText("#log-count", `${state.logLines} lines`);
}

function updateProfile() {
  const profile = profiles[state.target.model];
  const speed = $("#target-speed");
  speed.min = profile.range[0]; speed.max = profile.range[1];
  if (state.target.speed < profile.range[0] || state.target.speed > profile.range[1]) state.target.speed = profile.defaultSpeed;
  speed.value = state.target.speed;
  setText("#model-range", `允许巡航速度 ${profile.range[0]}–${profile.range[1]} m/s`);
  setText("#speed-output", `${state.target.speed} m/s`);
  updateTrajectorySummary();
}

function updateTrajectorySummary() {
  const lateralOffset = state.target.direction === "east_west" ? 120 : 180;
  const route = state.target.distance + 500;
  const seconds = Math.ceil(route / state.target.speed);
  setText("#distance-output", `${state.target.distance} m`); setText("#altitude-output", `${state.target.altitude} m`);
  setText("#trajectory-label", `${lateralOffset} m · 避开雷达近距盲区`); setText("#flight-time", `约 ${seconds} 秒`);
}

function setMission(mode, title, detail) {
  state.mode = mode; setText("#mission-title", title); setText("#mission-detail", detail);
  const pill = $("#mission-state"); pill.className = `state-pill ${mode}`;
  pill.textContent = ({ idle: "待命", preparing: "准备中", running: "运行中", stopped: "已终止" })[mode] || mode;
  $("#stop-mission").disabled = !(mode === "preparing" || mode === "running");
  $("#launch-mission").disabled = mode === "preparing" || mode === "running";
  $("#profile-fields").disabled = mode === "preparing" || mode === "running";
}

function updateTimeline(step) {
  [...document.querySelectorAll("#timeline li")].forEach((item, index) => {
    item.classList.remove("active", "done", "pending");
    item.classList.add(index < step ? "done" : index === step ? "active" : "pending");
  });
}

function updateObservers() {
  if (state.mode === "idle" || state.mode === "stopped") { setText("#history-value", "— / 20"); setText("#track-value", "未锁定"); setText("#phase-value", state.mode === "stopped" ? "已终止" : "待命"); return; }
  setText("#history-value", `${Math.min(state.history, 20)} / 20`); setText("#track-value", state.history >= 20 ? "Track #1" : "积累中"); setText("#phase-value", state.mode === "running" ? "中制导闭环" : "准备中");
  setText("#radar-check", state.history ? `2.0 Hz · 有效扫描 ${state.history} 帧` : "等待靶机观测");
}

function launch() {
  state.startedAt = performance.now(); state.history = 0; state.planePath = []; state.targetPath = [];
  $("#terminal").innerHTML = ""; state.logLines = 0; setText("#log-count", "0 lines");
  setMission("preparing", "正在准备中制导", "依次重置场景、启动靶机与雷达、积累 20 帧真实观测。所有等待均会在机载日志中可见。"); updateTimeline(1);
  $("#scene-empty").classList.add("hidden"); addLog("[midcourse-control] 阶段 1/6：正在重置仿真场景");
  window.clearInterval(state.preparationTimer);
  let tick = 0;
  state.preparationTimer = window.setInterval(() => {
    tick += 1;
    if (state.mode !== "preparing") return;
    if (tick === 2) { updateTimeline(2); addLog("[midcourse-control] 阶段 2/6：PX4/Gazebo 稳定期：完成"); addLog(`[midcourse-control] 阶段 3/6：启动靶机 ${profiles[state.target.model].name}，${state.target.speed} m/s，${state.target.altitude} m MSL`); }
    if (tick >= 3 && tick <= 8) { state.history += 4; updateObservers(); addLog(`[midcourse-control] 阶段 4/6：真实雷达历史 ${Math.min(state.history, 20)}/20 帧；机载 VehicleState 已确认`); }
    if (tick === 8) { updateTimeline(3); addLog("[midcourse-control] 阶段 5/6：所有门槛已满足，锁定目标 1，下发前稳定期完成"); }
    if (tick === 10) { window.clearInterval(state.preparationTimer); startRunning(); }
  }, 820);
}

function startRunning() {
  if (state.mode !== "preparing") return;
  setMission("running", "中制导闭环运行中", "已收到 AntiUav ACK；机载行为树执行 Midcourse，算法每秒输出一次输入、状态估计与制导指令。 "); updateTimeline(4); updateObservers();
  addLog("[midcourse-control] 阶段 6/6：AntiUav ACK 成功，已收到机载 TaskState：Midcourse");
  addLog("[info] 行为树结构: currentBehaviorTree=AntiUav tree_structure=顺序执行[Arm → Takeoff → Midcourse]");
  addLog("[info] 中制导初始化完成: trackId=1 history_size=20 estimator_dt_s=0.500 update_dt_s=0.050");
  addLog("[midcourse] IN  new_meas=1 dt=0.050 age=0.12 ts=1793772000000");
  addLog("[midcourse] OUT mode=0 eta=19.73 following=0 term_conf=0");
  toast("演示：任务已进入中制导闭环", "");
}

function stopMission() {
  if (!(state.mode === "preparing" || state.mode === "running")) return;
  window.clearInterval(state.preparationTimer); setMission("stopped", "任务已停止", "停止请求已下发。场景与观测数据保留，便于复盘；可重置实验场景开始下一次试验。"); updateTimeline(0); updateObservers();
  addLog("[midcourse-control] 操作员请求停止任务，正在下发 StopTask"); addLog("[info] 任务中止，行为树已停止"); addLog("[info] 任务结束: taskId=midcourse-lab status=Cancelled detail=操作员停止"); toast("演示：停止任务已完成", "warning");
}

function resetScene() {
  window.clearInterval(state.preparationTimer); state.history = 0; state.startedAt = 0; state.planePath = []; state.targetPath = []; setMission("idle", "等待启动中制导", "场景与目标历史已清空。重新设置靶机参数后，可开始下一次可复现实验。"); updateTimeline(0); updateObservers();
  $("#scene-empty").classList.remove("hidden"); $("#terminal").innerHTML = '<div class="terminal-line dim">实验场景已重置，等待机载进程输出…</div>'; state.logLines = 0; setText("#log-count", "0 lines");
  toast("演示：PX4/Gazebo 场景和目标历史已重置");
}

function animateTime() {
  setText("#clock", now());
  if (state.startedAt && (state.mode === "preparing" || state.mode === "running")) {
    const seconds = Math.floor((performance.now() - state.startedAt) / 1000); setText("#elapsed", `00:${String(seconds).padStart(2, "0")}`);
  }
  if (state.mode === "running" && Math.random() < .018) {
    const range = 1080 - (Math.min((performance.now() - state.startedAt) / 1000, 55) * 12);
    addLog(`[midcourse] OUT v_cmd=(27.30, -${(range / 190).toFixed(2)}, -0.03) a_cmd=(0.11, -0.04, 0.00)`);
  }
  requestAnimationFrame(animateTime);
}

function rotate(point, yaw, pitch) {
  const cy = Math.cos(yaw), sy = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch);
  const x = point.x * cy - point.y * sy; const y = point.x * sy + point.y * cy;
  return { x, y: y * sp + point.z * cp, depth: y * cp - point.z * sp };
}

function drawScene() {
  const canvas = $("#situation-canvas"), rect = canvas.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  if (canvas.width !== Math.floor(rect.width*dpr) || canvas.height !== Math.floor(rect.height*dpr)) { canvas.width = Math.floor(rect.width*dpr); canvas.height = Math.floor(rect.height*dpr); }
  const ctx = canvas.getContext("2d"); ctx.setTransform(dpr,0,0,dpr,0,0); const width=rect.width, height=rect.height;
  const grad=ctx.createRadialGradient(width*.55,height*.37,10,width*.55,height*.52,width*.72); grad.addColorStop(0,"#15374b"); grad.addColorStop(.55,"#0a1c29"); grad.addColorStop(1,"#06111a"); ctx.fillStyle=grad; ctx.fillRect(0,0,width,height);
  const active = state.mode === "preparing" || state.mode === "running";
  const elapsed = active ? (performance.now() - state.startedAt) / 1000 : 0;
  const duration = (state.target.distance + 500) / state.target.speed; const t = Math.min(elapsed / Math.max(duration, 1), 1);
  const lateral = state.target.direction === "east_west" ? 120 : 180;
  const target = { x: state.target.distance - (state.target.distance + 500) * t, y: lateral, z: state.target.altitude };
  const plane = { x: active ? Math.min(760, elapsed * 17) - 150 : -150, y: -70 + (active ? Math.sin(elapsed*.17)*45 : 0), z: active ? 35 + Math.min(70, elapsed*2.2) : 25 };
  if (active && (!state.targetPath.length || Math.hypot(target.x-state.targetPath.at(-1).x,target.y-state.targetPath.at(-1).y)>10)) { state.targetPath.push(target); state.planePath.push(plane); if(state.targetPath.length>220){state.targetPath.shift();state.planePath.shift();} }
  const project = (p) => { const r=rotate(p,state.camera.yaw,state.camera.pitch); const scale=(.18*state.camera.zoom)/(1+Math.max(-.45, r.depth/3600)); return {x:width*.5+r.x*scale,y:height*.56-r.y*scale,depth:r.depth}; };
  const drawPath=(points,color,dash=[])=>{ if(points.length<2)return;ctx.save();ctx.strokeStyle=color;ctx.globalAlpha=.82;ctx.lineWidth=2;ctx.setLineDash(dash);ctx.beginPath();points.map(project).forEach((p,i)=>i?ctx.lineTo(p.x,p.y):ctx.moveTo(p.x,p.y));ctx.stroke();ctx.restore(); };
  for(let g=-2400;g<=2400;g+=300){ drawPath([{x:g,y:-2400,z:0},{x:g,y:2400,z:0}],"rgba(100,163,187,.16)"); drawPath([{x:-2400,y:g,z:0},{x:2400,y:g,z:0}],"rgba(100,163,187,.16)"); }
  drawPath(state.planePath,"#35d3b6"); drawPath(state.targetPath,"#ffb561");
  const pp=project(plane), tp=project(target), origin=project({x:0,y:0,z:0});
  if(active){ctx.save();ctx.strokeStyle="rgba(191,151,255,.7)";ctx.setLineDash([5,5]);ctx.beginPath();ctx.moveTo(pp.x,pp.y);ctx.lineTo(tp.x,tp.y);ctx.stroke();ctx.restore(); const rel=Math.hypot(target.x-plane.x,target.y-plane.y,target.z-plane.z);setText("#relative-range",formatDistance(rel));setText("#scene-range",formatDistance(Math.max(Math.abs(target.x),Math.abs(plane.x))));}
  ctx.save();ctx.strokeStyle="rgba(116,205,241,.5)";ctx.lineWidth=1;ctx.beginPath();ctx.arc(origin.x,origin.y,6,0,Math.PI*2);ctx.stroke();ctx.fillStyle="#8fcdeb";ctx.font="10px ui-monospace";ctx.fillText("RADAR",origin.x+9,origin.y-9);ctx.restore();
  const marker=(p,color,label,shape)=>{ctx.save();ctx.translate(p.x,p.y);ctx.fillStyle=color;ctx.shadowBlur=16;ctx.shadowColor=color;ctx.beginPath();if(shape==="plane"){ctx.moveTo(10,0);ctx.lineTo(-7,-6);ctx.lineTo(-3,0);ctx.lineTo(-7,6);}else{ctx.arc(0,0,6,0,Math.PI*2)}ctx.closePath();ctx.fill();ctx.shadowBlur=0;ctx.fillStyle="#dbeaf1";ctx.font="600 11px Inter";ctx.fillText(label,12,-11);ctx.restore();};
  marker(pp,"#35d3b6","UAV1","plane"); if(active) marker(tp,"#ffb561","TARGET #1","target"); requestAnimationFrame(drawScene);
}

function bindInputs() {
  $("#target-model").addEventListener("change", e => { state.target.model=e.target.value; updateProfile(); });
  $("#target-direction").addEventListener("change", e => { state.target.direction=e.target.value; updateTrajectorySummary(); });
  $("#target-speed").addEventListener("input", e => { state.target.speed=Number(e.target.value); setText("#speed-output", `${state.target.speed} m/s`); updateTrajectorySummary(); });
  $("#target-distance").addEventListener("input", e => { state.target.distance=Number(e.target.value); updateTrajectorySummary(); });
  $("#target-altitude").addEventListener("input", e => { state.target.altitude=Number(e.target.value); setText("#altitude-output", `${state.target.altitude} m`); });
  $("#launch-form").addEventListener("submit", e => { e.preventDefault(); if(state.mode === "idle" || state.mode === "stopped") launch(); });
  $("#stop-mission").addEventListener("click", stopMission); $("#reset-scene").addEventListener("click", resetScene); $("#clear-log").addEventListener("click", () => { $("#terminal").innerHTML=""; state.logLines=0; setText("#log-count","0 lines"); });
  $("#reset-view").addEventListener("click", () => { state.camera.yaw=-.48; state.camera.pitch=.43; state.camera.zoom=1; });
  $("#theme-toggle").addEventListener("click", () => document.body.classList.toggle("high-contrast"));
  const canvas=$("#situation-canvas"); canvas.addEventListener("pointerdown",e=>{state.camera.dragging=true;state.camera.x=e.clientX;state.camera.y=e.clientY;canvas.setPointerCapture(e.pointerId)}); canvas.addEventListener("pointermove",e=>{if(!state.camera.dragging)return;state.camera.yaw+=(e.clientX-state.camera.x)*.008;state.camera.pitch=Math.max(-.05,Math.min(1.15,state.camera.pitch+(e.clientY-state.camera.y)*.006));state.camera.x=e.clientX;state.camera.y=e.clientY;}); canvas.addEventListener("pointerup",()=>state.camera.dragging=false); canvas.addEventListener("wheel",e=>{e.preventDefault();state.camera.zoom=Math.max(.55,Math.min(1.8,state.camera.zoom-e.deltaY*.0008));},{passive:false});
}

bindInputs(); updateProfile(); updateObservers(); animateTime(); drawScene();

const state = {
  lastStatus: null,
  actionBusy: false,
  scene: { yaw: -0.72, pitch: 0.58, zoom: 1, pointer: null },
  logs: { cursor: 0, text: "", hasRead: false, loading: false, renderPending: false },
};

const labels = {
  integration_pending: "等待服务接入",
  configuration_error: "配置错误",
  ready: "就绪",
  preparing: "准备中",
  running: "运行中",
  stopped: "已停止",
  failed: "失败",
  idle: "空闲",
  unprobed: "待探测",
  connected: "已连接",
  disconnected: "已断开",
  unknown: "未知",
};

const componentLabels = {
  runtime: "运行时拓扑",
  simulator: "PX4 / Gazebo",
  zenoh: "Zenoh 地面链路",
  radar: "雷达数据",
  plane: "机载实时状态",
};

const modelLimits = {
  xiaomotuo: { min: 25, max: 65, fallback: 40 },
  xiaobianfu: { min: 10, max: 30, fallback: 20 },
};

const scene = document.getElementById("scene");
const sceneContext = scene.getContext("2d");
const toast = document.getElementById("toast");
let toastTimer = null;

function text(id, value) {
  document.getElementById(id).textContent = value;
}

function label(value) {
  return labels[value] || value || "未知";
}

function numeric(value, fallback = 0) {
  const parsed = Number(value);
  return Number.isFinite(parsed) ? parsed : fallback;
}

function showToast(message, isError = false) {
  window.clearTimeout(toastTimer);
  toast.textContent = message;
  toast.className = "toast" + (isError ? " error" : "");
  toast.hidden = false;
  toastTimer = window.setTimeout(() => { toast.hidden = true; }, 5000);
}

function formatTimestamp(timestamp) {
  if (!timestamp) return "—";
  const parsed = new Date(timestamp);
  return Number.isNaN(parsed.getTime()) ? "—" : parsed.toLocaleTimeString("zh-CN", { hour12: false });
}

function updateClock() {
  text("wall-clock", new Date().toLocaleTimeString("zh-CN", { hour12: false }));
}

function getTargetProfile() {
  return {
    model: document.getElementById("target-model").value,
    direction: document.getElementById("target-direction").value,
    distance_m: numeric(document.getElementById("target-distance").value),
    speed_m_s: numeric(document.getElementById("target-speed").value),
    altitude_msl_m: numeric(document.getElementById("target-altitude").value),
  };
}

function updateProfileOutputs() {
  const profile = getTargetProfile();
  text("target-distance-value", `${profile.distance_m} m`);
  text("target-speed-value", `${profile.speed_m_s} m/s`);
  text("target-altitude-value", `${profile.altitude_msl_m} m`);
}

function updateSpeedLimits() {
  const model = document.getElementById("target-model").value;
  const limits = modelLimits[model] || modelLimits.xiaomotuo;
  const input = document.getElementById("target-speed");
  input.min = String(limits.min);
  input.max = String(limits.max);
  if (numeric(input.value) < limits.min || numeric(input.value) > limits.max) input.value = String(limits.fallback);
  updateProfileOutputs();
}

function applyProfile(profile) {
  if (!profile || typeof profile !== "object") return;
  const model = document.getElementById("target-model");
  const direction = document.getElementById("target-direction");
  if (modelLimits[profile.model]) model.value = profile.model;
  if ([...direction.options].some((option) => option.value === profile.direction)) direction.value = profile.direction;
  updateSpeedLimits();
  const valueMap = [
    ["target-distance", profile.distance_m],
    ["target-speed", profile.speed_m_s],
    ["target-altitude", profile.altitude_msl_m],
  ];
  valueMap.forEach(([id, value]) => {
    const input = document.getElementById(id);
    const valueNumber = numeric(value, NaN);
    if (Number.isFinite(valueNumber)) input.value = String(Math.max(numeric(input.min), Math.min(numeric(input.max), valueNumber)));
  });
  updateProfileOutputs();
}

function updateComponents(components) {
  const entries = Object.entries(components || {});
  const list = document.getElementById("component-list");
  list.replaceChildren();
  const readyCount = entries.filter(([, item]) => item?.ready).length;
  text("component-count", `${readyCount} / ${entries.length}`);
  entries.forEach(([name, item]) => {
    const li = document.createElement("li");
    const dot = document.createElement("span");
    dot.className = "dot" + (item?.ready ? " ready" : "");
    const copy = document.createElement("span");
    const title = document.createElement("strong");
    const detail = document.createElement("small");
    title.textContent = componentLabels[name] || name;
    detail.textContent = item?.detail || "未返回详情";
    copy.append(title, detail);
    li.append(dot, copy);
    list.append(li);
  });
  const readiness = document.getElementById("readiness-dot");
  const taskState = state.lastStatus?.task?.state;
  const allReady = entries.length > 0 && readyCount === entries.length;
  readiness.className = "readiness-dot" + (taskState === "failed" ? " failed" : allReady ? " ready" : "");
  text("readiness-label", taskState === "failed" ? "任务执行失败" : allReady ? "闭环条件已满足" : "等待闭环就绪");
  text("readiness-detail", entries.length ? `${readyCount}/${entries.length} 个观察项已通过` : "控制服务尚未返回组件状态");
}

function pointFromPosition(position) {
  if (!position || !Number.isFinite(Number(position.east_m)) || !Number.isFinite(Number(position.north_m))) return null;
  return { x: numeric(position.east_m), y: numeric(position.up_m), z: numeric(position.north_m) };
}

function sceneEntities(status) {
  const entities = [];
  (status.aircraft || []).forEach((aircraft) => {
    const position = pointFromPosition(aircraft.position);
    if (!position) return;
    entities.push({
      id: aircraft.plane_id,
      kind: "plane",
      label: aircraft.plane_id,
      position,
      trajectory: (aircraft.trajectory || []).map(pointFromPosition).filter(Boolean),
    });
  });
  (status.targets || []).forEach((target) => {
    const position = pointFromPosition(target.position);
    if (!position) return;
    entities.push({
      id: target.track_id,
      kind: "target",
      label: `T-${target.track_id}`,
      position,
      trajectory: (target.trajectory || []).map(pointFromPosition).filter(Boolean),
    });
  });
  return entities;
}

function resizeScene() {
  const bounds = scene.getBoundingClientRect();
  const scale = window.devicePixelRatio || 1;
  const width = Math.max(1, Math.round(bounds.width * scale));
  const height = Math.max(1, Math.round(bounds.height * scale));
  if (scene.width !== width || scene.height !== height) {
    scene.width = width;
    scene.height = height;
  }
  sceneContext.setTransform(scale, 0, 0, scale, 0, 0);
  return { width: bounds.width, height: bounds.height };
}

function sceneCamera(points, size) {
  const all = [...points, { x: 0, y: 0, z: 0 }];
  const axes = ["x", "y", "z"];
  const minimum = {};
  const maximum = {};
  axes.forEach((axis) => {
    minimum[axis] = Math.min(...all.map((point) => point[axis]));
    maximum[axis] = Math.max(...all.map((point) => point[axis]));
  });
  const center = {
    x: (minimum.x + maximum.x) / 2,
    y: (minimum.y + maximum.y) / 2,
    z: (minimum.z + maximum.z) / 2,
  };
  const extent = Math.max(80, maximum.x - minimum.x, maximum.y - minimum.y, maximum.z - minimum.z);
  return {
    center,
    extent,
    distance: (extent * 2.8) / state.scene.zoom,
    focal: Math.max(220, Math.min(size.width, size.height) * 1.15),
    width: size.width,
    height: size.height,
    yaw: state.scene.yaw,
    pitch: state.scene.pitch,
  };
}

function project(point, camera) {
  const dx = point.x - camera.center.x;
  const dy = point.y - camera.center.y;
  const dz = point.z - camera.center.z;
  const cosYaw = Math.cos(camera.yaw);
  const sinYaw = Math.sin(camera.yaw);
  const horizontalX = dx * cosYaw - dz * sinYaw;
  const horizontalZ = dx * sinYaw + dz * cosYaw;
  const cosPitch = Math.cos(camera.pitch);
  const sinPitch = Math.sin(camera.pitch);
  const verticalY = dy * cosPitch - horizontalZ * sinPitch;
  const depth = camera.distance + dy * sinPitch + horizontalZ * cosPitch;
  if (depth <= 1) return null;
  return {
    x: camera.width / 2 + (horizontalX * camera.focal) / depth,
    y: camera.height / 2 - (verticalY * camera.focal) / depth,
    depth,
  };
}

function drawPath(points, camera, color, width = 1.5, dashed = false) {
  let started = false;
  sceneContext.beginPath();
  points.forEach((point) => {
    const screen = project(point, camera);
    if (!screen) return;
    if (!started) {
      sceneContext.moveTo(screen.x, screen.y);
      started = true;
    } else {
      sceneContext.lineTo(screen.x, screen.y);
    }
  });
  if (!started) return;
  sceneContext.strokeStyle = color;
  sceneContext.lineWidth = width;
  sceneContext.setLineDash(dashed ? [5, 5] : []);
  sceneContext.stroke();
  sceneContext.setLineDash([]);
}

function gridStep(extent) {
  const base = 10 ** Math.floor(Math.log10(Math.max(10, extent / 5)));
  const scaled = extent / base;
  if (scaled < 25) return base * 2;
  if (scaled < 55) return base * 5;
  return base * 10;
}

function drawGround(camera) {
  const step = gridStep(camera.extent);
  const span = Math.ceil(camera.extent / step) * step;
  const minimumEast = Math.floor((camera.center.x - span) / step) * step;
  const maximumEast = Math.ceil((camera.center.x + span) / step) * step;
  const minimumNorth = Math.floor((camera.center.z - span) / step) * step;
  const maximumNorth = Math.ceil((camera.center.z + span) / step) * step;
  for (let east = minimumEast; east <= maximumEast; east += step) {
    drawPath([{ x: east, y: 0, z: minimumNorth }, { x: east, y: 0, z: maximumNorth }], camera, "#173c4d", 1);
  }
  for (let north = minimumNorth; north <= maximumNorth; north += step) {
    drawPath([{ x: minimumEast, y: 0, z: north }, { x: maximumEast, y: 0, z: north }], camera, "#173c4d", 1);
  }
  drawPath([{ x: 0, y: 0, z: 0 }, { x: Math.min(maximumEast, span), y: 0, z: 0 }], camera, "#72a9ff", 2);
  drawPath([{ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: Math.min(maximumNorth, span) }], camera, "#83d6be", 2);
  drawPath([{ x: 0, y: 0, z: 0 }, { x: 0, y: Math.max(30, span * .35), z: 0 }], camera, "#c49bff", 2);
}

function drawEntity(entity, camera) {
  const ground = { x: entity.position.x, y: 0, z: entity.position.z };
  const color = entity.kind === "plane" ? "rgba(53,212,180,.48)" : "rgba(241,182,92,.44)";
  drawPath([ground, entity.position], camera, color, 1, true);
  const screen = project(entity.position, camera);
  if (!screen) return;
  const radius = entity.kind === "plane" ? 8 : 6;
  sceneContext.save();
  sceneContext.translate(screen.x, screen.y);
  sceneContext.fillStyle = entity.kind === "plane" ? "#35d4b4" : "#f1b65c";
  sceneContext.strokeStyle = entity.kind === "plane" ? "#d7fff5" : "#fff0d0";
  sceneContext.lineWidth = 1.5;
  if (entity.kind === "plane") {
    sceneContext.beginPath();
    sceneContext.moveTo(0, -radius - 2);
    sceneContext.lineTo(radius, radius);
    sceneContext.lineTo(0, radius - 2);
    sceneContext.lineTo(-radius, radius);
    sceneContext.closePath();
  } else {
    sceneContext.beginPath();
    sceneContext.arc(0, 0, radius, 0, Math.PI * 2);
  }
  sceneContext.fill();
  sceneContext.stroke();
  sceneContext.restore();
  sceneContext.fillStyle = "#e6f1f4";
  sceneContext.font = "12px Inter, Noto Sans SC, sans-serif";
  sceneContext.fillText(`${entity.label}  ${entity.position.y.toFixed(0)} m`, screen.x + 10, screen.y - 10);
}

function updateRelativeRange(plane, target) {
  if (!plane || !target) {
    text("relative-range", "相对距离 —");
    return;
  }
  const dx = plane.position.x - target.position.x;
  const dy = plane.position.y - target.position.y;
  const dz = plane.position.z - target.position.z;
  text("relative-range", `相对距离 ${Math.hypot(dx, dy, dz).toFixed(0)} m`);
}

function renderScene() {
  const size = resizeScene();
  sceneContext.clearRect(0, 0, size.width, size.height);
  const gradient = sceneContext.createLinearGradient(0, 0, 0, size.height);
  gradient.addColorStop(0, "#102b3b");
  gradient.addColorStop(1, "#07121b");
  sceneContext.fillStyle = gradient;
  sceneContext.fillRect(0, 0, size.width, size.height);
  const entities = sceneEntities(state.lastStatus || {});
  document.getElementById("scene-empty").hidden = entities.length > 0;
  if (!entities.length) {
    text("scene-range", "范围 —");
    text("relative-range", "相对距离 —");
    return;
  }
  const allPoints = entities.flatMap((entity) => [...entity.trajectory, entity.position]);
  const camera = sceneCamera(allPoints, size);
  drawGround(camera);
  entities.forEach((entity) => drawPath(entity.trajectory, camera, entity.kind === "plane" ? "#35d4b4" : "#f1b65c", 2));
  const plane = entities.find((entity) => entity.kind === "plane");
  const selectedTrack = state.lastStatus?.task?.track_id;
  const target = entities.find((entity) => entity.kind === "target" && String(entity.id) === String(selectedTrack))
    || entities.find((entity) => entity.kind === "target");
  if (plane && target) drawPath([plane.position, target.position], camera, "#c49bff", 1.5, true);
  entities
    .map((entity) => ({ entity, depth: project(entity.position, camera)?.depth || 0 }))
    .sort((first, second) => second.depth - first.depth)
    .forEach(({ entity }) => drawEntity(entity, camera));
  text("scene-range", `态势范围约 ${Math.round(camera.extent * 2)} m`);
  updateRelativeRange(plane, target);
}

function timelineStage(status) {
  const task = status.task || {};
  if (task.state === "running") return 4;
  if (task.state !== "preparing") return 0;
  const matched = String(task.detail || "").match(/阶段\s*([1-6])\s*\/\s*6/);
  const phase = matched ? numeric(matched[1]) : 1;
  if (phase <= 1) return 1;
  if (phase <= 4) return 2;
  return 3;
}

function updateTimeline(status) {
  const stage = timelineStage(status);
  document.querySelectorAll("#timeline li").forEach((item) => {
    const itemStage = numeric(item.dataset.stage);
    item.classList.toggle("complete", stage > itemStage);
    item.classList.toggle("active", stage === itemStage);
  });
  const result = document.getElementById("timeline-result");
  const task = status.task || {};
  result.textContent = task.detail || "等待启动任务";
  result.classList.toggle("failed", task.state === "failed");
}

function updateActionAvailability(status) {
  const actions = status.actions || {};
  const taskState = status.task?.state;
  const taskActive = taskState === "preparing" || taskState === "running";
  const start = document.getElementById("launch-mission");
  const stop = document.getElementById("stop-mission");
  const reset = document.getElementById("reset-scene");
  start.disabled = state.actionBusy || !actions.start_midcourse || taskActive;
  stop.disabled = state.actionBusy || !actions.stop_task || !taskActive;
  reset.disabled = state.actionBusy || !actions.reset_scenario || taskActive;
  document.querySelectorAll("#launch-form input, #launch-form select").forEach((input) => {
    input.disabled = state.actionBusy || taskActive;
  });
}

function update(status) {
  state.lastStatus = status;
  const task = status.task || {};
  const missionState = document.getElementById("mission-state");
  missionState.textContent = label(task.state);
  missionState.className = "state-pill" + (["idle", "ready", "stopped"].includes(task.state) ? " idle" : task.state === "failed" ? " failed" : "");
  text("mission-detail", task.detail || "—");
  text("phase", label(status.phase));
  text("target-history", `${task.received_history_frames ?? 0} / ${task.required_history_frames ?? "—"} 帧`);
  text("radar-scans", `${status.radar?.valid_scans ?? 0} 有效扫描`);
  updateComponents(status.components);
  updateTimeline(status);
  updateActionAvailability(status);
  if (["preparing", "running"].includes(task.state)) applyProfile(task.target_profile || status.target_profile);
  renderScene();
}

function hasLogSelection(log) {
  const selection = window.getSelection();
  if (!selection || selection.isCollapsed || selection.rangeCount === 0) return false;
  return log.contains(selection.anchorNode) && log.contains(selection.focusNode);
}

function renderLog(log, followTail) {
  const nextText = state.logs.text || "等待机载程序输出…";
  if (log.textContent !== nextText) log.textContent = nextText;
  if (followTail) log.scrollTop = log.scrollHeight;
  state.logs.renderPending = false;
}

function appendLog(payload) {
  const log = document.getElementById("plane-log");
  const wasAtBottom = log.scrollHeight - log.scrollTop - log.clientHeight < 28;
  if (payload.truncated && state.logs.hasRead) state.logs.text = "";
  if (payload.truncated) state.logs.text += "… 日志已截断到当前可读尾部 …\n";
  state.logs.text += payload.text || "";
  if (state.logs.text.length > 180000) state.logs.text = state.logs.text.slice(-160000);
  const changed = Boolean(payload.truncated || payload.text || state.logs.renderPending);
  if (changed && hasLogSelection(log)) {
    state.logs.renderPending = true;
  } else if (changed) {
    renderLog(log, wasAtBottom || !state.logs.hasRead);
  }
  state.logs.hasRead = true;
}

async function writeClipboard(value) {
  if (navigator.clipboard && window.isSecureContext) {
    try {
      await navigator.clipboard.writeText(value);
      return;
    } catch (_error) {
      // 局域网 HTTP 页面通常不能使用 Clipboard API，继续使用兼容回退。
    }
  }
  const helper = document.createElement("textarea");
  helper.value = value;
  helper.setAttribute("readonly", "");
  helper.style.position = "fixed";
  helper.style.left = "-9999px";
  document.body.appendChild(helper);
  helper.select();
  const copied = document.execCommand("copy");
  helper.remove();
  if (!copied) throw new Error("浏览器拒绝访问剪贴板");
}

async function copyPlaneLog() {
  if (!state.logs.text) {
    showToast("当前还没有可复制的机载日志", true);
    return;
  }
  try {
    await writeClipboard(state.logs.text);
    showToast("已复制当前机载日志");
  } catch (error) {
    showToast(`复制失败：${error.message || "请直接拖选日志后按 Ctrl+C"}`, true);
  }
}

async function refreshLogs() {
  if (state.logs.loading) return;
  state.logs.loading = true;
  try {
    const response = await fetch(`/api/v1/logs/plane?cursor=${state.logs.cursor}&limit=65536`, { cache: "no-store" });
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    const payload = await response.json();
    state.logs.cursor = payload.cursor || 0;
    appendLog(payload);
    const stateLabel = document.getElementById("log-state");
    stateLabel.className = "stream-state" + (payload.available ? " online" : "");
    stateLabel.innerHTML = `<i></i>${payload.available ? "实时跟随" : "等待日志文件"}`;
  } catch (_error) {
    const stateLabel = document.getElementById("log-state");
    stateLabel.className = "stream-state";
    stateLabel.innerHTML = "<i></i>日志暂不可读";
  } finally {
    state.logs.loading = false;
  }
}

async function refresh() {
  const connection = document.getElementById("connection");
  try {
    const response = await fetch("/api/v1/status", { cache: "no-store" });
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    update(await response.json());
    connection.innerHTML = "<i></i>控制服务已连接";
    connection.className = "connection online";
  } catch (_error) {
    connection.innerHTML = "<i></i>控制服务未连接";
    connection.className = "connection offline";
  }
  refreshLogs();
}

async function readPayload(response) {
  const contentType = response.headers.get("content-type") || "";
  if (contentType.includes("application/json")) return response.json().catch(() => ({}));
  return response.text().then((body) => ({ detail: body })).catch(() => ({}));
}

async function invokeAction(name, payload) {
  if (state.actionBusy) return;
  state.actionBusy = true;
  if (state.lastStatus) updateActionAvailability(state.lastStatus);
  try {
    const options = { method: "POST" };
    if (payload) {
      options.headers = { "Content-Type": "application/json" };
      options.body = JSON.stringify(payload);
    }
    const response = await fetch(`/api/v1/actions/${name}`, options);
    const result = await readPayload(response);
    if (!response.ok) throw new Error(result.error || result.detail || `HTTP ${response.status}`);
    showToast(result.detail || "操作已受理");
  } catch (error) {
    showToast(`操作未执行：${error.message || "控制服务不可用"}`, true);
  } finally {
    state.actionBusy = false;
    await refresh();
  }
}

document.getElementById("launch-form").addEventListener("submit", (event) => {
  event.preventDefault();
  invokeAction("start_midcourse", { target_profile: getTargetProfile() });
});
document.getElementById("stop-mission").addEventListener("click", () => invokeAction("stop_task"));
document.getElementById("reset-scene").addEventListener("click", () => invokeAction("reset_scenario"));
document.getElementById("copy-plane-log").addEventListener("click", copyPlaneLog);
document.getElementById("target-model").addEventListener("change", updateSpeedLimits);
document.querySelectorAll("#launch-form input").forEach((input) => input.addEventListener("input", updateProfileOutputs));

scene.addEventListener("pointerdown", (event) => {
  state.scene.pointer = { x: event.clientX, y: event.clientY };
  scene.setPointerCapture(event.pointerId);
});
scene.addEventListener("pointermove", (event) => {
  if (!state.scene.pointer) return;
  state.scene.yaw += (event.clientX - state.scene.pointer.x) * .008;
  state.scene.pitch = Math.max(-1.2, Math.min(1.2, state.scene.pitch + (event.clientY - state.scene.pointer.y) * .008));
  state.scene.pointer = { x: event.clientX, y: event.clientY };
  renderScene();
});
function clearScenePointer(event) {
  state.scene.pointer = null;
  if (scene.hasPointerCapture(event.pointerId)) scene.releasePointerCapture(event.pointerId);
}
scene.addEventListener("pointerup", clearScenePointer);
scene.addEventListener("pointercancel", clearScenePointer);
scene.addEventListener("wheel", (event) => {
  event.preventDefault();
  state.scene.zoom = Math.max(.5, Math.min(3.2, state.scene.zoom * (event.deltaY > 0 ? .9 : 1.1)));
  renderScene();
}, { passive: false });
document.getElementById("scene-reset").addEventListener("click", () => {
  state.scene.yaw = -.72;
  state.scene.pitch = .58;
  state.scene.zoom = 1;
  renderScene();
});
window.addEventListener("resize", renderScene);

updateSpeedLimits();
updateClock();
window.setInterval(updateClock, 1000);
refresh();
window.setInterval(refresh, 1000);

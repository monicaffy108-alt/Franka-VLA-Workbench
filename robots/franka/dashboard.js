// Copyright 2026 The RPent Authors. Apache-2.0.
// Extend the shared Dashboard; its session, transcript and tool timeline stay owned by RPent.
import { mountWorkbench } from "/static/workbench.js";

const chinese = document.documentElement.lang === "zh-cn";
const transcriptTitle = document.querySelector('[data-i18n="reasoning"]');
if (transcriptTitle) transcriptTitle.textContent = chinese ? "模型输出与工具调用" : "Model output & tool calls";
const roles = {
  external: { label: chinese ? "固定外部相机" : "Fixed external camera", alt: chinese ? "固定外部相机实时画面" : "Live fixed external camera" },
  wrist: { label: chinese ? "腕部相机" : "Wrist camera", alt: chinese ? "腕部相机实时画面" : "Live wrist camera" },
};
const cameraButtons = Object.entries(roles).map(([role, copy]) => `
  <button class="franka-camera ${role}-camera" type="button" aria-pressed="${role === "external"}">
    <span class="franka-camera-label"><span>${copy.label}</span><span class="franka-camera-dot" aria-hidden="true"></span></span>
    <span class="franka-camera-picture"><img alt="${copy.alt}" hidden><span class="franka-camera-empty">${chinese ? "暂无画面" : "No frame"}</span></span>
  </button>`).join("");
const panel = document.createElement("section");
panel.className = "franka-live";
panel.innerHTML = `
<style>
.franka-camera-viewer { overflow: hidden; }
.franka-camera-toolbar { position:absolute; inset:0 0 auto; height:40px; display:flex; align-items:center; justify-content:space-between; gap:8px; padding:5px 10px; background:var(--panel); border-bottom:1px solid var(--border); z-index:3; font-size:12px; font-weight:650; }
.franka-camera-toolbar button { width:31px; height:27px; padding:0; border:1px solid var(--border); border-radius:7px; background:var(--panel2); color:var(--fg); cursor:pointer; font:inherit; font-size:18px; line-height:1; }
.franka-camera-page { position:absolute; inset:40px 0 0; min-height:0; }
.franka-camera-page[hidden] { display:none; }
#franka-camera-snapshots { background:#121417; }
.franka-cameras { display:grid; grid-template-columns:minmax(0,1fr) minmax(86px,.34fr); gap:7px; }
.franka-camera-page .franka-cameras { height:calc(100% - 25px); padding:7px 9px 4px; }
.franka-camera { grid-column:2; grid-row:1; align-self:start; display:flex; flex-direction:column; gap:5px; min-width:0; min-height:0; padding:4px; border:1px solid var(--border); border-radius:8px; background:var(--panel2); color:var(--fg); text-align:start; cursor:pointer; }
.franka-camera:hover { border-color:#a5adb8; }
.franka-camera[aria-pressed="true"] { grid-column:1; align-self:stretch; background:var(--panel); }
.franka-camera-label { display:flex; align-items:center; justify-content:space-between; gap:3px; padding-inline:2px; font-size:11px; line-height:1.3; }
.franka-camera-dot { width:5px; height:5px; border-radius:50%; flex:none; background:#8c9099; }
.franka-camera[data-feed="online"] .franka-camera-dot { background:#37795a; }
.franka-camera[data-feed="unavailable"] .franka-camera-dot { background:#a96835; }
.franka-camera-picture { position:relative; width:100%; aspect-ratio:4 / 3; border-radius:5px; overflow:hidden; background:#101215; }
.franka-camera[aria-pressed="true"] .franka-camera-picture { flex:1; min-height:0; aspect-ratio:auto; }
.franka-camera-picture img { position:absolute; inset:0; width:100%; height:100%; object-fit:contain; }
.franka-camera-picture img[hidden], .franka-camera-picture img:not([hidden]) + .franka-camera-empty { display:none; }
.franka-camera-empty { display:grid; height:100%; place-items:center; color:#d1d3d8; font-size:10px; text-align:center; }
.franka-camera-page .camera-status { margin:0 10px; color:var(--muted); font-size:10px; white-space:nowrap; overflow:hidden; text-overflow:ellipsis; }
.franka-live { flex:0 0 auto; padding:10px 11px; border:1px solid var(--border); border-radius:11px; background:var(--panel); color:var(--fg); }
.franka-control-heading { display:flex; flex-wrap:wrap; align-items:center; justify-content:space-between; gap:4px 7px; margin-bottom:7px; }
.franka-live h2 { margin:0; font-size:14px; }
.franka-live .control-status { margin:0; padding:3px 6px; border-radius:7px; background:var(--panel2); color:var(--muted); font-size:10px; }
.franka-live .control-status:empty { display:none; }
.franka-live[data-motion="enabled"] .control-status { background:#fff1e5; color:#8e4919; }
.franka-control-actions { display:flex; flex-wrap:wrap; gap:5px; }
.franka-control-actions button { padding:5px 8px; border:1px solid var(--border); border-radius:7px; background:var(--panel2); color:var(--fg); font:inherit; font-size:11px; font-weight:630; cursor:pointer; }
.franka-control-actions button:hover:not(:disabled) { border-color:#a3a5ad; }
.franka-control-actions button:disabled { cursor:not-allowed; opacity:.56; }
.franka-live .stop { border-color:#b52b30; background:#b52b30; color:white; }
.franka-live .stop:hover:not(:disabled) { background:#982528; }
.franka-live p:not(.control-status) { margin:6px 0 0; color:var(--muted); font-size:10px; }
.franka-live output { display:block; margin-top:5px; white-space:pre-wrap; overflow-wrap:anywhere; font-size:11px; }
.franka-live output:empty { display:none; }
</style>
<div class="franka-control-heading"><h2>${chinese ? "Franka · 操作" : "Franka · Controls"}</h2><p class="control-status" role="status"></p></div>
<div class="franka-cameras">${cameraButtons}</div>
<p class="camera-status" role="status"></p>
<div class="franka-control-actions"><button class="arm" type="button">${chinese ? "启用动作" : "Enable motion"}</button>
<button class="stop" type="button">${chinese ? "停止控制并禁用动作" : "Stop & disarm"}</button>
<button class="reconnect" type="button">${chinese ? "重新连接 Franka" : "Reconnect Franka"}</button>
<button class="home" type="button">${chinese ? "回到初始位置" : "Return home"}</button></div>
<p>${chinese ? "任务结束后保持动作启用；离开前请点击「停止控制并禁用动作」。软件停止不是硬件急停。" : "Motion stays enabled after tasks finish. Use Stop & disarm before leaving. Software stop is not a hardware E-stop."}</p>
<output role="status"></output>`;
const target = document.querySelector(".col.right") || document.querySelector("main");
const frame = target.querySelector(".framewrap");
const lowerPanel = target.querySelector(":scope > .col");
(lowerPanel || target).prepend(panel);
const images = {
  external: panel.querySelector(".external-camera img"),
  wrist: panel.querySelector(".wrist-camera img"),
};
const views = Array.from(panel.querySelectorAll(".franka-camera"));
for (const view of views) {
  view.addEventListener("click", () => {
    for (const item of views) item.setAttribute("aria-pressed", String(item === view));
  });
}
const cameraStatus = panel.querySelector(".camera-status");
let showingLive = true;
if (frame) {
  frame.classList.add("franka-camera-viewer");
  const snapshots = document.createElement("div");
  snapshots.className = "franka-camera-page";
  snapshots.id = "franka-camera-snapshots";
  snapshots.setAttribute("aria-label", chinese ? "截取的相机图片" : "Captured camera images");
  snapshots.append(...frame.childNodes);
  const live = document.createElement("div");
  live.className = "franka-camera-page";
  live.id = "franka-camera-live";
  live.setAttribute("aria-label", chinese ? "实时相机" : "Live cameras");
  live.append(panel.querySelector(".franka-cameras"), cameraStatus);
  const toolbar = document.createElement("div");
  toolbar.className = "franka-camera-toolbar";
  toolbar.innerHTML = `<button type="button" class="camera-prev" aria-label="${chinese ? "上一相机页面" : "Previous camera page"}" aria-controls="franka-camera-live franka-camera-snapshots">&#8249;</button><span role="status" aria-live="polite"></span><button type="button" class="camera-next" aria-label="${chinese ? "下一相机页面" : "Next camera page"}" aria-controls="franka-camera-live franka-camera-snapshots">&#8250;</button>`;
  frame.append(toolbar, live, snapshots);
  function showCameraPage(liveSelected) {
    showingLive = liveSelected;
    live.hidden = !showingLive;
    snapshots.hidden = showingLive;
    toolbar.querySelector("span").textContent = showingLive
      ? (chinese ? "实时相机 · 1 / 2" : "Live cameras · 1 / 2")
      : (chinese ? "相机截图 / 回放 · 2 / 2" : "Captured images / playback · 2 / 2");
    if (showingLive) snapshots.querySelectorAll("video").forEach(video => video.pause());
  }
  toolbar.querySelectorAll("button").forEach(button => {
    button.addEventListener("click", () => showCameraPage(!showingLive));
  });
  toolbar.addEventListener("keydown", event => {
    if (event.key !== "ArrowLeft" && event.key !== "ArrowRight") return;
    event.preventDefault();
    showCameraPage(!showingLive);
  });
  frame.addEventListener("dashboard:show-capture", () => showCameraPage(false));
  snapshots.querySelectorAll("video").forEach(video => {
    video.addEventListener("play", () => { if (showingLive) video.pause(); });
  });
  showCameraPage(true);
}
mountWorkbench({
  robot: "Franka",
  title: chinese ? "Franka 控制台" : "Franka workspace",
  subtitle: chinese ? "概览 · 真机工作站" : "Overview · Hardware workcell",
  language: document.documentElement.lang,
  entries: [
    { label: chinese ? "概览" : "Overview", icon: "home" },
    { label: chinese ? "相机视角" : "Cameras", icon: "camera", search: "固定外部相机 腕部相机 camera kinect d405", target: frame },
    { label: chinese ? "模型记录" : "Agent activity", icon: "transcript", search: "工具 推理 transcript", target: document.getElementById("transcript") },
    { label: chinese ? "任务输入" : "Task input", icon: "task", search: "消息 提交 task message", target: document.getElementById("chatInput"), operation: true },
    { label: chinese ? "真机操作" : "Robot controls", icon: "shield", search: "franka 启用 停止 control", target: panel, operation: true },
    { label: chinese ? "动作时间线" : "Action timeline", icon: "timeline", search: "记录 原语 timeline", target: document.getElementById("timeline"), operation: true },
  ],
});
const controlStatus = panel.querySelector(".control-status");
const feedback = panel.querySelector("output");
let closed = false;
let homing = false;
async function json(url, options = {}) {
  const response = await fetch(url, options);
  const data = await response.json();
  if (!response.ok) throw new Error(data.error || response.statusText);
  return data;
}
async function cameraLoop() {
  if (closed) return;
  if (!showingLive) { setTimeout(cameraLoop, 250); return; }
  const messages = [];
  for (const role of ["external", "wrist"]) {
    const img = images[role];
    try {
      const response = await fetch(`/api/franka/live.png?role=${role}&t=${Date.now()}`, {cache: "no-store"});
      if (!response.ok) {
        const detail = await response.json().catch(() => ({}));
        throw new Error(detail.error || (chinese ? "相机不可用" : "Camera unavailable"));
      }
      const blob = await response.blob();
      const url = URL.createObjectURL(blob);
      const old = img.src;
      img.src = url; img.hidden = false;
      img.closest(".franka-camera").dataset.feed = "online";
      if (old.startsWith("blob:")) URL.revokeObjectURL(old);
      messages.push(`${role}: ${chinese ? "正常" : "ok"}`);
    } catch (error) {
      img.hidden = true;
      img.closest(".franka-camera").dataset.feed = "unavailable";
      messages.push(`${role}: ${error.message}`);
    }
  }
  cameraStatus.textContent = `${chinese ? "相机" : "Cameras"} · ${messages.join(" · ")} · ${new Date().toLocaleTimeString()}`;
  if (!closed) setTimeout(cameraLoop, 250);
}
async function statusLoop() {
  try {
    const state = await json("/api/franka/status");
    panel.querySelector(".arm").disabled = state.busy || state.motion_enabled;
    panel.querySelector(".home").disabled = homing || state.busy || !state.motion_enabled;
    panel.dataset.motion = state.motion_enabled ? "enabled" : "disabled";
    controlStatus.textContent = chinese
      ? `阻抗后端 · ${state.busy ? "执行中" : "空闲"} · 动作${state.motion_enabled ? "已启用" : "已禁用"}`
      : `Impedance · ${state.busy ? "busy" : "idle"} · ${state.motion_enabled ? "armed" : "disarmed"}`;
  } catch (error) { controlStatus.textContent = error.message; panel.dataset.motion = "unknown"; panel.querySelector(".arm").disabled = true; }
  if (!closed) setTimeout(statusLoop, 1000);
}
async function control(enabled) {
  try {
    await json("/api/franka/control", {method:"POST", headers:{"Content-Type":"application/json", "X-RPent-Operator":"1"}, body:JSON.stringify({enabled})});
    feedback.textContent = chinese ? (enabled ? "动作已启用" : "已请求停止并禁用动作") : (enabled ? "Motion enabled" : "Stop requested; disarmed");
  } catch (error) { feedback.textContent = error.message; }
}
async function home() {
  if (homing) return;
  const warning = chinese
    ? "机械臂将移动到 RoboLab 初始关节姿态。\n\n请确认工作空间净空、机器人无故障、FCI 已启用，并保持急停可用。"
    : "Franka will move to the RoboLab home joint pose.\n\nConfirm the workspace is clear, the robot is healthy, FCI is enabled, and the E-stop remains available.";
  if (!window.confirm(warning)) return;
  const button = panel.querySelector(".home");
  button.disabled = true;
  homing = true;
  feedback.textContent = chinese ? "正在回到初始位置…" : "Returning to the home pose…";
  try {
    const result = await json("/api/franka/home", {method:"POST", headers:{"Content-Type":"application/json", "X-RPent-Operator":"1"}, body:JSON.stringify({confirmed:true})});
    const errorDeg = Number(result.max_joint_error_rad || 0) * 180 / Math.PI;
    feedback.textContent = chinese
      ? `已到达初始位置；最大关节误差 ${errorDeg.toFixed(2)}°`
      : `Home reached; maximum joint error ${errorDeg.toFixed(2)}°`;
  } catch (error) {
    feedback.textContent = `${chinese ? "回位失败" : "Homing failed"}: ${error.message}`;
  } finally {
    homing = false;
    button.disabled = false;
  }
}
async function reconnect() {
  const button = panel.querySelector(".reconnect");
  button.disabled = true;
  feedback.textContent = chinese ? "正在停止并重新连接 Franka；连接恢复后将恢复原运动状态…" : "Stopping and reconnecting Franka; the previous motion state will be restored…";
  try {
    const result = await json("/api/franka/reconnect", {method:"POST", headers:{"X-RPent-Operator":"1"}});
    feedback.textContent = chinese
      ? `Franka 已重新连接；动作${result.motion_enabled ? "已恢复启用" : "保持禁用"}`
      : `Franka reconnected; motion is ${result.motion_enabled ? "enabled" : "disabled"}`;
  } catch (error) {
    feedback.textContent = `${chinese ? "重新连接失败" : "Reconnect failed"}: ${error.message}`;
  } finally {
    button.disabled = false;
  }
}
panel.querySelector(".arm").addEventListener("click", () => control(true));
panel.querySelector(".stop").addEventListener("click", () => control(false));
panel.querySelector(".reconnect").addEventListener("click", reconnect);
panel.querySelector(".home").addEventListener("click", home);
window.addEventListener("pagehide", () => { closed = true; });
cameraLoop(); statusLoop();

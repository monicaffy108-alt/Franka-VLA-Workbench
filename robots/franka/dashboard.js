// Copyright 2026 The RPent Authors. Apache-2.0.
// Extend the shared Dashboard; its session, transcript and tool timeline stay owned by RPent.
const chinese = document.documentElement.lang === "zh-cn";
const transcriptTitle = document.querySelector('[data-i18n="reasoning"]');
if (transcriptTitle) transcriptTitle.textContent = chinese ? "模型输出与工具调用" : "Model output & tool calls";
const panel = document.createElement("section");
panel.className = "franka-live";
panel.innerHTML = `
<style>
.franka-live{padding:12px;border:1px solid #394253;border-radius:10px;margin:8px;background:#161c26;color:#eef2f8}
.franka-live h2{font-size:15px;margin:0 0 8px}.franka-cameras{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px}.franka-camera{min-width:0}.franka-camera label{display:block;font-size:12px;margin:0 0 4px;color:#b9c5d8}.franka-live img{width:100%;height:24vh;object-fit:contain;background:#080b10;border-radius:6px}
.franka-live form{display:flex;gap:8px;margin-top:10px}.franka-live textarea{flex:1;min-width:0;padding:8px;color:inherit;background:#202938;border:1px solid #45516a;border-radius:5px}
.franka-live button{padding:8px;border-radius:5px;cursor:pointer}.franka-live button:disabled{cursor:wait;opacity:.55}.franka-live .stop{background:#b83239;color:white;border:0}.franka-live .reconnect{background:#2a6f97;color:white;border:0}.franka-live p{font-size:12px;margin:8px 0}.franka-live output{display:block;white-space:pre-wrap;font-size:12px}
</style>
<h2>${chinese ? "Franka · 实时相机与操作" : "Franka · Live camera & controls"}</h2>
<div class="franka-cameras">
  <div class="franka-camera external-camera"><label>${chinese ? "固定外部相机（DROID 主视角）" : "Fixed external camera (DROID main view)"}</label><img alt="${chinese ? "固定外部相机实时画面" : "Live fixed external camera"}" /></div>
  <div class="franka-camera wrist-camera"><label>${chinese ? "腕部相机" : "Wrist camera"}</label><img alt="${chinese ? "腕部相机实时画面" : "Live wrist camera"}" /></div>
</div>
<p class="camera-status" role="status"></p>
<p class="control-status" role="status"></p>
<div><button class="arm" type="button">${chinese ? "启用动作" : "Enable motion"}</button>
<button class="stop" type="button">${chinese ? "停止控制并禁用动作" : "Stop & disarm"}</button>
<button class="reconnect" type="button">${chinese ? "重新连接 Franka" : "Reconnect Franka"}</button></div>
<p>${chinese ? "软件停止不是硬件急停；本机操作员负责启用和停止动作。" : "Software stop is not a hardware E-stop; the local operator controls motion enable and stop."}</p>
<form><textarea rows="2" required maxlength="4000" aria-label="${chinese ? "操作指令" : "Instruction"}" placeholder="${chinese ? "例如：观察当前棋盘，描述位置，先不要移动" : "Observe the board and describe its position; do not move"}"></textarea>
<button type="submit">${chinese ? "开始新指令" : "Start instruction"}</button></form>
<p>${chinese ? "指令进入原 RPent 任务会话；左侧显示模型输出、工具调用与结果。需要补充指令时使用原消息输入框。" : "Instructions use the RPent task session. The transcript shows model output, tool calls and results; use the original composer for follow-ups."}</p>
<output role="status"></output>`;
const target = document.querySelector(".col.right") || document.querySelector("main");
target.prepend(panel);
const images = {
  external: panel.querySelector(".external-camera img"),
  wrist: panel.querySelector(".wrist-camera img"),
};
const cameraStatus = panel.querySelector(".camera-status");
const controlStatus = panel.querySelector(".control-status");
const feedback = panel.querySelector("output");
let closed = false;
async function json(url, options = {}) {
  const response = await fetch(url, options);
  const data = await response.json();
  if (!response.ok) throw new Error(data.error || response.statusText);
  return data;
}
async function cameraLoop() {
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
      if (old.startsWith("blob:")) URL.revokeObjectURL(old);
      messages.push(`${role}: ${chinese ? "正常" : "ok"}`);
    } catch (error) {
      img.hidden = true;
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
    controlStatus.textContent = chinese
      ? `阻抗后端 · ${state.busy ? "执行中" : "空闲"} · 动作${state.motion_enabled ? "已启用" : "已禁用"}`
      : `Impedance · ${state.busy ? "busy" : "idle"} · ${state.motion_enabled ? "armed" : "disarmed"}`;
  } catch (error) { controlStatus.textContent = error.message; panel.querySelector(".arm").disabled = true; }
  if (!closed) setTimeout(statusLoop, 1000);
}
async function control(enabled) {
  try {
    await json("/api/franka/control", {method:"POST", headers:{"Content-Type":"application/json", "X-RPent-Operator":"1"}, body:JSON.stringify({enabled})});
    feedback.textContent = chinese ? (enabled ? "动作已启用" : "已请求停止并禁用动作") : (enabled ? "Motion enabled" : "Stop requested; disarmed");
  } catch (error) { feedback.textContent = error.message; }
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
panel.querySelector("form").addEventListener("submit", async event => {
  event.preventDefault();
  const input = panel.querySelector("textarea");
  const text = input.value.trim();
  if (!text) return;
  try {
    await json("/api/session/messages", {method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify({text:`/rpent-task 0 ${text}`})});
    feedback.textContent = chinese ? "指令已提交" : "Instruction submitted";
    input.value = "";
  } catch (error) { feedback.textContent = error.message; }
});
window.addEventListener("pagehide", () => { closed = true; });
cameraLoop(); statusLoop();

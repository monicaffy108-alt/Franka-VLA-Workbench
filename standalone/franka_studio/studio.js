const $ = (id) => document.getElementById(id);
const clock = new Intl.DateTimeFormat("zh-CN", {
  hour: "2-digit", minute: "2-digit", second: "2-digit", hourCycle: "h23",
});
const localStudio = ["127.0.0.1", "localhost"].includes(location.hostname) && location.pathname === "/";
const demo = !localStudio || new URLSearchParams(location.search).get("demo") === "1";
const feeds = {
  external: { name: "固定外部相机", title: "外部视角", description: "看清机械臂和整个工作区。", number: "01", online: null, url: demo ? "./media/demo-bench.webp" : null, received: null },
  wrist: { name: "腕部相机", title: "腕部视角", description: "从夹爪附近观察目标和操作细节。", number: "02", online: null, url: demo ? "./media/demo-wrist.webp" : null, received: null },
};
const searchItems = [
  { label: "固定外部相机", group: "相机", terms: "kinect camera 主视角 外部视角", section: "monitor", camera: "external" },
  { label: "腕部相机", group: "相机", terms: "realsense d405 camera 近景 手腕", section: "monitor", camera: "wrist" },
  { label: "机械臂状态", group: "工作站", terms: "robot status franka 连接 动作使能 空闲", section: "robot" },
  { label: "任务草稿", group: "工作站", terms: "task draft 抓取 vla 指令", section: "draft" },
  { label: "观测记录", group: "工作站", terms: "activity log 历史 事件", section: "activity" },
];
let primary = "external";
let robotOnline = null;
let previewPaused = false;
let previewVersion = 0;
let timer;
let refreshing = false;
const viewer = $("viewer");
const viewButtons = document.querySelectorAll("[data-view]");

function record(message, tone = "quiet") {
  const list = $("event-list");
  const row = document.createElement("li");
  const dot = document.createElement("span");
  dot.className = "event-dot";
  dot.dataset.tone = tone;
  dot.setAttribute("aria-hidden", "true");
  const text = document.createElement("span");
  text.textContent = message;
  const time = document.createElement("time");
  const now = new Date();
  time.dateTime = now.toISOString();
  time.textContent = clock.format(now);
  row.append(dot, text, time);
  list.prepend(row);
  if (list.children.length > 8) list.lastElementChild.remove();
}

function badge(id, text, tone) {
  const node = $(id);
  node.lastElementChild.textContent = text;
  node.dataset.tone = tone;
}

function feedState(feed) {
  if (demo) return ["示意", "quiet"];
  if (previewPaused) return ["已暂停", "quiet"];
  if (feed.online === null) return ["连接中", "quiet"];
  return feed.online ? ["实时", "good"] : ["离线", "warn"];
}

function showImage(image, feed) {
  image.hidden = !feed.url;
  if (feed.url && image.getAttribute("src") !== feed.url) image.src = feed.url;
  if (!feed.url) image.removeAttribute("src");
}

function showFeed(image, placeholder, feed) {
  showImage(image, feed);
  image.dataset.demo = String(demo);
  image.alt = `${feed.name}${demo ? "示意" : "实时"}画面`;
  placeholder.parentElement.hidden = Boolean(feed.url);
  if (previewPaused) placeholder.textContent = "相机预览已暂停";
  else placeholder.textContent = feed.online === null ? "正在连接相机…" : "暂时无画面";
}

function renderFeeds() {
  const main = feeds[primary];
  for (const button of viewButtons) {
    button.setAttribute("aria-pressed", String(button.dataset.view === primary));
  }
  $("vision-title").textContent = main.title;
  $("vision-description").textContent = main.description;
  $("main-id").textContent = `CAM ${main.number}`;
  showFeed($("main-image"), $("main-placeholder"), main);
  badge("main-badge", ...feedState(main));
  for (const [role, feed] of Object.entries(feeds)) {
    const [label, tone] = feedState(feed);
    showImage($(`${role}-thumb`), feed);
    $(`${role}-state`).textContent = label;
    $(`${role}-state`).dataset.tone = tone;
    document.querySelector(`[data-camera-dot="${role}"]`).dataset.tone = tone;
  }
  const active = Object.values(feeds).filter((feed) => feed.online).length;
  if (demo) $("frame-summary").textContent = "画面和卡片封面均为示意。";
  else if (previewPaused) $("frame-summary").textContent = "当前页面已暂停相机预览。";
  else $("frame-summary").textContent = `${active} / 2 路在线${main.received ? ` · 更新于 ${clock.format(main.received)}` : ""}`;
  if (viewer.open) {
    $("viewer-title").textContent = main.name;
    $("viewer-mode").textContent = demo ? "示意画面" : "主画面";
    showFeed($("viewer-image"), $("viewer-placeholder"), main);
  }
}

function selectFeed(role) {
  primary = role;
  renderFeeds();
}

async function query(path) {
  const response = await fetch(path, { cache: "no-store", signal: AbortSignal.timeout(4500) });
  if (!response.ok) throw new Error("无监测数据");
  return response;
}

async function refreshFeed(role) {
  const version = previewVersion;
  const feed = feeds[role];
  const wasOnline = feed.online;
  const oldUrl = feed.url;
  const image = await query(`/api/camera/${role}`).then((response) => response.blob()).catch(() => null);
  if (version !== previewVersion) return;
  feed.url = image ? URL.createObjectURL(image) : null;
  feed.online = Boolean(image);
  feed.received = image ? new Date() : null;
  renderFeeds();
  if (oldUrl) URL.revokeObjectURL(oldUrl);
  if (wasOnline !== feed.online) {
    record(feed.online ? `${feed.name}已上线` : `${feed.name}暂无画面`, feed.online ? "good" : "warn");
  }
}

async function refreshRobot() {
  const wasOnline = robotOnline;
  const motion = $("robot-motion");
  const activity = $("robot-busy");
  try {
    const status = await (await query("/api/status")).json();
    badge("robot-badge", "在线", "good");
    activity.textContent = status.busy ? "执行中" : "空闲";
    motion.textContent = status.motion_enabled ? "已启用" : "已禁用";
    motion.dataset.tone = status.motion_enabled ? "warn" : "quiet";
    $("robot-summary").textContent = `${activity.textContent} · ${motion.textContent}`;
    robotOnline = true;
  } catch {
    badge("robot-badge", "不可用", "warn");
    activity.textContent = "未知";
    motion.textContent = "未知";
    motion.dataset.tone = "quiet";
    $("robot-summary").textContent = "状态不可用";
    robotOnline = false;
  }
  if (wasOnline !== robotOnline) {
    record(robotOnline ? "机械臂状态已连接" : "暂时无法读取机械臂状态", robotOnline ? "good" : "warn");
  }
}

async function refresh() {
  if (demo || refreshing || document.hidden) return;
  refreshing = true;
  const checks = [refreshRobot()];
  if (!previewPaused) checks.push(refreshFeed("external"), refreshFeed("wrist"));
  try {
    await Promise.all(checks);
  } finally {
    refreshing = false;
    if (!document.hidden) timer = setTimeout(refresh, 650);
  }
}

document.addEventListener("visibilitychange", () => {
  clearTimeout(timer);
  if (!document.hidden) void refresh();
});

for (const button of viewButtons) {
  button.addEventListener("click", () => selectFeed(button.dataset.view));
}
for (const link of document.querySelectorAll("[data-camera]")) {
  link.addEventListener("click", () => selectFeed(link.dataset.camera));
}
$("preview-toggle").addEventListener("click", () => {
  previewPaused = !previewPaused;
  previewVersion += 1;
  $("preview-toggle").setAttribute("aria-pressed", String(previewPaused));
  $("preview-toggle").title = previewPaused ? "恢复相机预览" : "暂停相机预览";
  $("preview-toggle-icon").setAttribute("href", previewPaused ? "#i-play" : "#i-pause");
  if (previewPaused) {
    for (const feed of Object.values(feeds)) {
      if (feed.url) URL.revokeObjectURL(feed.url);
      Object.assign(feed, { url: null, online: null, received: null });
    }
  } else {
    clearTimeout(timer);
    void refresh();
  }
  renderFeeds();
  record(previewPaused ? "已暂停本页相机预览" : "已恢复本页相机预览");
});
$("zoom").addEventListener("click", () => {
  viewer.showModal();
  renderFeeds();
});
$("close-viewer").addEventListener("click", () => viewer.close());
viewer.addEventListener("close", () => $("viewer-image").removeAttribute("src"));

const search = $("site-search");
const searchForm = $("search-form");
const searchResults = $("search-results");

function matches() {
  const terms = search.value.trim().toLowerCase().split(/\s+/);
  return searchItems.filter((item) => {
    const text = `${item.label} ${item.group} ${item.terms}`;
    return terms.every((term) => text.includes(term));
  });
}

function openResult(item) {
  if (item.camera) selectFeed(item.camera);
  searchResults.hidden = true;
  search.value = "";
  search.blur();
  if (location.hash === `#${item.section}`) $(item.section).scrollIntoView();
  else location.hash = item.section;
}

function renderSearch() {
  searchResults.replaceChildren();
  const hits = matches();
  for (const item of hits) {
    const button = document.createElement("button");
    button.type = "button";
    button.className = "search-hit";
    const label = document.createElement("span");
    label.textContent = item.label;
    const detail = document.createElement("small");
    detail.textContent = item.group;
    button.append(label, detail);
    button.addEventListener("click", () => openResult(item));
    searchResults.append(button);
  }
  if (!hits.length) {
    const empty = document.createElement("p");
    empty.className = "search-empty";
    empty.textContent = "没有找到匹配的入口。";
    searchResults.append(empty);
  }
  searchResults.hidden = false;
}

search.addEventListener("focus", renderSearch);
search.addEventListener("input", renderSearch);
searchForm.addEventListener("submit", (event) => {
  event.preventDefault();
  const [first] = matches();
  if (first) openResult(first);
  else renderSearch();
});
searchForm.addEventListener("keydown", (event) => {
  if (event.key === "Escape") searchResults.hidden = true;
  if (event.key === "ArrowDown" && event.target === search && !searchResults.hidden) {
    const first = searchResults.querySelector("button");
    if (first) {
      event.preventDefault();
      first.focus();
    }
  }
});
searchForm.addEventListener("focusout", (event) => {
  if (!searchForm.contains(event.relatedTarget)) searchResults.hidden = true;
});
document.addEventListener("keydown", (event) => {
  if (event.key === "/" && !viewer.open && !event.target.matches("input, textarea, select, [contenteditable]")) {
    event.preventDefault();
    search.focus();
  }
});

function renderNav() {
  const current = location.hash.slice(1) || "top";
  for (const link of document.querySelectorAll("[data-section]")) {
    if (link.dataset.section === current) link.setAttribute("aria-current", "location");
    else link.removeAttribute("aria-current");
  }
}
window.addEventListener("hashchange", renderNav);
renderNav();

function resetPreview() {
  $("command-box").hidden = true;
  $("draft-feedback").textContent = "只生成文本，不提交任务。";
}

$("task-id").addEventListener("change", resetPreview);
$("instruction").addEventListener("input", resetPreview);
$("draft-form").addEventListener("submit", (event) => {
  event.preventDefault();
  const description = $("instruction").value.trim().replace(/\s*\n\s*/g, " ");
  if (!description) {
    $("draft-feedback").textContent = "请先填写任务描述。";
    $("instruction").focus();
    return;
  }
  $("command-text").textContent = `/rpent-task ${$("task-id").value} ${description}`;
  $("command-box").hidden = false;
  $("draft-feedback").textContent = "指令已生成，未提交给机械臂。";
  record("已生成本地任务草稿");
});

$("copy-command").addEventListener("click", async () => {
  try {
    await navigator.clipboard.writeText($("command-text").textContent);
    $("draft-feedback").textContent = "已复制指令，未提交任务。";
    record("已复制草稿指令");
  } catch {
    $("draft-feedback").textContent = "无法访问剪贴板，请手动复制指令。";
  }
});

if (localStudio) {
  $("mode-switch").href = demo ? "./" : "./?demo=1";
  const label = demo ? "返回本机监看" : "查看演示";
  $("mode-switch").lastElementChild.textContent = label;
  $("mode-switch").setAttribute("aria-label", label);
  $("mode-switch").title = label;
  $("mode-switch").hidden = false;
}
if (demo) {
  badge("robot-badge", "演示", "quiet");
  $("robot-busy").textContent = "未连接";
  $("robot-motion").textContent = "不适用";
  $("robot-summary").textContent = "演示 · 未连接真机";
  record("已打开演示，不读取真机数据");
} else {
  $("mode-label").dataset.mode = "live";
  $("mode-label").lastElementChild.textContent = "本机监看";
  $("mode-note").lastElementChild.textContent = "只读，不发送运动指令";
  $("preview-toggle").hidden = false;
  $("original-link").href = "http://127.0.0.1:8771/";
  $("original-link").hidden = false;
  record("已打开本机观测台");
  void refresh();
}
renderFeeds();

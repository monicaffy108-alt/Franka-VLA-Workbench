// Copyright 2026 The RPent Authors. Apache-2.0.

const icons = {
  robot: '<path d="M4 21h16M8 21v-5l8-7 3 2v4M13 7l-3-4"/><circle cx="16" cy="9" r="2.5"/>',
  home: '<path d="M3 10.5 12 3l9 7.5V20a1 1 0 0 1-1 1h-5v-7H9v7H4a1 1 0 0 1-1-1z"/>',
  camera: '<rect x="3" y="6" width="14" height="12" rx="2"/><path d="m17 10 4-2v8l-4-2"/>',
  transcript: '<path d="M5 5h14v12H9l-4 3zM8 9h8m-8 4h5"/>',
  task: '<path d="M12 20H5a2 2 0 0 1-2-2V6a2 2 0 0 1 2-2h8m-6 5h4m-4 4h2m5 4 1-4 6-6 3 3-6 6z"/>',
  shield: '<path d="M12 21s7-3 7-9V5l-7-3-7 3v7c0 6 7 9 7 9Z"/><path d="m9 12 2 2 4-4"/>',
  timeline: '<path d="M5 4v16m0-14h13M5 12h10M5 18h13"/>',
  search: '<circle cx="10.5" cy="10.5" r="5.5"/><path d="m15 15 5 5"/>',
};
const icon = (name) => `<svg class="workbench-icon" viewBox="0 0 24 24" aria-hidden="true">${icons[name]}</svg>`;

function element(tag, className) {
  const node = document.createElement(tag);
  node.className = className;
  return node;
}

/** Reframe the existing Dashboard DOM without replacing its stateful controls. */
export function mountWorkbench({ robot, title, subtitle, language, entries }) {
  const header = document.querySelector("body > header");
  const main = document.querySelector("body > main");
  const zh = language === "zh-cn";
  const stylesheet = document.createElement("link");
  stylesheet.rel = "stylesheet";
  stylesheet.href = "/static/workbench.css";
  document.head.append(stylesheet);

  const brand = header.querySelector("h1");
  brand.classList.add("workbench-brand");
  brand.innerHTML = `<span class="workbench-mark">${icon("robot")}</span><strong>RPent</strong><span class="workbench-brand-tag"></span>`;
  brand.lastElementChild.textContent = robot;
  const heading = element("div", "workbench-heading");
  const context = element("div", "workbench-context");
  const label = element("p", "workbench-eyebrow");
  label.textContent = subtitle;
  const name = element("h2", "workbench-title");
  name.textContent = title;
  name.tabIndex = -1;
  context.append(label, name);
  const metadata = element("div", "workbench-metadata");
  metadata.append(...["taskMeta", "plannerMeta", "usageMeta"].map((id) => document.getElementById(id)));
  heading.append(context, metadata);

  const sidebar = element("aside", "workbench-sidebar");
  const nav = element("nav", "workbench-nav");
  nav.setAttribute("aria-label", zh ? "控制台导航" : "Console navigation");
  const navButtons = new Map();
  const search = element("form", "workbench-search");
  search.setAttribute("role", "search");
  search.setAttribute("autocomplete", "off");
  const searchLabel = zh ? "跳转到相机、任务或控制…" : "Jump to cameras, tasks, or controls…";
  search.innerHTML = `<div class="workbench-search-field">${icon("search")}<input type="search" placeholder="${searchLabel}" aria-label="${searchLabel}" aria-controls="workbench-search-results"/><kbd aria-hidden="true">/</kbd></div><div class="workbench-search-results" id="workbench-search-results" hidden></div>`;
  const input = search.querySelector("input");
  const results = search.querySelector(".workbench-search-results");

  function jump(entry) {
    results.hidden = true;
    input.value = "";
    for (const [item, button] of navButtons) {
      if (entry === item) button.setAttribute("aria-current", "location");
      else button.removeAttribute("aria-current");
    }
    const candidate = entry.target;
    const target = candidate?.getClientRects().length && !candidate.matches(":disabled") ? candidate : name;
    if (!candidate) main.querySelector(".col.right").scrollTop = 0;
    if (target.tabIndex < 0) target.tabIndex = -1;
    target.scrollIntoView({ block: "nearest" });
    target.focus({ preventScroll: true });
  }

  const browse = element("div", "workbench-nav-group");
  const operate = element("div", "workbench-nav-group");
  const groupLabel = element("div", "workbench-nav-label");
  groupLabel.textContent = zh ? "工作站" : "Workcell";
  operate.append(groupLabel);
  for (const entry of entries) {
    const button = element("button", "workbench-nav-item");
    button.type = "button";
    button.innerHTML = `${icon(entry.icon)}<span></span>`;
    button.lastElementChild.textContent = entry.label;
    (entry.operation ? operate : browse).append(button);
    navButtons.set(entry, button);
    button.addEventListener("click", () => jump(entry));
  }
  navButtons.get(entries[0]).setAttribute("aria-current", "location");
  const note = element("div", "workbench-nav-note");
  note.innerHTML = `${icon("robot")}<span></span>`;
  note.lastElementChild.textContent = `${robot} · ${zh ? "真机" : "Hardware"}`;
  nav.append(browse, operate, note);
  sidebar.append(nav);

  function matches() {
    const text = input.value.trim().toLowerCase();
    return entries.filter((entry) => `${entry.label} ${entry.search ?? ""}`.toLowerCase().includes(text));
  }

  function renderResults() {
    results.replaceChildren();
    for (const entry of matches()) {
      const button = element("button", "workbench-search-item");
      button.type = "button";
      button.textContent = entry.label;
      button.addEventListener("click", () => jump(entry));
      results.append(button);
    }
    if (!results.children.length) results.textContent = zh ? "没有匹配的面板" : "No matching panels";
    results.hidden = false;
  }

  input.addEventListener("focus", renderResults);
  input.addEventListener("input", renderResults);
  search.addEventListener("submit", (event) => {
    event.preventDefault();
    const [first] = matches();
    if (first) jump(first);
  });
  search.addEventListener("keydown", (event) => {
    if (event.key === "Escape") results.hidden = true;
  });
  search.addEventListener("focusout", (event) => {
    if (!search.contains(event.relatedTarget)) results.hidden = true;
  });
  document.addEventListener("keydown", (event) => {
    if (event.defaultPrevented || event.key !== "/" || document.activeElement?.closest("input, textarea, select, [contenteditable]")) return;
    event.preventDefault();
    input.focus();
  });

  const tools = element("div", "workbench-header-tools");
  tools.append(...["statusBadge", "resultBadge", "runtimeStatus", "modelSettings", "connMeta"].map((id) => document.getElementById(id)));
  header.classList.add("workbench-header");
  header.replaceChildren(brand, search, tools);
  const timeline = document.getElementById("timeline");
  const timelineTitle = timeline.previousElementSibling;
  const timelineCard = element("section", "workbench-timeline");
  timelineTitle.before(timelineCard);
  timelineCard.append(timelineTitle, timeline);
  const shell = element("div", "workbench-shell");
  const workspace = element("div", "workbench-workspace");
  header.before(shell);
  shell.append(header, sidebar, workspace);
  workspace.append(heading, main);
  document.body.classList.add("dashboard-workbench");
}

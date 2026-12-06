const tabs = [...document.querySelectorAll(".gcs-tabs [role=tab]")];
const panels = new Map(tabs.map(tab => [tab, document.getElementById(tab.getAttribute("aria-controls"))]));
const recording = document.querySelector("#gcs-recording");
const logStatus = document.querySelector("#gcs-log-status");
const monitor = window.matchMedia("(pointer: coarse) and (max-width: 900px), (pointer: coarse) and (max-height: 500px)");
const bindingsTab = document.querySelector("#tab-settings");

function setMonitorLayout() {
  document.documentElement.dataset.compactMonitor = String(monitor.matches);
  bindingsTab.hidden = monitor.matches;
  if (monitor.matches && bindingsTab.getAttribute("aria-selected") === "true") {
    document.querySelector("#tab-map").click();
  }
  document.dispatchEvent(new CustomEvent("gcs:layout", { detail: { monitor: monitor.matches } }));
}

function selectTab(tab, focus = false) {
  for (const item of tabs) {
    const active = item === tab;
    item.setAttribute("aria-selected", String(active));
    item.tabIndex = active ? 0 : -1;
    panels.get(item).hidden = !active;
  }
  if (focus) tab.focus();
  document.dispatchEvent(new CustomEvent("gcs:tab", { detail: { tab: tab.id.replace("gcs-tab-", "") } }));
}

for (const [index, tab] of tabs.entries()) {
  tab.addEventListener("click", () => selectTab(tab));
  tab.addEventListener("keydown", event => {
    const next = { ArrowLeft: (index + tabs.length - 1) % tabs.length, ArrowRight: (index + 1) % tabs.length, Home: 0, End: tabs.length - 1 }[event.key];
    if (next === undefined) return;
    event.preventDefault();
    selectTab(tabs[next], true);
  });
}

document.querySelector("#gcs-open-bindings").addEventListener("click", () => {
  selectTab(tabs[0]);
  document.querySelector("#tab-settings").click();
});

// Settings: a vertical list of sections; one section shows at a time and the choice is kept for the session.
const settingSections = [...document.querySelectorAll(".gcs-settings-sections [role=tab]")];
const settingKey = "gcs-settings-section";
const availableSections = () => settingSections.filter(tab => tab.getClientRects().length || !tab.matches(".gcs-pilot-only"));

function selectSection(tab, focus = false, remember = true) {
  for (const item of settingSections) {
    const active = item === tab;
    item.setAttribute("aria-selected", String(active));
    item.tabIndex = active ? 0 : -1;
    document.getElementById(item.getAttribute("aria-controls")).hidden = !active;
  }
  if (focus) tab.focus();
  if (remember) try { sessionStorage.setItem(settingKey, tab.id); } catch {}
  document.dispatchEvent(new CustomEvent("gcs:settings-section", { detail: { id: tab.id } }));
}

function bindSection(tab) {
  tab.addEventListener("click", () => selectSection(tab));
  tab.addEventListener("keydown", event => {
    const list = availableSections();
    const index = list.indexOf(tab);
    const step = { ArrowUp: -1, ArrowLeft: -1, ArrowDown: 1, ArrowRight: 1 }[event.key];
    const next = step ? list[(index + step + list.length) % list.length]
      : event.key === "Home" ? list[0] : event.key === "End" ? list.at(-1) : null;
    if (!next) return;
    event.preventDefault();
    selectSection(next, true);
  });
}

for (const tab of settingSections) bindSection(tab);

function restoreSection() {
  let saved = null;
  try { saved = sessionStorage.getItem(settingKey); } catch {}
  const current = settingSections.find(tab => tab.getAttribute("aria-selected") === "true");
  const wanted = settingSections.find(tab => tab.id === saved) ?? current;
  // Control bindings is a Pilot-only section; the phone Monitor layout falls back to the first section.
  const usable = !(monitor.matches && wanted?.matches(".gcs-pilot-only"));
  selectSection(usable && wanted ? wanted : settingSections[0], false, false);
}

document.addEventListener("gcs:layout", restoreSection);
document.addEventListener("gcs:settings-sections-added", () => {
  for (const tab of document.querySelectorAll(".gcs-settings-sections [data-gcs-tuning]")) {
    if (!settingSections.includes(tab)) {
      settingSections.push(tab);
      bindSection(tab);
    }
  }
  restoreSection();
});

monitor.addEventListener("change", setMonitorLayout);
setMonitorLayout();

// Links such as /#testing open that tab directly.
const linked = tabs.find(tab => tab.id === "gcs-tab-" + location.hash.slice(1).split("/")[0]);
if (linked) selectTab(linked);

document.addEventListener("gcs:recorder-status", event => {
  const state = event.detail;
  const active = Boolean(state && (state.recording || state.active || state.status === "recording"));
  if (state) {
    recording.dataset.recording = String(active);
    recording.textContent = active ? "REC ON" : "REC OFF";
  }
  logStatus.textContent = state ? (active ? "Recording is active." : "Recorder is idle.") : "Recorder status unavailable.";
});

window.gcsIsPilotTab = () => document.querySelector("#gcs-tab-pilot").getAttribute("aria-selected") === "true";

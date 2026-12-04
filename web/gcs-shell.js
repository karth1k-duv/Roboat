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

import {
  drawHistory, recordMotorSample, renderMap, renderTelemetry, setText, setupCameraPreviews, setupDashboardTabs,
} from "./dashboard.js";

const connection = document.querySelector("#connection");
const mapView = document.querySelector("#map-view");
const map = document.querySelector("#gate-map");
const mapItems = document.querySelector("#map-items");
const mapMessage = document.querySelector("#gate-status");
const history = document.querySelector("#motor-history");
const telemetry = {
  left: document.querySelector("#left-output"),
  right: document.querySelector("#right-output"),
  leftEstimate: document.querySelector("#left-estimate"),
  rightEstimate: document.querySelector("#right-estimate"),
  totalEstimate: document.querySelector("#estimated-total"),
};
const samples = [];
let status = null;
let liveMap = null;
let polling = false;

async function read(path) {
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 650);
  try {
    const response = await fetch(`/api/${path}`, { cache: "no-store", signal: controller.signal });
    return response.ok ? await response.json() : null;
  } catch {
    return null;
  } finally {
    clearTimeout(timeout);
  }
}

function drawMap() {
  renderMap(map, mapItems, mapMessage, status, liveMap, "Waiting for a simulated gate run from the pilot dashboard.");
}

function drawTelemetry() {
  drawHistory(history, samples, status?.max_power || 100);
}

async function refresh() {
  if (polling || document.hidden) return;
  polling = true;
  try {
    const next = await read("status");
    if (next && status?.simulated !== next.simulated) samples.length = 0;
    status = next;
    connection.dataset.online = Boolean(status?.online);
    setText(connection, status?.mode_transition ? "Switching mode"
      : status?.online ? (status.simulated ? "Simulation" : "Real time")
      : status ? (status.simulated ? "Starting simulation" : "Arduino offline") : "Server offline");
    if (status) setupCameraPreviews(status.camera_previews);
    recordMotorSample(samples, status);
    renderTelemetry(telemetry, status);
    drawTelemetry();
    liveMap = status && !status.simulated && !mapView.hidden ? await read("map") : null;
    drawMap();
  } finally {
    polling = false;
  }
}

setupDashboardTabs(() => {
  drawMap();
  drawTelemetry();
  refresh();
});
new ResizeObserver(drawMap).observe(map);
new ResizeObserver(drawTelemetry).observe(history);
document.addEventListener("visibilitychange", refresh);
setInterval(refresh, 500);
refresh();

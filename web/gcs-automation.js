import { pilotDriveLease } from "./app.js";
import { canvasFont } from "./dashboard.js";

const panel = document.querySelector("#gcs-automation");
const gotoApi = "/api/gcs/autopilot/";
const tileSize = 256;
const earthRadius = 6371008.8;
const mercatorLimit = 85.05112878;
const radians = Math.PI / 180;

function element(tag, parent, content) {
  const node = document.createElement(tag);
  if (content !== undefined) node.textContent = content;
  parent.append(node);
  return node;
}

function button(parent, title, action, label = title) {
  const node = element("button", parent, title);
  node.type = "button";
  node.setAttribute("aria-label", label);
  node.addEventListener("click", action);
  return node;
}

// Automation drives the boat (Real time) or the Gazebo vessel (Simulation) through Pilot's Go to point.
const toolbar = element("div", panel);
toolbar.className = "automation-toolbar automation-driving";
element("label", toolbar, "Go to point (drives the boat)");
const gotoStop = button(toolbar, "STOP", () => void stopGoto(), "Stop Go to point and disarm Pilot");
gotoStop.className = "stop";
const layout = element("div", panel);
layout.className = "automation-layout";
const map = element("section", layout);
map.className = "panel gcs-module automation-map";
const mapHeading = element("header", map);
mapHeading.className = "gcs-page-heading";
element("h2", mapHeading, "Go-to-point map");
element("p", mapHeading, "Tap or click the map to set a target.");
const mapFrame = element("div", map);
mapFrame.className = "automation-map-frame";
const canvas = element("canvas", mapFrame);
canvas.setAttribute("aria-label", "Boat position and Go-to-point target");
const ctx = canvas.getContext("2d");
const zoomControls = element("div", mapFrame);
zoomControls.className = "automation-zoom";
const zoomIn = button(zoomControls, "+", () => changeZoom(1), "Zoom in");
const zoomOut = button(zoomControls, "−", () => changeZoom(-1), "Zoom out");
const gotoReadings = element("dl", map);
gotoReadings.className = "gcs-data-list automation-readings";
const gotoFields = Object.fromEntries([
  ["target", "Target"], ["distance", "Distance"], ["bearing", "Bearing"],
  ["heading", "Heading"], ["commands", "Requested PWM (L/R)"], ["elapsed", "Elapsed"],
].map(([key, label]) => {
  const item = element("div", gotoReadings);
  element("dt", item, label);
  return [key, element("dd", item, "—")];
}));
const gotoEditor = element("section", layout);
gotoEditor.className = "panel gcs-module automation-editor";
element("h2", gotoEditor, "Go to point");
const gotoOptions = element("div", gotoEditor);
gotoOptions.className = "automation-options";
const limitLabel = element("label", gotoOptions);
const limitText = element("span", limitLabel, "Speed limit · 100%");
const limit = element("input", limitLabel);
Object.assign(limit, { type: "range", min: 10, max: 100, value: 100 });
const confirmLabel = element("label", gotoOptions);
confirmLabel.className = "automation-confirm";
const confirmReal = element("input", confirmLabel);
confirmReal.type = "checkbox";
element("span", confirmLabel, "The props are clear and someone is ready at the kill switch.");
const gotoActions = element("div", gotoEditor);
gotoActions.className = "automation-actions";
const gotoStart = button(gotoActions, "Start", () => void startGoto());
const gotoStatus = element("p", gotoEditor);
gotoStatus.setAttribute("role", "status");
const gotoMessage = element("p", gotoEditor);
gotoMessage.className = "automation-message";
gotoMessage.setAttribute("role", "status");

let zoom = 18;
let offlineTiles = false;
let overviewRequest;
const tiles = new Map();
let gotoState;
let gotoTrack = [];
let gotoTarget;
let gotoToken;
let gotoTimer;
let gotoRequest;
let gotoEpoch = 0;
let gotoStarting = false;
let gotoStopping = false;
let gotoError = "";
const gotoVisible = () => !panel.hidden && !document.hidden && document.hasFocus();

function changeZoom(delta) {
  zoom += delta;
  zoomIn.disabled = zoom >= 20;
  zoomOut.disabled = zoom <= 13;
  draw();
}

function project({ lat, lon }, worldSize) {
  const sin = Math.sin(Math.max(-mercatorLimit, Math.min(mercatorLimit, lat)) * radians);
  return [worldSize * (lon / 360 + 0.5), worldSize * (0.5 - Math.atanh(sin) / (2 * Math.PI))];
}

function view() {
  // Go to point follows the live boat so it never drifts off the map; the target is stored as lat/lon.
  const anchor = gotoState?.position ?? { lat: 39.774, lon: -86.176 };
  const worldSize = tileSize * 2 ** zoom;
  const [east, south] = project(anchor, worldSize);
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  const left = east - width / 2;
  const top = south - height / 2;
  const wrap = x => ((x % worldSize) + worldSize) % worldSize;
  return {
    width, height, left, top,
    pixelsPerMeter: worldSize / (2 * Math.PI * earthRadius * Math.cos(Math.min(mercatorLimit, Math.abs(anchor.lat)) * radians)),
    point(geo) {
      const [x, y] = project(geo, worldSize);
      return [wrap(x - east + worldSize / 2) - worldSize / 2 + width / 2, y - top];
    },
    geo(x, y) {
      return {
        lat: Math.atan(Math.sinh(Math.PI * (1 - 2 * (top + y) / worldSize))) / radians,
        lon: 360 * (wrap(left + x) / worldSize - 0.5),
      };
    },
  };
}

function tile(url) {
  if (!tiles.has(url)) {
    const entry = { image: new Image(), status: "loading" };
    function settle(status) {
      entry.status = status;
      draw();
    }
    entry.image.onload = () => settle("loaded");
    entry.image.onerror = () => settle("failed");
    tiles.set(url, entry);
    entry.image.src = url;
  }
  return tiles.get(url);
}

function drawBasemap({ width, height, left, top, pixelsPerMeter }) {
  ctx.fillStyle = "#000000";
  ctx.fillRect(0, 0, width, height);
  const minimum = 48 / pixelsPerMeter;
  const unit = 10 ** Math.floor(Math.log10(minimum));
  const meters = [1, 2, 5, 10].find(step => step * unit >= minimum) * unit;
  const spacing = meters * pixelsPerMeter;
  ctx.beginPath();
  for (let x = (width / 2) % spacing; x < width; x += spacing) {
    ctx.moveTo(x, 0);
    ctx.lineTo(x, height);
  }
  for (let y = (height / 2) % spacing; y < height; y += spacing) {
    ctx.moveTo(0, y);
    ctx.lineTo(width, y);
  }
  ctx.strokeStyle = "#232323";
  ctx.lineWidth = 1;
  ctx.stroke();

  const count = 2 ** zoom;
  for (let y = Math.max(0, Math.floor(top / tileSize)); y < count && y * tileSize < top + height; y++) {
    for (let x = Math.floor(left / tileSize); x * tileSize < left + width; x++) {
      const key = `${zoom}/${((x % count) + count) % count}/${y}`;
      let entry = tile(`/api/gcs/tiles/sat/${key}.jpg`);
      if (entry.status === "failed" && offlineTiles) entry = tile(`/tiles/${key}.png`);
      if (entry.status === "loaded") {
        ctx.drawImage(entry.image, Math.round(x * tileSize - left), Math.round(y * tileSize - top));
      }
    }
  }
  ctx.fillStyle = "#000000";
  ctx.fillRect(10, height - 32, spacing + 16, 24);
  ctx.fillStyle = "#f4f1ea";
  ctx.font = canvasFont(14);
  ctx.fillText(`${Number(meters.toPrecision(2))} m`, 18, height - 16);
  ctx.fillRect(18, height - 13, spacing, 1);
}

function line(points, color, width) {
  if (points.length < 2) return;
  ctx.beginPath();
  ctx.moveTo(...points[0]);
  for (const point of points.slice(1)) ctx.lineTo(...point);
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.stroke();
}

function circle([x, y], radius, color, fill) {
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, 2 * Math.PI);
  if (fill) {
    ctx.fillStyle = fill;
    ctx.fill();
  }
  ctx.strokeStyle = color;
  ctx.lineWidth = 1.5;
  ctx.stroke();
}

function draw() {
  if (panel.hidden || document.hidden) return;
  const { width, height, point, pixelsPerMeter, ...bounds } = view();
  if (!width || !height) return;
  const ratio = window.devicePixelRatio || 1;
  const pixelsWide = Math.round(width * ratio);
  const pixelsHigh = Math.round(height * ratio);
  if (canvas.width !== pixelsWide || canvas.height !== pixelsHigh) {
    canvas.width = pixelsWide;
    canvas.height = pixelsHigh;
  }
  ctx.setTransform(pixelsWide / width, 0, 0, pixelsHigh / height, 0, 0);
  drawBasemap({ width, height, pixelsPerMeter, ...bounds });

  const boat = gotoState?.position;
  const target = gotoState?.active ? gotoState.target : gotoTarget ?? gotoState?.target;
  line(gotoTrack.map(point), "#e9ce98", 2.5);
  if (target) {
    if (boat) line([point(boat), point(target)], "#c49c4d", 1.5);
    circle(point(target), (gotoState?.active ? gotoState.arrival_radius_m : 2) * pixelsPerMeter, "#eed982");
    circle(point(target), 6, "#000000", "#eed982");
  }
  if (boat) drawBoat(point(boat), Number.isFinite(gotoState.heading_deg) ? gotoState.heading_deg * radians : null);
}

function drawBoat(position, heading) {
  if (!Number.isFinite(heading)) {
    circle(position, 6, "#000000", "#f4f1ea");
    return;
  }
  ctx.save();
  ctx.translate(...position);
  ctx.rotate(heading);
  ctx.beginPath();
  ctx.moveTo(0, -14);
  ctx.lineTo(9, 10);
  ctx.lineTo(-9, 10);
  ctx.closePath();
  ctx.fillStyle = "#f4f1ea";
  ctx.fill();
  ctx.strokeStyle = "#000000";
  ctx.stroke();
  ctx.restore();
}

function pointerPosition(event) {
  const { left, top } = canvas.getBoundingClientRect();
  return [event.clientX - left, event.clientY - top];
}

canvas.addEventListener("click", event => {
  if (!gotoState?.position || gotoState.active || gotoStarting || gotoStopping) return;
  const [x, y] = pointerPosition(event);
  gotoTarget = view().geo(x, y);
  confirmReal.checked = false;
  gotoError = "";
  renderGoto();
});

async function request(url, options) {
  const response = await fetch(url, { cache: "no-store", ...options });
  if (response.ok) return response.json();
  const error = await response.text();
  if (response.headers.get("content-type")?.includes("application/json")) {
    throw new Error(JSON.parse(error).error || `HTTP ${response.status}`);
  }
  throw new Error(error || `HTTP ${response.status}`);
}

function renderGoto() {
  const current = gotoState;
  const active = current?.active;
  const real = current?.mode === "realtime";
  const lease = pilotDriveLease();
  const target = active ? current.target : gotoTarget ?? current?.target;
  const unit = (value, suffix) => Number.isFinite(value) ? `${value.toFixed(1)} ${suffix}` : "—";
  let distance = current?.distance_m, bearing = current?.bearing_deg;
  if (target && gotoTarget === target && current?.position) {
    const { lat, lon } = current.position;
    const east = (((target.lon - lon + 540) % 360) - 180) * radians * Math.cos((target.lat + lat) * radians / 2);
    const north = (target.lat - lat) * radians;
    distance = earthRadius * Math.hypot(east, north);
    bearing = (Math.atan2(east, north) / radians + 360) % 360;
  }
  gotoFields.target.textContent = target ? `${target.lat.toFixed(6)}, ${target.lon.toFixed(6)}` : "—";
  gotoFields.distance.textContent = unit(distance, "m");
  gotoFields.bearing.textContent = unit(bearing, "°");
  gotoFields.heading.textContent = Number.isFinite(current?.heading_deg)
    ? `${unit(current.heading_deg, "°")} · ${current.heading_source}` : "—";
  gotoFields.commands.textContent = current
    ? `Minn Kota ${current.commands.minn_kota.join("/")} · U92 ${current.commands.u92.join("/")}` : "—";
  gotoFields.elapsed.textContent = unit(current?.elapsed_s, "s");
  confirmLabel.hidden = !real || Boolean(active);
  const busy = Boolean(active || gotoStarting || gotoStopping);
  confirmReal.disabled = limit.disabled = busy;
  gotoStart.disabled = busy || !lease || !current?.armed || Boolean(current.gps_problem) || !gotoTarget ||
    (real && !confirmReal.checked);
  const status = !current ? "Reading Pilot state…" : [
    real ? "Real time" : "Simulation",
    active ? current.reason || (current.status === "starting" ? "Waiting for operator heartbeat." : "Driving toward the target.")
      : current.status === "idle" ? "" : current.reason,
    !lease || !current.armed ? "Arm drive on the Pilot tab first." : current.gps_problem,
    !busy && !gotoTarget && current.position ? "Choose a point on the map." : "",
  ].filter(Boolean).join(" · ");
  if (gotoStatus.textContent !== status) gotoStatus.textContent = status;
  if (gotoMessage.textContent !== gotoError) gotoMessage.textContent = gotoError;
  draw();
}

function gotoPost(action, body, headers = {}, options = {}) {
  return request(gotoApi + action, {
    method: "POST",
    headers: { "Content-Type": "application/json", "X-Pilot-Password": document.querySelector("#password").value.trim(), ...headers },
    body: JSON.stringify(body), ...options,
  });
}

function updateGoto(next) {
  if (gotoState && next.mode !== gotoState.mode) {
    gotoTrack = [];
    gotoTarget = undefined;
    confirmReal.checked = false;
  }
  gotoState = next;
  if (!next.active) gotoToken = undefined;
  if (next.position && (!gotoTrack.length || Math.hypot(next.position.lat - gotoTrack.at(-1).lat,
      next.position.lon - gotoTrack.at(-1).lon) > 1e-7)) {
    if (gotoTrack.length >= 300) gotoTrack.shift();
    gotoTrack.push(next.position);
  }
  renderGoto();
}

async function startGoto() {
  if (gotoStart.disabled || !gotoVisible()) return;
  const lease = pilotDriveLease();
  if (!lease) return;
  const epoch = ++gotoEpoch;
  const confirmed = confirmReal.checked;
  gotoRequest?.abort();
  gotoStarting = true;
  confirmReal.checked = false;
  gotoError = "";
  renderGoto();
  try {
    const next = await gotoPost("goto", {
      ...gotoTarget, speed_limit: Number(limit.value) / 100, confirm_real_time: confirmed,
    }, { "X-Pilot-Lease": lease }, { signal: AbortSignal.timeout(800) });
    if (epoch !== gotoEpoch) return;
    gotoToken = next.heartbeat_token;
    updateGoto(next);
  } catch (error) {
    if (epoch === gotoEpoch) gotoError = error.message;
  } finally {
    if (epoch === gotoEpoch) {
      gotoStarting = false;
      renderGoto();
      void pollGoto();
    }
  }
}

async function stopGoto() {
  const epoch = ++gotoEpoch;
  gotoStarting = false;
  gotoStopping = true;
  gotoToken = undefined;
  gotoRequest?.abort();
  confirmReal.checked = false;
  gotoError = "";
  renderGoto();
  try {
    const next = await gotoPost("stop", undefined, {}, { keepalive: true, signal: AbortSignal.timeout(700) });
    if (epoch === gotoEpoch) updateGoto(next);
  } catch (error) {
    if (epoch === gotoEpoch) gotoError = error.message;
  } finally {
    if (epoch === gotoEpoch) {
      gotoStopping = false;
      renderGoto();
    }
  }
}

async function pollGoto() {
  if (!gotoVisible() || gotoRequest || gotoStarting || gotoStopping) return;
  const controller = new AbortController();
  gotoRequest = controller;
  const timeout = setTimeout(() => controller.abort(), 450);
  const token = gotoToken;
  const epoch = gotoEpoch;
  try {
    const next = token
      ? await gotoPost("heartbeat", { heartbeat_token: token }, {}, { signal: controller.signal })
      : await request(gotoApi + "state", { signal: controller.signal });
    if (epoch === gotoEpoch) updateGoto(next);
  } catch (error) {
    if (epoch === gotoEpoch && token) {
      gotoToken = undefined;
      void stopGoto();
    } else if (epoch === gotoEpoch && error.name !== "AbortError") {
      gotoError = error.message;
      renderGoto();
    }
  } finally {
    clearTimeout(timeout);
    if (gotoRequest === controller) gotoRequest = undefined;
  }
}

function updatePolling() {
  const shown = !panel.hidden && !document.hidden;
  if (shown) {
    if (gotoTimer === undefined) gotoTimer = setInterval(pollGoto, 200);
    overviewRequest ??= request("/api/gcs/overview").then(overview => {
      offlineTiles = overview.offline_tiles === true;
      draw();
    }).catch(() => { overviewRequest = undefined; });
    void pollGoto();
  } else {
    clearInterval(gotoTimer);
    gotoTimer = undefined;
  }
  if (!gotoVisible() && (gotoToken || gotoStarting)) void stopGoto();
}

limit.addEventListener("input", () => { limitText.textContent = `Speed limit · ${limit.value}%`; });
confirmReal.addEventListener("change", renderGoto);
window.addEventListener("blur", updatePolling);
window.addEventListener("focus", updatePolling);
window.addEventListener("pagehide", () => { if (gotoToken || gotoStarting) void stopGoto(); });
new ResizeObserver(draw).observe(canvas);
window.addEventListener("resize", draw);
document.addEventListener("gcs:tab", updatePolling);
document.addEventListener("visibilitychange", updatePolling);
updatePolling();

import { pilotDriveLease } from "./app.js";
import { canvasFont } from "./dashboard.js";

const panel = document.querySelector("#gcs-automation");
const api = "/api/gcs/automation/";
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

function numberInput(parent, label, value, min, max, step) {
  const node = element("input", element("label", parent, label));
  Object.assign(node, { type: "number", value, min, max, step, required: true });
  return node;
}

const toolbar = element("div", panel);
toolbar.className = "automation-toolbar";
const mode = element("select", element("label", toolbar, "Automation mode"));
element("option", mode, "Virtual").value = "virtual";
element("option", mode, "Go to point (drives the boat)").value = "goto";
const gotoStop = button(toolbar, "STOP", () => void stopGoto(), "Stop Go to point and disarm Pilot");
gotoStop.className = "stop";
gotoStop.hidden = true;
const banner = element("p", panel, "Virtual vessel only — motors are never commanded");
banner.className = "automation-banner";
const layout = element("div", panel);
layout.className = "automation-layout";
const map = element("section", layout);
map.className = "panel gcs-module automation-map";
const mapHeading = element("header", map);
mapHeading.className = "gcs-page-heading";
const mapTitle = element("h2", mapHeading, "Waypoint map");
const mapHelp = element("p", mapHeading, "Tap or click the map to add a waypoint. Drag a numbered marker to move it.");
const mapFrame = element("div", map);
mapFrame.className = "automation-map-frame";
const canvas = element("canvas", mapFrame);
canvas.setAttribute("aria-label", "Map of the virtual vessel and its waypoints");
const ctx = canvas.getContext("2d");
const zoomControls = element("div", mapFrame);
zoomControls.className = "automation-zoom";
const zoomIn = button(zoomControls, "+", () => changeZoom(1), "Zoom in");
const zoomOut = button(zoomControls, "−", () => changeZoom(-1), "Zoom out");
const readings = element("dl", map);
readings.className = "gcs-data-list";
const fields = Object.fromEntries([
  ["status", "Status"], ["waypoint_index", "Waypoint index"], ["distance_to_waypoint_m", "Distance to waypoint"],
  ["position_sigma_m", "Position sigma"], ["elapsed_s", "Elapsed time"], ["mode", "mode"],
  ["motor_output", "motor_output"],
].map(([key, label]) => {
  const item = element("div", readings);
  element("dt", item, label);
  return [key, element("dd", item, "—")];
}));

const editor = element("section", layout);
editor.className = "panel gcs-module automation-editor";
element("h2", editor, "Waypoint plan");
const list = element("ol", editor);
list.className = "automation-waypoints";
const empty = element("p", editor, "No waypoints yet.");
empty.className = "automation-empty";
const options = element("div", editor);
options.className = "automation-options";
const radius = numberInput(options, "Arrival radius (m)", 2, 0.5, 50, "any");
const speed = numberInput(options, "Speed limit (thrust fraction)", 0.5, 0.05, 1, "any");
const controls = element("div", editor);
controls.className = "automation-actions";
const commands = Object.fromEntries([
  ["plan", "Send plan"], ["start", "Start"], ["pause", "Pause"], ["stop", "Stop"],
].map(([action, label]) => [action, button(controls, label, () => send(action))]));
const message = element("p", editor, "");
message.className = "automation-message";
message.setAttribute("role", "status");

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
gotoReadings.hidden = true;
const gotoEditor = element("section", layout);
gotoEditor.className = "panel gcs-module automation-editor";
gotoEditor.hidden = true;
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

let state;
let waypoints = [];
let dirty = false;
let revision = 0;
let drag;
let draftAnchor;
let zoom = 18;
let offlineTiles = false;
let overviewRequest;
let pollTimer;
let pollRequest;
let sending = false;
let commandError = "";
let pollError = "";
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
const inGoto = () => mode.value === "goto";
const gotoVisible = () => inGoto() && !panel.hidden && !document.hidden && document.hasFocus();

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
  const anchor = (inGoto() ? gotoState?.position : draftAnchor ?? drag?.anchor ?? state?.anchor)
    ?? { lat: 39.774, lon: -86.176 };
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

  if (inGoto()) {
    const boat = gotoState?.position;
    const target = gotoState?.active ? gotoState.target : gotoTarget ?? gotoState?.target;
    line(gotoTrack.map(point), "#e9ce98", 2.5);
    if (target) {
      if (boat) line([point(boat), point(target)], "#c49c4d", 1.5);
      circle(point(target), (gotoState?.active ? gotoState.arrival_radius_m : 2) * pixelsPerMeter, "#eed982");
      circle(point(target), 6, "#000000", "#eed982");
    }
    if (boat) drawBoat(point(boat), Number.isFinite(gotoState.heading_deg) ? gotoState.heading_deg * radians : null);
    return;
  }

  const plan = state?.waypoints.map(point) ?? [];
  const draft = waypoints.map(point);
  const active = state?.waypoint_index;
  const arrival = radius.validity.valid ? radius.valueAsNumber : 2;
  if (dirty) line(plan, "#a39e93", 2);
  line(draft, "#c49c4d", 2);
  if (state) line(state.trail.map(([lat, lon]) => point({ lat, lon })), "#e9ce98", 2.5);
  if (dirty && plan[active]) {
    circle(plan[active], state.arrival_radius_m * pixelsPerMeter, "#eed982", "#eed98228");
    circle(plan[active], 6, "#000000", "#eed982");
  }
  for (const [index, at] of draft.entries()) {
    const color = !dirty && index === active ? "#eed982" : "#c49c4d";
    circle(at, arrival * pixelsPerMeter, color);
    circle(at, 10, "#000000", color);
    ctx.fillStyle = "#000000";
    ctx.font = canvasFont(14, "--font-mono", 600);

    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(String(index + 1), ...at);
    ctx.textAlign = "start";
    ctx.textBaseline = "alphabetic";
  }
  if (!state) return;
  const position = point(state.pose);
  circle(position, state.position_sigma_m * pixelsPerMeter, "#f4f1ea", "#f4f1ea28");
  drawBoat(position, state.pose.heading_rad);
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

function renderList(focusIndex, focusAction) {
  list.replaceChildren();
  empty.hidden = waypoints.length > 0;
  for (const [index, { lat, lon }] of waypoints.entries()) {
    const row = element("li", list);
    element("span", row, `${lat.toFixed(6)}, ${lon.toFixed(6)}`);
    const actions = element("div", row);
    function move(offset) {
      const next = index + offset;
      [waypoints[next], waypoints[index]] = [waypoints[index], waypoints[next]];
      markEdited();
      renderList(next, offset < 0 ? "Up" : "Down");
    }
    const up = button(actions, "Up", () => move(-1), `Move waypoint ${index + 1} up`);
    const down = button(actions, "Down", () => move(1), `Move waypoint ${index + 1} down`);
    const remove = button(actions, "Delete", () => {
      waypoints.splice(index, 1);
      if (!waypoints.length) draftAnchor = undefined;
      markEdited();
      renderList(Math.min(index, waypoints.length - 1), "Delete");
      if (!waypoints.length) commands.plan.focus();
    }, `Delete waypoint ${index + 1}`);
    up.disabled = index === 0;
    down.disabled = index === waypoints.length - 1;
    if (index === focusIndex) {
      const target = { Up: up, Down: down, Delete: remove }[focusAction];
      (target.disabled ? remove : target).focus();
    }
  }
}

function markEdited() {
  dirty = true;
  revision++;
  draw();
}

function pointerPosition(event) {
  const { left, top } = canvas.getBoundingClientRect();
  return [event.clientX - left, event.clientY - top];
}

canvas.addEventListener("pointerdown", event => {
  if (inGoto()) return;
  if (!state || drag || event.button !== 0) return;
  const [x, y] = pointerPosition(event);
  const { point } = view();
  let nearest = 17;
  drag = { id: event.pointerId, x, y, index: -1, moved: false, anchor: state.anchor };
  waypoints.forEach((waypoint, index) => {
    const [px, py] = point(waypoint);
    const distance = Math.hypot(px - x, py - y);
    if (distance >= nearest) return;
    nearest = distance;
    Object.assign(drag, { index, dx: px - x, dy: py - y });
  });
  canvas.setPointerCapture(event.pointerId);
});
canvas.addEventListener("click", event => {
  if (!inGoto() || !gotoState?.position || gotoState.active || gotoStarting || gotoStopping) return;
  const [x, y] = pointerPosition(event);
  gotoTarget = view().geo(x, y);
  confirmReal.checked = false;
  gotoError = "";
  renderGoto();
});

canvas.addEventListener("pointermove", event => {
  if (drag?.id !== event.pointerId) return;
  const [x, y] = pointerPosition(event);
  drag.moved ||= Math.hypot(x - drag.x, y - drag.y) >= 4;
  if (drag.index < 0 || !drag.moved) return;
  const { width, height, geo } = view();
  waypoints[drag.index] = geo(Math.max(0, Math.min(width, x + drag.dx)), Math.max(0, Math.min(height, y + drag.dy)));
  markEdited();
});

canvas.addEventListener("pointerup", event => {
  if (drag?.id !== event.pointerId) return;
  const [x, y] = pointerPosition(event);
  const { width, height, geo } = view();
  if (drag.index < 0 && !drag.moved && Math.hypot(x - drag.x, y - drag.y) < 4 &&
      x >= 0 && x < width && y >= 0 && y < height) {
    if (waypoints.length < 50) {
      draftAnchor ??= drag.anchor;
      waypoints.push(geo(x, y));
      commandError = "";
      markEdited();
    } else commandError = "A plan can contain up to 50 waypoints.";
    updateMessage();
  }
  drag = undefined;
  renderList();
});
canvas.addEventListener("lostpointercapture", () => {
  if (!drag) return;
  drag = undefined;
  renderList();
});
for (const input of [radius, speed]) input.addEventListener("input", markEdited);

function updateMessage() {
  message.textContent = [commandError, pollError].filter(Boolean).join(" ");
}

function update(next) {
  state = next;
  if (!dirty && !drag && (radius.valueAsNumber !== next.arrival_radius_m || speed.valueAsNumber !== next.speed_limit ||
      JSON.stringify(waypoints) !== JSON.stringify(next.waypoints))) {
    waypoints = next.waypoints.slice();
    radius.value = next.arrival_radius_m;
    speed.value = next.speed_limit;
    renderList();
  }
  const unit = (value, suffix) => Number.isFinite(value) ? `${value.toFixed(1)} ${suffix}` : "—";
  for (const key of ["status", "waypoint_index", "mode", "motor_output"]) fields[key].textContent = String(next[key]);
  fields.distance_to_waypoint_m.textContent = unit(next.distance_to_waypoint_m, "m");
  fields.position_sigma_m.textContent = unit(next.position_sigma_m, "m");
  fields.elapsed_s.textContent = unit(next.elapsed_s, "s");
  draw();
}

async function request(url, options) {
  const response = await fetch(url, { cache: "no-store", ...options });
  if (response.ok) return response.json();
  const error = await response.text();
  if (response.headers.get("content-type")?.includes("application/json")) {
    throw new Error(JSON.parse(error).error || `HTTP ${response.status}`);
  }
  throw new Error(error || `HTTP ${response.status}`);
}

async function send(action) {
  if (sending || (action === "plan" && (!radius.reportValidity() || !speed.reportValidity()))) return;
  const sentRevision = revision;
  const body = action === "plan" ? {
    anchor: draftAnchor ?? state?.anchor,
    waypoints, arrival_radius_m: radius.valueAsNumber, speed_limit: speed.valueAsNumber,
  } : undefined;
  sending = true;
  pollRequest?.abort();
  for (const control of Object.values(commands)) control.disabled = true;
  commandError = "";
  updateMessage();
  try {
    const next = await request(api + action, {
      method: "POST",
      headers: { "Content-Type": "application/json", "X-Pilot-Password": document.querySelector("#password").value },
      body: JSON.stringify(body),
    });
    if (action === "plan" && sentRevision === revision) {
      dirty = false;
      draftAnchor = undefined;
    }
    update(next);
    pollError = "";
  } catch (error) {
    commandError = error.message;
  } finally {
    sending = false;
    for (const control of Object.values(commands)) control.disabled = false;
    updateMessage();
  }
}

async function poll() {
  if (sending || pollRequest) return;
  const requestController = new AbortController();
  pollRequest = requestController;
  try {
    const next = await request(api + "state", { signal: requestController.signal });
    if (requestController.signal.aborted) return;
    update(next);
    pollError = "";
  } catch (error) {
    if (!requestController.signal.aborted) pollError = error.message;
  } finally {
    if (pollRequest === requestController) pollRequest = undefined;
    updateMessage();
  }
}

function setPolling(active) {
  if (!active) {
    clearInterval(pollTimer);
    pollTimer = undefined;
    pollRequest?.abort();
    pollRequest = undefined;
    return;
  }
  if (pollTimer !== undefined) return;
  overviewRequest ??= request("/api/gcs/overview").then(overview => {
    offlineTiles = overview.offline_tiles === true;
    draw();
  }).catch(() => { overviewRequest = undefined; });
  pollTimer = setInterval(poll, 500);
  void poll();
  draw();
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
  setPolling(shown && !inGoto());
  if (shown && inGoto()) {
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

mode.addEventListener("change", () => {
  const goto = inGoto();
  banner.hidden = readings.hidden = editor.hidden = goto;
  gotoReadings.hidden = gotoEditor.hidden = gotoStop.hidden = !goto;
  toolbar.classList.toggle("automation-driving", goto);
  mapTitle.textContent = goto ? "Go-to-point map" : "Waypoint map";
  mapHelp.textContent = goto ? "Tap or click the map to set a target." :
    "Tap or click the map to add a waypoint. Drag a numbered marker to move it.";
  canvas.setAttribute("aria-label", goto ? "Boat position and Go-to-point target" : "Map of the virtual vessel and its waypoints");
  confirmReal.checked = false;
  updatePolling();
  renderGoto();
});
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

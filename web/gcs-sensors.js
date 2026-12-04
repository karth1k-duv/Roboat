import { gcsRequest } from "/gcs-client.js";
import { attachCameraImage } from "/dashboard.js";

const $ = selector => document.querySelector(selector);
const cells = $("#gcs-pilot-telemetry");
const sensors = $("[data-gcs-sensors]");
const settings = $("#gcs-settings-extra");
const map = $("#gcs-map");
const originalMap = $("#gate-map");
const unitKey = "roboat.gcs.speed-units";
const cameraKey = "roboat.gcs.camera";
const available = (value, suffix = "", places = 1) =>
  Number.isFinite(value) ? value.toFixed(places) + suffix : "Unavailable";
const list = (parent, entries) => {
  parent.replaceChildren();
  for (const [term, value] of entries) {
    const pair = document.createElement("div");
    const title = document.createElement("dt");
    const detail = document.createElement("dd");
    title.textContent = term;
    detail.textContent = value;
    pair.append(title, detail);
    parent.append(pair);
  }
};

let overview = {};
let cameras = [];
let status = {};
let latency = null;
let looking = false;
let activeTab = "pilot";
let zoom = 17;
// Points at or before this capture time are hidden after "Clear track".
let trackSince = Number(sessionStorage.getItem("roboat.gps-track-since")) || 0;
const tiles = new Map();

map.insertAdjacentHTML("afterbegin", '<div class="gcs-map-options"><button type="button" data-layer="local" aria-pressed="true">Local Sensor View</button><button type="button" data-layer="gps" aria-pressed="false">GPS map</button></div>');
map.insertAdjacentHTML("beforeend", '<div data-geo hidden><div class="gcs-map-options"><label>Map zoom <input type="range" data-zoom min="12" max="22" value="17"></label><button type="button" data-clear-track>Clear track</button></div><canvas data-track role="img" aria-label="GPS position history and horizontal uncertainty"></canvas><p data-map-message role="status"></p></div>');
const geo = $("[data-geo]");
const canvas = $("[data-track]");
for (const button of map.querySelectorAll("[data-layer]")) {
  button.addEventListener("click", () => {
    const geographic = button.dataset.layer === "gps";
    originalMap.hidden = geographic;
    geo.hidden = !geographic;
    for (const mode of map.querySelectorAll("[data-layer]")) mode.setAttribute("aria-pressed", String(mode === button));
    if (geographic) draw();
    else window.dispatchEvent(new Event("resize"));
  });
}
$("[data-zoom]").addEventListener("input", event => {
  zoom = Number(event.target.value);
  draw();
});
$("[data-clear-track]").addEventListener("click", () => {
  trackSince = (overview.track || []).at(-1)?.timestamp || Date.now() / 1000;
  sessionStorage.setItem("roboat.gps-track-since", String(trackSince));
  draw();
});
new ResizeObserver(draw).observe(canvas);

cells.innerHTML = '<h3>Navigation and system</h3><dl class="gcs-data-list" data-pilot-readings></dl>';
sensors.innerHTML = '<div class="gcs-camera-cards" data-camera-cards></div><div class="gcs-sensor-grid" data-sensor-cards></div>';
settings.innerHTML = '<div class="gcs-preferences"><label>Speed units <select id="gcs-speed-unit"><option value="mph">mph</option><option value="metric">m/s</option></select></label><label>Preferred preview <select id="gcs-camera-preference"><option value="">All configured cameras</option></select></label></div><dl class="gcs-data-list" data-station-details></dl>';
const cameraSelect = $("#gcs-camera-preference");
const speedSelect = $("#gcs-speed-unit");

function preference(key, value) {
  try {
    if (value !== undefined) localStorage.setItem(key, value);
    return localStorage.getItem(key);
  } catch {
    return null;
  }
}
speedSelect.value = preference(unitKey) === "metric" ? "metric" : "mph";
speedSelect.addEventListener("change", () => { preference(unitKey, speedSelect.value); render(); });
cameraSelect.addEventListener("change", () => { preference(cameraKey, cameraSelect.value); selectPreview(); });
function selectPreview() {
  const wanted = cameraSelect.value;
  for (const card of document.querySelectorAll(".camera-grid figure")) {
    card.hidden = Boolean(wanted && card.dataset.cameraUrl !== wanted);
  }
}
new MutationObserver(() => { labelPreviews(); selectPreview(); })
  .observe($(".camera-grid"), { childList: true });

function labelPreviews() {
  for (const figure of document.querySelectorAll(".camera-grid figure")) {
    const record = cameras.find(camera => camera.url === figure.dataset.cameraUrl);
    if (!record) continue;
    const image = figure.querySelector("img");
    const label = figure.querySelector("figcaption");
    figure.dataset.cameraName = record.name;
    if (image && record.online) image.alt = record.name;
    if (label && !label.textContent.startsWith(record.name)) {
      label.textContent = record.name + (record.online ? "" : " · No signal");
    }
  }
}

const captureTime = new Intl.DateTimeFormat(undefined, {
  hour: "numeric", minute: "2-digit", second: "2-digit", fractionalSecondDigits: 3,
});
const timeSources = {
  host_receive: "Host receive time",
  file_mtime: "Host file write time",
};

function cameraView(camera) {
  const figure = document.createElement("figure");
  const image = document.createElement("img");
  const caption = document.createElement("figcaption");
  const details = document.createElement("dl");
  image.alt = camera.name;
  figure.append(image, caption, details);
  const setActive = attachCameraImage(image, camera.url, camera.stream_url);
  return {
    figure,
    setActive,
    update(record) {
      const timestamp = Number.isFinite(record.capture_seconds)
        ? captureTime.format(new Date(record.capture_seconds * 1000)) : "Time unavailable";
      const source = timeSources[record.timestamp_source] || "Time source unavailable";
      const state = record.valid ? "Available" : record.online ? "Stale" : "Unavailable";
      caption.textContent = [
        record.kind === "depth" ? "Depth" : "RGB", state,
        `${timestamp} (${source})`, `Age ${available(record.age_seconds, " s", 3)}`,
      ].join(" · ");
      list(details, [
        ["Capture rate", available(record.capture_fps, " fps")],
        ["Preview rate", available(record.preview_fps, " fps")],
        ["MJPEG rate", available(record.stream_fps, " fps")],
        ...(record.network_address ? [["PoE address", record.network_address]] : []),
        ["Dropped frames", available(record.dropped_frames, "", 0)],
        ["Capture errors", available(record.read_failures + record.open_failures + record.encode_failures, "", 0)],
        ["Calibration", "Unverified"],
        ...(record.depth ? [["Depth", record.depth.reason]] : []),
        ...(record.kind === "depth" ? [
          ["Center distance", available(record.center_depth_m, " m", 2)],
          ["Valid depth", available(Number.isFinite(record.valid_fraction) ? record.valid_fraction * 100 : null, "%")],
        ] : []),
      ]);
    },
  };
}

export function mountCameraCards(container, isVisible, showInventory = false) {
  const views = new Map();
  let signature;
  function update() {
    const visible = !document.hidden && isVisible();
    if (!visible) {
      for (const view of views.values()) view.setActive(false);
      return;
    }
    const next = JSON.stringify(cameras.map(({url, stream_url, name, kind}) => [url, stream_url, name, kind]));
    if (signature !== next) {
      for (const view of views.values()) view.setActive(false);
      views.clear();
      container.replaceChildren();
      signature = next;
      const oak = cameras.find(camera => camera.url === "/api/camera/oak.jpg");
      for (const camera of cameras.filter(camera => !oak || camera.kind !== "depth")) {
        const article = document.createElement("article");
        article.className = "gcs-sensor-card";
        const heading = document.createElement("h3");
        heading.textContent = camera.name;
        article.append(heading);
        const feeds = camera === oak ? [camera, ...cameras.filter(item => item.kind === "depth")] : [camera];
        for (const feed of feeds) {
          const view = cameraView(feed);
          views.set(feed.url, view);
          article.append(view.figure);
        }
        container.append(article);
      }
      if (showInventory) {
        if (!cameras.some(camera => camera.url.startsWith("/api/camera/oak"))) {
          card(container, "OAK-D Pro W", [["Configuration", "Shared preview not configured"]], "Unavailable");
        }
        if (!cameras.some(camera => camera.name.startsWith("ZED"))) {
          card(container, "ZED 2i cameras", [["Configuration", "No ZED preview configured for this session"]], "Unavailable");
        }
      } else if (!cameras.length) {
        container.textContent = "No camera previews configured.";
      }
    }
    for (const record of cameras) {
      const view = views.get(record.url);
      view.update(record);
      view.setActive(record.valid === true);
    }
  }
  document.addEventListener("visibilitychange", update);
  document.addEventListener("gcs:tab", update);
  document.addEventListener("gcs:cameras", update);
  return update;
}

mountCameraCards($("[data-camera-cards]"), () => !sensors.closest("[hidden]"), true);

function card(parent, name, details, state) {
  const article = document.createElement("article");
  article.className = "gcs-sensor-card";
  const heading = document.createElement("h3");
  heading.textContent = name;
  const badge = document.createElement("p");
  badge.className = "gcs-sensor-state";
  badge.textContent = state;
  const data = document.createElement("dl");
  list(data, details);
  article.append(heading, badge, data);
  parent.append(article);
}

const latest = kind => overview.lab?.latest?.[kind];
const sourceStatus = kind => overview.lab?.source_status?.[kind];
const sourceBadges = new Map([
  ["live", "Valid"], ["stale", "Stale"], ["invalid", "Invalid"], ["not_fitted", "Not fitted"],
  ["not_configured", "Not configured"], ["waiting", "No data yet"],
]);
const dataOf = record => record?.valid === true ? record.data || {} : {};
function pilotReading(kind, value, unit, places) {
  if (Number.isFinite(value)) return available(value, unit, places);
  const state = sourceStatus(kind)?.state;
  if (kind === "imu" && state === "not_configured" && sourceStatus(kind)?.reason?.startsWith("No IMU adapter")) {
    return "No IMU adapter";
  }
  return state === "live" ? "Unavailable" : sourceBadges.get(state) || "Unavailable";
}
const count = value => Number.isInteger(value) && value >= 0 ? String(value) : "Unavailable";
const disconnected = new Set(["serial_unavailable", "pyserial_missing", "controller_serial_rejected"]);
// Explain the GNSS receiver state without ever treating an invalid or stale record as a fix.
// The recorder adds reason "Stale observation" past the source limit; the receiver reports
// status "stale" when RMC sentences stop arriving.
function gnssState(record) {
  if (!overview.lab) return { label: "Recorder offline", badge: "Unavailable", current: false };
  if (!record) {
    const health = sourceStatus("gps");
    return { label: health?.reason || "Never connected", badge: sourceBadges.get(health?.state) || "Never connected", current: false };
  }
  const data = record.data || {};
  if (record.valid === true) {
    const simulated = overview.lab.simulated === true || data.provenance === "simulated";
    return { label: simulated ? "Simulated fix" : data.fix_quality ? "Valid fix · quality " + data.fix_quality : "Valid GNSS fix",
      badge: simulated ? "Simulated" : "Valid", current: true };
  }
  if (data.reason === "Stale observation" || data.status === "stale") return { label: "Stale · no recent receiver data", badge: "Stale", current: false };
  if (data.status === "no_fix") return { label: "Receiver connected · no fix", badge: "No fix", current: true };
  if (disconnected.has(data.status)) return { label: "Receiver disconnected", badge: "Disconnected", current: false };
  if (data.status === "malformed_rmc") return { label: "Receiver connected · unreadable position report", badge: "No fix", current: true };
  return { label: "Unavailable", badge: "Unavailable", current: false };
}
const inventoryMap = {
  gps: ["u-blox NEO-M9N", "GNSS via USB"],
  imu: ["Inertial measurements", "OAK-D Pro W IMU (DepthAI)"],
  motor: ["Arduino Uno", "Pilot controller feedback"],
  measurements: ["Electrical and motor instruments", "Measured voltage, current, RPM and temperature"],
};
function render() {
  const gps = dataOf(latest("gps")), imu = dataOf(latest("imu"));
  const power = dataOf(latest("measurements")), system = dataOf(latest("system"));
  const speed = speedSelect.value === "metric" ? available(gps.ground_speed_mps, " m/s", 2)
    : available(Number.isFinite(gps.ground_speed_mps) ? gps.ground_speed_mps * 2.236936 : null, " mph", 2);
  const simulated = overview.lab?.simulated === true;
  const gnss = gnssState(latest("gps"));
  const heading = available(gps.course_over_ground_deg, "°");
  list($("[data-pilot-readings]"), [
    ["Ground speed", speed], ["GPS fix", gnss.label],
    ["Course over ground", heading], ["GPS accuracy", available(gps.horizontal_accuracy_m, " m")],
    ["IMU yaw rate", pilotReading("imu", imu.yaw_rate_dps, "°/s")],
    ["Battery voltage", pilotReading("measurements", power.voltage_v, " V", 2)],
    ["CPU activity", available(system.cpu_percent, "%", 0)], ["GPU activity", available(system.gpu_percent, "%", 0)],
    ["Browser round trip", available(latency, " ms", 0)], ["Data source", simulated ? "Simulation" : overview.lab ? "Live observations" : "Recorder offline"],
  ]);
  if (activeTab === "sensors") {
    const container = $("[data-sensor-cards]");
    container.replaceChildren();
    for (const [kind, [title, meaning]] of Object.entries(inventoryMap)) {
      const record = latest(kind);
      const data = dataOf(record);
      const health = sourceStatus(kind);
      const timestamp = record?.capture_seconds;
      const details = [
        ["Stream", meaning], ["Source", record?.source || "Unavailable"], ["Sample rate", available(record?.rate_hz, " Hz")],
        ["Timestamp", Number.isFinite(timestamp) ? new Date(timestamp * 1000).toLocaleTimeString() : "Unavailable"],
        ["Data age", available(record?.age_seconds, " s")],
        ["Status", health?.reason ?? (data.status || record?.data?.reason || (health?.state === "live" ? "Valid" : "Unavailable"))],
        ["Error count", available(record?.error_count, "", 0)], ["Recording", overview.lab?.active?.sources?.includes(kind) ? "Selected" : "Idle or unselected"],
      ];
      let state = record?.valid && data.provenance === "simulated" ? "Simulated"
        : sourceBadges.get(health?.state) || (record?.valid ? "Valid" : "Unavailable");
      if (kind === "gps") {
        // Receiver diagnostics stay visible indoors; position and speed only come from valid fixes.
        const gnss = gnssState(record), raw = gnss.current ? record.data || {} : {};
        details.splice(5, 1, ["Receiver status", gnss.label],
          ["Satellites used", count(raw.satellites)], ["Satellites in view", count(raw.satellites_in_view)]);
        state = gnss.badge;
      }
      card(container, title, details, state);
    }
    card(container, "FLIR thermal", [["Interface", "Pending validation"]], "Unavailable");
    card(container, "Simrad radar", [["Interface", "Pending validation"]], "Unavailable");
  }
  if (activeTab === "settings") {
    const motors = overview.lab?.motors?.map(item => item.id).join(", ");
    list($("[data-station-details]"), [
      ["Pilot endpoint", location.host], ["Operating mode", status.simulated ? "Simulation" : status.online ? "Real time" : "Unknown"],
      ["Motor identities", motors || "Unavailable"], ["Offline map tiles", overview.offline_tiles ? "Configured" : "Unavailable"],
      ["Experiment archive", "Jetson recorder · run ID and checksum manifest"],
      ["Control binding scope", "Keyboard and Xbox settings are stored in this browser"],
    ]);
  }
  if (!geo.hidden) draw();
}

function mercator(lat, lon, z) {
  const radians = Math.max(-85.0511, Math.min(85.0511, lat)) * Math.PI / 180;
  const n = 256 * 2 ** z;
  return [(lon + 180) / 360 * n, (1 - Math.asinh(Math.tan(radians)) / Math.PI) / 2 * n];
}

function tile(z, x, y) {
  const n = 2 ** z;
  if (y < 0 || y >= n) return null;
  const path = "/tiles/" + z + "/" + ((x % n + n) % n) + "/" + y + ".png";
  if (!tiles.has(path)) {
    if (tiles.size >= 32) tiles.delete(tiles.keys().next().value);
    const img = new Image();
    img.onload = draw;
    img.src = path;
    tiles.set(path, img);
  }
  return tiles.get(path);
}

function draw() {
  if (geo.hidden || canvas.clientWidth < 100) return;
  const width = canvas.clientWidth || 500;
  const height = canvas.clientHeight || 300;
  const ratio = Math.min(window.devicePixelRatio || 1, 2);
  canvas.width = width * ratio;
  canvas.height = height * ratio;
  const ctx = canvas.getContext("2d");
  if (!ctx) return;
  ctx.scale(ratio, ratio);
  ctx.fillStyle = "#152a34";
  ctx.fillRect(0, 0, width, height);
  const gps = dataOf(latest("gps"));
  const fullTrack = overview.track || [];
  const kept = fullTrack.filter(point => point.timestamp > trackSince);
  // Keep the current position visible even right after clearing.
  const track = kept.length ? kept : fullTrack.slice(-1);
  const last = track.at(-1);
  const note = $("[data-map-message]");
  if (!last) {
    const gnss = gnssState(latest("gps"));
    note.textContent = !overview.lab ? "GPS map unavailable · recorder offline."
      : gnss.badge === "No fix" ? gnss.label + " · waiting for a position fix."
      : gnss.current ? "Waiting for a position fix." : "GPS " + gnss.label.toLowerCase() + ".";
    return;
  }
  const [x, y] = mercator(last.lat, last.lon, zoom);
  const left = x - width / 2, top = y - height / 2;
  if (overview.offline_tiles) {
    for (let tx = Math.floor(left / 256); tx <= Math.floor((left + width) / 256); tx++) {
      for (let ty = Math.floor(top / 256); ty <= Math.floor((top + height) / 256); ty++) {
        const img = tile(zoom, tx, ty);
        if (img?.complete && img.naturalWidth) ctx.drawImage(img, tx * 256 - left, ty * 256 - top, 256, 256);
      }
    }
  }
  const canvasPoint = ({ lat, lon }) => {
    const [px, py] = mercator(lat, lon, zoom);
    const world = 256 * 2 ** zoom;
    const dx = ((px - x + world * 1.5) % world) - world / 2;
    return [width / 2 + dx, py - top];
  };
  // Older segments fade so the latest movement stands out.
  ctx.lineWidth = 3;
  ctx.lineCap = "round";
  for (let index = 1; index < track.length; index++) {
    const [ax, ay] = canvasPoint(track[index - 1]);
    const [bx, by] = canvasPoint(track[index]);
    ctx.strokeStyle = `rgba(114, 217, 196, ${0.2 + 0.8 * index / (track.length - 1)})`;
    ctx.beginPath();
    ctx.moveTo(ax, ay);
    ctx.lineTo(bx, by);
    ctx.stroke();
  }
  if (track.length > 1) {
    const [sx, sy] = canvasPoint(track[0]);
    ctx.fillStyle = "#facb8d";
    ctx.beginPath();
    ctx.arc(sx, sy, 4, 0, 2 * Math.PI);
    ctx.fill();
  }
  const metres = (a, b) => {
    const north = (b.lat - a.lat) * 111320;
    const east = (b.lon - a.lon) * 111320 * Math.cos(a.lat * Math.PI / 180);
    return [east, north];
  };
  let travelled = 0;
  for (let index = 1; index < track.length; index++) travelled += Math.hypot(...metres(track[index - 1], track[index]));
  // Course arrow from the last ~10 s of movement, shown once it exceeds GPS jitter.
  const recent = track.filter(point => point.timestamp >= last.timestamp - 10)[0];
  const [east, north] = recent ? metres(recent, last) : [0, 0];
  if (Math.hypot(east, north) >= 2) {
    const angle = Math.atan2(east, north);
    ctx.save();
    ctx.translate(width / 2, height / 2);
    ctx.rotate(angle);
    ctx.fillStyle = "#b5ffec";
    ctx.beginPath();
    ctx.moveTo(0, -22);
    ctx.lineTo(8, -8);
    ctx.lineTo(-8, -8);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }
  if (Number.isFinite(gps.horizontal_accuracy_m) && gps.horizontal_accuracy_m >= 0) {
    const metersPerPixel = 40075016.7 * Math.cos(last.lat * Math.PI / 180) / (256 * 2 ** zoom);
    const radius = Math.min(height * 2, gps.horizontal_accuracy_m / Math.max(.001, metersPerPixel));
    ctx.beginPath();
    ctx.fillStyle = "#72d9c440";
    ctx.arc(width / 2, height / 2, radius, 0, 2 * Math.PI);
    ctx.fill();
  }
  ctx.beginPath();
  ctx.fillStyle = gps.fix ? "#b5ffec" : "#91a8ae";
  ctx.arc(width / 2, height / 2, 5, 0, 2 * Math.PI);
  ctx.fill();
  note.textContent = [
    last.simulated ? "Simulated" : gps.fix ? "GPS fix" : "Last known position",
    last.lat.toFixed(6) + ", " + last.lon.toFixed(6),
    travelled.toFixed(1) + " m since " + (trackSince ? "clear" : "start"),
    overview.offline_tiles ? "Offline tiles" : "Track only",
    Number.isFinite(gps.horizontal_accuracy_m) ? available(gps.horizontal_accuracy_m, " m") + " accuracy" : "Accuracy unavailable",
  ].join(" · ");
}

async function poll() {
  if (looking || document.hidden) return;
  looking = true;
  try {
    const begin = performance.now();
    await gcsRequest("/health");
    latency = performance.now() - begin;
    const results = await Promise.allSettled([
      gcsRequest("/overview"),
      gcsRequest("/cameras"),
    ]);
    overview = results[0].value || {};
    cameras = results[1].value?.cameras || [];
    const options = cameras.map(camera => [camera.name, camera.url]);
    const signature = JSON.stringify(options);
    if (cameraSelect.dataset.signature !== signature) {
      cameraSelect.dataset.signature = signature;
      cameraSelect.replaceChildren(new Option("All configured cameras", ""), ...options.map(([name, url]) => new Option(name, url)));
      const selected = preference(cameraKey);
      if (options.some(([, url]) => url === selected)) cameraSelect.value = selected;
    }
    labelPreviews();
    selectPreview();
  } catch {
    latency = null;
    overview = {};
    cameras = [];
  } finally {
    looking = false;
    document.dispatchEvent(new Event("gcs:cameras"));
    render();
  }
}

document.addEventListener("gcs:tab", event => { activeTab = event.detail.tab; render(); void poll(); });
document.addEventListener("gcs:pilot-status", event => {
  status = event.detail;
  const arming = $("#gcs-arming");
  const actuatorArmed = status.actuator?.armed;
  arming.textContent = status.armed || status.firmware_armed ? "Drive armed" : actuatorArmed ? "Actuator armed" : "Disarmed";
  arming.dataset.armed = String(Boolean(status.armed || status.firmware_armed || actuatorArmed));
});
document.addEventListener("gcs:stream", event => {
  const badge = $("#gcs-recording");
  const { recording, recorder_online: online } = event.detail;
  badge.textContent = !online ? "REC —" : recording ? "REC ON" : "REC OFF";
  badge.dataset.recording = String(Boolean(recording));
});
setInterval(poll, 1500);
void poll();

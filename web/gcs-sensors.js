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
    // Presentation only: numeric readouts get the mono face and a muted unit.
    const reading = /^([-+]?\d[\d.,:]*)(\s.*)?$/.exec(String(value));
    if (reading) {
      detail.className = "gcs-readout";
      detail.append(reading[1]);
      if (reading[2]) detail.append(Object.assign(document.createElement("span"), { className: "gcs-unit", textContent: reading[2] }));
    } else {
      detail.textContent = value;
    }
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
let trackSince = 0;
const tiles = new Map();
const tileFailures = new Map();
const tileRetryMs = 30000;
const baseLayerKey = "roboat.gps-base-layer";
const centreKey = "roboat.gps-map-centre";
const defaultCentre = { lat: 39.774, lon: -86.176 };
const layerNames = { satellite: "Satellite", plain: "Plain", local: "Local tiles" };
let baseLayer = preference(baseLayerKey) || "satellite";
let savedCentre;
try {
  trackSince = Number(sessionStorage.getItem("roboat.gps-track-since")) || 0;
  const saved = JSON.parse(sessionStorage.getItem(centreKey));
  if (Number.isFinite(saved?.lat) && Number.isFinite(saved?.lon)) savedCentre = saved;
} catch {
  // Storage can be unavailable in private or managed browsers.
}
let centre = savedCentre || defaultCentre;
let lastKnownPosition = savedCentre;
let following = true;
let drawPending = false;

map.insertAdjacentHTML("afterbegin", '<div class="gcs-map-options"><button type="button" data-layer="local" aria-pressed="true">Local Sensor View</button><button type="button" data-layer="gps" aria-pressed="false">GPS map</button></div>');
map.insertAdjacentHTML("beforeend", `<div data-geo hidden>
  <div class="gcs-map-options">
    <button type="button" data-base-layer="satellite" aria-pressed="true">Satellite</button>
    <button type="button" data-base-layer="plain" aria-pressed="false">Plain</button>
    <button type="button" data-base-layer="local" aria-pressed="false" hidden>Local tiles</button>
    <button type="button" data-follow-boat aria-pressed="true">Follow boat</button>
    <button type="button" data-zoom-step="-1" aria-label="Zoom out">−</button>
    <label>Map zoom <input type="range" data-zoom min="3" max="20" value="17"></label>
    <button type="button" data-zoom-step="1" aria-label="Zoom in">+</button>
    <button type="button" data-clear-track>Clear track</button>
    <button type="button" data-save-map>Save map for offline</button>
  </div>
  <div class="gcs-track-view">
    <canvas data-track role="img" aria-label="GPS position history and horizontal uncertainty"></canvas>
    <div data-map-attribution hidden>Tiles © Esri — Source: Esri, Maxar, Earthstar Geographics, and the GIS User Community</div>
  </div>
  <p data-map-message role="status"></p>
  <p data-map-save-status role="status" hidden></p>
</div>`);
const geo = $("[data-geo]");
const canvas = $("[data-track]");
const zoomInput = $("[data-zoom]");
const followButton = $("[data-follow-boat]");
const saveMapButton = $("[data-save-map]");
const mapAttribution = $("[data-map-attribution]");
const mapMessage = $("[data-map-message]");
const mapSaveStatus = $("[data-map-save-status]");
const layerButtons = geo.querySelectorAll("[data-base-layer]");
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
for (const button of layerButtons) {
  button.addEventListener("click", () => {
    baseLayer = button.dataset.baseLayer;
    preference(baseLayerKey, baseLayer);
    draw();
  });
}
followButton.addEventListener("click", () => followBoat(!following));
zoomInput.addEventListener("input", () => setZoom(Number(zoomInput.value)));
for (const button of geo.querySelectorAll("[data-zoom-step]")) {
  button.addEventListener("click", () => setZoom(zoom + Number(button.dataset.zoomStep)));
}
$("[data-clear-track]").addEventListener("click", () => {
  trackSince = (overview.track || []).at(-1)?.timestamp || Date.now() / 1000;
  try { sessionStorage.setItem("roboat.gps-track-since", String(trackSince)); } catch { /* Keep the in-memory cutoff. */ }
  draw();
});
saveMapButton.addEventListener("click", saveMap);
new ResizeObserver(draw).observe(canvas);

const pointers = new Map();
let pinch;
const pointerDistance = () => {
  const [a, b] = pointers.values();
  return Math.max(1, Math.hypot(b.x - a.x, b.y - a.y));
};
canvas.style.touchAction = "none";
canvas.addEventListener("pointerdown", event => {
  if (event.button !== 0 || pointers.size === 2) return;
  canvas.setPointerCapture(event.pointerId);
  pointers.set(event.pointerId, { x: event.clientX, y: event.clientY });
  if (pointers.size === 2) pinch = { zoom, distance: pointerDistance() };
});
canvas.addEventListener("pointermove", event => {
  const previous = pointers.get(event.pointerId);
  if (!previous) return;
  const x = event.clientX, y = event.clientY;
  const dx = x - previous.x, dy = y - previous.y;
  if (!dx && !dy) return;
  pointers.set(event.pointerId, { x, y });
  if (pinch) {
    setZoom(pinch.zoom + Math.log2(pointerDistance() / pinch.distance));
    return;
  }
  if (following) followBoat(false);
  const [px, py] = mercator(centre.lat, centre.lon, zoom);
  setCentre(unproject(px - dx, py - dy, zoom));
  draw();
});
for (const name of ["pointerup", "pointercancel", "lostpointercapture"]) {
  canvas.addEventListener(name, event => {
    if (pointers.delete(event.pointerId)) pinch = undefined;
  });
}
canvas.addEventListener("wheel", event => {
  event.preventDefault();
  setZoom(zoom - Math.sign(event.deltaY));
}, { passive: false });
canvas.addEventListener("dblclick", () => setZoom(zoom + 1));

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
        ...(record.capture_profile ? [["Capture profile", record.capture_profile]] : []),
        ...(Number.isFinite(record.usb_speed_mbps) ? [["USB link", available(record.usb_speed_mbps, " Mbps", 0)]] : []),
        ["Capture rate", available(record.capture_fps, " fps")],
        ["Preview rate", available(record.preview_fps, " fps")],
        ["MJPEG rate", available(record.stream_fps, " fps")],
        ...(record.network_address ? [["PoE address", record.network_address]] : []),
        ...(record.fallback_reason ? [["Profile fallback", record.fallback_reason]] : []),
        ["Dropped frames", available(record.dropped_frames, "", 0)],
        ["Capture errors", available(record.read_failures + record.open_failures + record.encode_failures, "", 0)],
        ["Calibration", "Unverified"],
        ...(record.depth ? [["Depth", record.depth.reason]] : []),
        ...(record.kind === "depth" ? [
          ["Center distance", available(record.center_depth_m, " m", 2)],
          ["Nearest distance", available(record.min_m, " m", 2)],
          ["Median distance", available(record.median_m, " m", 2)],
          ["Farthest distance", available(record.max_m, " m", 2)],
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
      // A depth feed named "<camera> depth" shares its color camera's card (OAK and ZED SDK).
      const depthFor = camera => cameras.filter(item => item.kind === "depth" && item.name === `${camera.name} depth`);
      const paired = new Set(cameras.filter(camera => camera.kind !== "depth").flatMap(depthFor));
      for (const camera of cameras.filter(camera => !paired.has(camera))) {
        const article = document.createElement("article");
        article.className = "gcs-sensor-card";
        const heading = document.createElement("h3");
        heading.textContent = camera.name;
        article.append(heading);
        const feeds = camera.kind === "depth" ? [camera] : [camera, ...depthFor(camera)];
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
function unoReadings(uno) {
  const outputs = values => Array.isArray(values) ? values.join(" / ") : "Unavailable";
  return [
    ["Pilot link role", uno?.mode === "monitor" ? "Simulation monitor" : uno?.mode === "drive" ? "Real time drive" : "Unavailable"],
    ["Last reply age", available(uno?.age_seconds, " s", 2)],
    ["Firmware", typeof uno?.firmware_armed === "boolean" ? (uno.firmware_armed ? "Armed" : "Disarmed") : "Unavailable"],
    ["Applied PWM (L / R)", outputs(uno?.applied)],
    ["Applied U92 (L / R)", outputs(uno?.u92_applied)],
    ...(uno?.reason ? [["Connection", uno.reason]] : []),
    ...(uno?.warning ? [["Warning", uno.warning]] : []),
  ];
}

export function renderUnoReadout(node, uno) {
  list(node, [["Arduino Uno", uno?.connected ? "Connected" : "Disconnected"], ...unoReadings(uno)]);
}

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
      if (kind === "motor") {
        card(container, title, [...unoReadings(status.uno), ...details], status.uno?.connected ? "Connected" : "Disconnected");
        continue;
      }
      if (kind === "gps") {
        // Receiver diagnostics stay visible indoors; position and speed only come from valid fixes.
        const gnss = gnssState(record), raw = gnss.current ? record.data || {} : {};
        details.splice(5, 1, ["Receiver status", gnss.label],
          ["Satellites used", count(raw.satellites)], ["Satellites in view", count(raw.satellites_in_view)]);
        state = gnss.badge;
      }
      card(container, title, details, state);
    }
    for (const imu of overview.zed_imus || []) {
      const gyro = imu.angular_velocity_dps;
      card(container, imu.name, [
        ["Sample rate", available(imu.measured_rate_hz, " Hz")],
        ["Data age", available(imu.age_seconds, " s", 2)],
        ["Acceleration |a|", available(imu.acceleration_magnitude_mps2, " m/s²", 2)],
        ["Gyro X / Y / Z", gyro ? gyro.map(value => available(value, " °/s")).join(" / ") : "Unavailable"],
        ["IMU temperature", available(imu.imu_temperature_c, " °C")],
      ], imu.valid ? "Available" : imu.state === "stale" ? "Stale" : "Unavailable");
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

function unproject(x, y, z) {
  const world = 256 * 2 ** z;
  const lon = ((x % world + world) % world) / world * 360 - 180;
  const radians = Math.PI * (1 - 2 * Math.max(0, Math.min(1, y / world)));
  const lat = Math.atan(Math.sinh(radians)) * 180 / Math.PI;
  return { lat, lon };
}

function setCentre(position) {
  if (centre.lat === position.lat && centre.lon === position.lon) return;
  centre = { lat: position.lat, lon: position.lon };
  try { sessionStorage.setItem(centreKey, JSON.stringify(centre)); } catch { /* Keep the in-memory centre. */ }
}

function setZoom(z) {
  zoom = Math.max(3, Math.min(20, Math.round(z)));
  zoomInput.value = String(zoom);
  draw();
}

function followBoat(on) {
  following = on;
  followButton.setAttribute("aria-pressed", String(on));
  const last = overview.track?.at(-1);
  if (on && last) setCentre(last);
  draw();
}

function hasFix(record, point) {
  return record?.valid === true && point && point.timestamp === record.capture_seconds;
}

async function saveMap() {
  mapSaveStatus.hidden = false;
  const pw = $("#password")?.value.trim();
  if (!pw) {
    mapSaveStatus.textContent = "Enter the pilot password on the Pilot tab to save the map.";
    return;
  }
  saveMapButton.disabled = true;
  mapSaveStatus.textContent = "Starting map save…";
  try {
    const position = following && hasFix(overview.pilot_gps ?? latest("gps"), overview.track?.at(-1)) ? {} : centre;
    const response = await fetch("/api/gcs/tiles/prefetch", {
      method: "POST",
      headers: { "Content-Type": "application/json", "X-Pilot-Password": pw },
      body: JSON.stringify(position),
      cache: "no-store", credentials: "same-origin", mode: "same-origin", signal: AbortSignal.timeout(4000),
    });
    let progress = await response.json();
    if (!response.ok) throw new Error(progress.error || "Unable to save the map.");
    while (progress.state === "running") {
      const { done, total, fetched, cached, failed } = progress;
      mapSaveStatus.textContent = `Saving map: ${done}/${total} tiles (fetched ${fetched}, already cached ${cached}, failed ${failed})`;
      await new Promise(resolve => setTimeout(resolve, 1000));
      progress = await gcsRequest("/tiles/prefetch");
    }
    const { tiles: cached, bytes } = progress.cache;
    mapSaveStatus.textContent = `${progress.message} ${cached} tiles cached (${(bytes / 1e6).toFixed(1)} MB)`;
  } catch (error) {
    mapSaveStatus.textContent = error.message;
  } finally {
    saveMapButton.disabled = false;
  }
}

function tilePath(layer, z, x, y) {
  const n = 2 ** z;
  if (y < 0 || y >= n) return null;
  const key = `${z}/${(x % n + n) % n}/${y}`;
  return layer === "satellite" ? `/api/gcs/tiles/sat/${key}.jpg` : `/tiles/${key}.png`;
}

function tile(path) {
  if (!path || tileFailures.has(path)) return null;
  const cached = tiles.get(path);
  if (cached) {
    tiles.delete(path);
    tiles.set(path, cached);
    return cached;
  }
  if (tiles.size >= 150) tiles.delete(tiles.keys().next().value);
  const img = new Image();
  img.onload = draw;
  img.onerror = () => {
    if (tiles.get(path) === img) tiles.delete(path);
    tileFailures.set(path, performance.now() + tileRetryMs);
    draw();
  };
  tiles.set(path, img);
  img.src = path;
  return img;
}

function draw() {
  if (drawPending) return;
  drawPending = true;
  requestAnimationFrame(() => {
    drawPending = false;
    drawMap();
  });
}

function drawMap() {
  const width = canvas.clientWidth, height = canvas.clientHeight;
  if (geo.hidden || !width || !height) return;
  const ratio = Math.min(window.devicePixelRatio || 1, 2);
  const pixelsWide = Math.round(width * ratio), pixelsHigh = Math.round(height * ratio);
  if (canvas.width !== pixelsWide) canvas.width = pixelsWide;
  if (canvas.height !== pixelsHigh) canvas.height = pixelsHigh;
  const ctx = canvas.getContext("2d");
  if (!ctx) return;
  ctx.setTransform(pixelsWide / width, 0, 0, pixelsHigh / height, 0, 0);
  ctx.fillStyle = "#1c1c1c";
  ctx.fillRect(0, 0, width, height);
  const receiver = overview.pilot_gps ?? latest("gps");
  const fullTrack = overview.track || [];
  const kept = fullTrack.filter(point => point.timestamp > trackSince);
  // Keep the current position visible even right after clearing.
  const track = kept.length ? kept : fullTrack.slice(-1);
  const last = track.at(-1);
  const fix = hasFix(receiver, last);
  const gps = fix ? dataOf(receiver) : {};
  if (last) {
    lastKnownPosition = last;
    if (following) setCentre(last);
  }

  const layer = (baseLayer === "satellite" && overview.satellite_tiles) ||
    (baseLayer === "local" && overview.offline_tiles) ? baseLayer : "plain";
  for (const button of layerButtons) {
    const name = button.dataset.baseLayer;
    button.hidden = name === "local" && !overview.offline_tiles;
    button.setAttribute("aria-pressed", String(name === layer));
  }
  mapAttribution.hidden = layer !== "satellite";
  const [x, y] = mercator(centre.lat, centre.lon, zoom);
  const left = x - width / 2, top = y - height / 2;
  const now = performance.now();
  for (const [path, until] of tileFailures) {
    if (until <= now) tileFailures.delete(path);
  }
  let satelliteMissing = false;
  if (layer !== "plain") {
    for (let tx = Math.floor(left / 256); tx < Math.ceil((left + width) / 256); tx++) {
      for (let ty = Math.floor(top / 256); ty < Math.ceil((top + height) / 256); ty++) {
        const path = tilePath(layer, zoom, tx, ty);
        const img = tile(path);
        const dx = tx * 256 - left, dy = ty * 256 - top;
        if (img?.naturalWidth) {
          ctx.drawImage(img, dx, dy, 256, 256);
        } else {
          if (layer === "satellite" && tileFailures.has(path)) satelliteMissing = true;
          const px = Math.floor(tx / 2), py = Math.floor(ty / 2);
          const parent = tiles.get(tilePath(layer, zoom - 1, px, py));
          if (parent?.naturalWidth) {
            const halfWidth = parent.naturalWidth / 2, halfHeight = parent.naturalHeight / 2;
            ctx.drawImage(parent, (tx - 2 * px) * halfWidth, (ty - 2 * py) * halfHeight,
              halfWidth, halfHeight, dx, dy, 256, 256);
          }
        }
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
    ctx.strokeStyle = `rgba(196, 156, 77, ${0.2 + 0.8 * index / (track.length - 1)})`;
    ctx.beginPath();
    ctx.moveTo(ax, ay);
    ctx.lineTo(bx, by);
    ctx.stroke();
  }
  if (track.length > 1) {
    const [sx, sy] = canvasPoint(track[0]);
    ctx.fillStyle = "#e9ce98";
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
  if (last) {
    const [bx, by] = canvasPoint(last);
    if (Number.isFinite(gps.horizontal_accuracy_m) && gps.horizontal_accuracy_m >= 0) {
      const metersPerPixel = 40075016.7 * Math.cos(last.lat * Math.PI / 180) / (256 * 2 ** zoom);
      const radius = Math.min(height * 2, gps.horizontal_accuracy_m / Math.max(.001, metersPerPixel));
      ctx.beginPath();
      ctx.fillStyle = "#c49c4d40";
      ctx.arc(bx, by, radius, 0, 2 * Math.PI);
      ctx.fill();
    }
    // Use the recent displacement once it exceeds GPS jitter if course is unavailable.
    const recent = track.find(point => point.timestamp >= last.timestamp - 10);
    const [east, north] = metres(recent, last);
    let angle;
    if (Number.isFinite(gps.heading_deg)) {
      angle = gps.heading_deg * Math.PI / 180;
    } else if (Number.isFinite(gps.course_over_ground_deg) && gps.ground_speed_mps >= 0.3) {
      angle = gps.course_over_ground_deg * Math.PI / 180;
    } else if (Math.hypot(east, north) >= 2) {
      angle = Math.atan2(east, north);
    }
    ctx.save();
    ctx.translate(bx, by);
    ctx.beginPath();
    if (angle === undefined) {
      ctx.arc(0, 0, 5, 0, 2 * Math.PI);
    } else {
      ctx.rotate(angle);
      ctx.moveTo(0, -13);
      ctx.lineTo(9, 10);
      ctx.lineTo(0, 6);
      ctx.lineTo(-9, 10);
      ctx.closePath();
    }
    ctx.fillStyle = fix ? "#eed982" : "#a39e93";
    ctx.strokeStyle = "#000000";
    ctx.lineWidth = 2;
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }
  const coordinates = point => `${point.lat.toFixed(6)}, ${point.lon.toFixed(6)}`;
  const message = fix ? [last.simulated ? "Simulated" : "GPS fix", coordinates(last)] : [
    "No GPS fix", gnssState(receiver).label,
    lastKnownPosition ? "showing last known position " + coordinates(lastKnownPosition)
      : "showing default location (Purdue Indianapolis)",
  ];
  if (last) message.push(travelled.toFixed(1) + " m since " + (trackSince ? "clear" : "start"));
  if (fix) message.push(Number.isFinite(gps.horizontal_accuracy_m)
    ? available(gps.horizontal_accuracy_m, " m") + " accuracy" : "Accuracy unavailable");
  message.push(layerNames[layer]);
  if (satelliteMissing) message.push("satellite unavailable offline");
  mapMessage.textContent = message.join(" · ");
}

async function poll() {
  if (looking || document.hidden) return;
  looking = true;
  try {
    const begin = performance.now();
    const [healthResult, overviewResult, cameraResult] = await Promise.allSettled([
      gcsRequest("/health").then(() => performance.now() - begin),
      gcsRequest("/overview"),
      gcsRequest("/cameras"),
    ]);
    latency = healthResult.value ?? null;
    overview = overviewResult.value || {};
    cameras = cameraResult.value?.cameras || cameras;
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
  } finally {
    looking = false;
    document.dispatchEvent(new Event("gcs:cameras"));
    render();
  }
}

document.addEventListener("gcs:tab", event => { activeTab = event.detail.tab; render(); void poll(); });
document.addEventListener("gcs:pilot-status", event => {
  status = event.detail || {};
  const arming = $("#gcs-arming");
  const actuatorArmed = status.actuator?.armed;
  arming.textContent = status.armed || status.firmware_armed ? "Drive armed" : actuatorArmed ? "Servo armed" : "Disarmed";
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

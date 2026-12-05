const panel = document.querySelector("#gcs-sensor-settings");
const settingsTab = document.querySelector("#gcs-settings");
const endpoint = "/api/gcs/sensor-settings";

const range = (first, last) => Array.from({ length: last - first + 1 }, (_, i) => i + first);
const rate = (field, label, values, unit) => [field, label, values, value => `${value} ${unit}`];
const fps = value => `${value} fps`;
const hz = value => `${value} Hz`;
const profile = value => value.replace("x", "×").replace("@", " @ ") + " fps";
const zedProfiles = ["HD720@60", "HD720@30", "VGA@100", "VGA@60", "VGA@30", "VGA@15"];
const cameraFields = profiles => [
  ["profile", "Capture profile", profiles, profile],
  rate("preview_fps", "Preview limit", range(5, 30), "fps"),
];
const rows = [
  ["zed1", "ZED front", cameraFields(zedProfiles)],
  ["zed2", "ZED rear", cameraFields(zedProfiles)],
  ["oak_color", "OAK color", cameraFields(["1280x800@60", "1280x800@30", "640x400@60", "640x400@30"])],
  ["oak_depth", "OAK depth", [rate("fps", "Capture rate", [60, 30, 15, 5], "fps")]],
  ["oak_imu", "OAK IMU", [rate("rate", "Sample rate", [400, 200, 100, 50, 25], "Hz")]],
  ["zed_imu", "ZED IMUs", [rate("publish_hz", "Publish rate", range(1, 50), "Hz")],
    "The cameras stream about 400 Hz. This setting controls how often Ground Control receives a window."],
  ["gps", "GPS", [rate("rate_hz", "Navigation rate", [10, 5, 2, 1], "Hz")]],
];

function element(tag, text = "", className = "") {
  const node = document.createElement(tag);
  node.textContent = text;
  if (className) node.className = className;
  return node;
}

function button(label, type = "button") {
  const node = element("button", label, "binding-control");
  node.type = type;
  return node;
}

function liveValue(id, value) {
  if (!value) return "Unavailable";
  if (id === "zed_imu" && value.devices?.length) {
    return value.devices.map(device => {
      const samples = `${Math.round(device.measured_rate_hz)} Hz sampled`;
      return `${device.name.replace(" IMU", "")} · ${device.publish_hz ? hz(device.publish_hz) + " publish · " : ""}${samples}`;
    }).join(" / ");
  }
  if (id === "oak_imu" && value.measured_rate_hz) {
    const { accelerometer, gyroscope } = value.measured_rate_hz;
    if (accelerometer > 0 || gyroscope > 0) return `${Math.round(accelerometer)} / ${Math.round(gyroscope)} Hz accel / gyro`;
  }
  if (id === "gps") {
    return [
      value.rate_hz != null && `${hz(value.rate_hz)} acknowledged`,
      value.observed_rate_hz != null && `${hz(value.observed_rate_hz)} observed`,
    ].filter(Boolean).join(" · ") || "Unavailable";
  }
  const capture = value.capture_profile?.replace(/(\d)x(\d)/, "$1×$2").replace(/@(\d+(?:\.\d+)?)/, " @ $1 fps");
  const preview = value.preview_fps != null ? `${fps(value.preview_fps)} preview` : "";
  const limit = value.preview_limit_fps != null ? `${fps(value.preview_limit_fps)} preview limit` : "";
  const usb = value.usb_speed_mbps;
  return [
    capture,
    value.capture_fps != null && `${fps(value.capture_fps)} measured`,
    preview,
    limit,
    usb != null && `USB\u00a0${usb <= 12 ? 1 : usb <= 480 ? 2 : 3}`,
  ].filter(Boolean).join(" · ") || "Unavailable";
}

const form = element("form", "", "gcs-mount-form gcs-mount-editor");
const status = element("p", "", "gcs-mount-status");
status.setAttribute("role", "status");
const controls = {};
const readouts = {};
for (const [id, label, fields, note] of rows) {
  const group = element("fieldset");
  const row = element("div", "", "gcs-sensor-settings-row");
  const options = element("div", "", "gcs-sensor-settings-controls");
  controls[id] = {};
  for (const [key, caption, values, describe] of fields) {
    const field = element("div", "", "gcs-mount-field");
    const label = element("label");
    const select = element("select");
    for (const value of ["max", ...values]) {
      const option = element("option", value === "max" ? "Max (default)" : describe(value));
      option.value = value;
      select.append(option);
    }
    label.append(element("span", caption), select);
    field.append(label);
    options.append(field);
    controls[id][key] = select;
  }
  const details = element("div", "", "gcs-mount-field");
  const live = element("dl", "", "gcs-mount-meta gcs-sensor-settings-applied");
  const summary = element("dd", "Unavailable");
  const fallback = element("small");
  live.append(element("div"));
  live.firstElementChild.append(element("dt", "Applied"), summary);
  details.append(live, fallback);
  if (note) details.append(element("p", note, "gcs-mount-status"));
  readouts[id] = { summary, fallback };
  row.append(options, details);
  group.append(element("legend", label), row);
  form.append(group);
}

const save = button("Save", "submit");
const reset = button("Reset all to Max");
const reload = button("Reload settings");
const actions = element("div", "", "gcs-mount-actions");
actions.append(save, reset, reload);
form.append(actions);
panel.append(form, status);

const selects = Object.values(controls).flatMap(Object.values);
let version = null;
let dirty = false;
let saving = false;
let refreshing = false;
let conflict = false;
let saveAttempt = 0;

function availability() {
  const disabled = saving || version === null || conflict;
  for (const select of selects) select.disabled = disabled;
  save.disabled = reset.disabled = disabled;
  reload.hidden = !conflict && version !== null;
  reload.disabled = refreshing;
}

function showApplied(applied) {
  for (const [id, { summary, fallback }] of Object.entries(readouts)) {
    summary.textContent = liveValue(id, applied[id]);
    fallback.textContent = applied[id]?.fallback_reason || "";
  }
}

function setRequests(config) {
  for (const [id, fields] of Object.entries(controls)) {
    for (const [key, select] of Object.entries(fields)) select.value = config.settings[id][key];
  }
  version = config.version;
  dirty = conflict = false;
}

async function request(options = {}) {
  const response = await fetch(endpoint, {
    cache: "no-store", credentials: "same-origin", mode: "same-origin",
    signal: AbortSignal.timeout(4000), ...options,
  });
  if (!response.ok) {
    const body = await response.json().catch(() => ({}));
    throw Object.assign(new Error(body.error || "Sensor settings are unavailable."), { status: response.status });
  }
  return response.json();
}

async function refresh(force = false) {
  if (settingsTab.hidden || saving || refreshing) return;
  const attempt = saveAttempt;
  refreshing = true;
  availability();
  try {
    const config = await request();
    if (attempt !== saveAttempt) return;
    if (force || (!dirty && !conflict && config.version !== version)) {
      if (force || version === null) status.textContent = "";
      setRequests(config);
    }
    showApplied(config.applied);
  } catch (error) {
    if (attempt !== saveAttempt) return;
    showApplied({});
    if (force || version === null) status.textContent = error.message;
  } finally {
    refreshing = false;
    availability();
  }
}

form.addEventListener("change", () => {
  dirty = true;
  status.textContent = "";
});
reset.addEventListener("click", () => {
  for (const select of selects) select.value = "max";
  dirty = true;
  status.textContent = "Select Save to apply the defaults.";
});
reload.addEventListener("click", () => refresh(true));
form.addEventListener("submit", async event => {
  event.preventDefault();
  if (save.disabled) return;
  const passwordInput = document.querySelector("#password");
  const password = passwordInput.value.trim();
  if (!password) {
    status.textContent = "Enter the Pilot password to save sensor settings.";
    passwordInput.focus();
    return;
  }
  const settings = Object.fromEntries(Object.entries(controls).map(([id, fields]) => [
    id, Object.fromEntries(Object.entries(fields).map(([key, { value }]) => [
      key, /^\d+$/.test(value) ? Number(value) : value,
    ])),
  ]));
  saving = true;
  saveAttempt += 1;
  status.textContent = "Saving sensor settings…";
  availability();
  try {
    const config = await request({
      method: "PUT",
      headers: { "Content-Type": "application/json", "X-Pilot-Password": password },
      body: JSON.stringify({ version, settings }),
    });
    setRequests(config);
    showApplied(config.applied);
    status.textContent = "Saved. Applied readings update as sensors report.";
  } catch (error) {
    conflict = error.status === 409;
    status.textContent = conflict ? `${error.message} Reload settings before saving.` : error.message;
  } finally {
    saving = false;
    availability();
  }
});

availability();
document.addEventListener("gcs:tab", event => {
  if (event.detail.tab === "settings") refresh();
});
setInterval(refresh, 2000);
refresh();

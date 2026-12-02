"use strict";

const $ = (id) => document.getElementById(id);
const ui = Object.fromEntries([
  "connection", "mode", "configuration", "configuration-detail", "test-type", "motor", "motor-field",
  "notes", "trial-form", "trial-state", "start", "active-trial", "active-id", "active-context",
  "stop-recording", "trial-message", "feedback-status", "requested-left", "requested-right",
  "applied-left", "applied-right", "estimated-current", "acceleration", "rpm", "temperature",
  "refresh-history", "history-message", "history-wrap", "run-rows", "chart-speed", "chart-yaw",
  "comparison-message", "chart-wrap", "chart", "chart-description", "chart-legend", "results-wrap",
  "results-rows",
].map((id) => [id, $(id)]));

const provenance = {
  measured: "Measured",
  estimated: "Estimated",
  simulated: "Simulated",
  controller_feedback: "Controller feedback",
};
const compareColors = ["#82ddcc", "#ebcf8a", "#c7a8f6"];
const compareMarkers = ["●", "■", "◆"];
const chartModes = {
  speed: { title: "Ground speed", unit: "m/s" },
  yaw: { title: "Yaw rate", unit: "°/s" },
};
const disconnectedMessage = "Recorder disconnected. Reconnecting…";
const reports = new Map();
const selected = new Set();
let status = null;
let online = false;
let submitting = false;
let polling = false;
let statusEpoch = 0;
let runs = [];
let historyOnline = false;
let loadingHistory = false;
let chartMode = "speed";

function element(name, text, className) {
  const node = document.createElement(name);
  if (text !== undefined) node.textContent = text;
  if (className) node.className = className;
  return node;
}

function showNotice(node, text, error = false) {
  if (node.textContent !== text) node.textContent = text;
  node.hidden = !text;
  node.dataset.error = String(error);
}

function precision(value, digits = 1) {
  return Number.isFinite(value) ? value.toFixed(digits) : "—";
}

function describeSource(record, assumedSource) {
  if (record?.valid !== true) return "Unavailable";
  if (record.data?.provenance === "simulated" || status?.simulated) return "Simulated";
  return provenance[record.data?.provenance] || assumedSource;
}

function sample(record, field) {
  const value = record?.valid === true ? record.data?.[field] : null;
  return Number.isFinite(value) ? value : null;
}

function accelerationMagnitude(record) {
  const vector = record?.valid === true ? record.data?.acceleration_mps2 : null;
  return Array.isArray(vector) && vector.length === 3 && vector.every(Number.isFinite) ? Math.hypot(...vector) : null;
}

function reading(id, record, field, name, digits) {
  const value = sample(record, field);
  $(id + "-value").textContent = precision(value, digits);
  $(id + "-source").textContent = name + " · " + (
    value === null ? "Unavailable" : describeSource(record, "Measured")
  );
}

function detail(node, value, unit, source) {
  node.textContent = Number.isFinite(value) ? precision(value) + " " + unit + " · " + source : "Unavailable";
}

function renderTelemetry(latest) {
  const { gps, imu, motor, measurements } = latest || {};
  reading("speed", gps, "ground_speed_mps", "GPS", 2);
  reading("yaw", imu, "yaw_rate_dps", "IMU", 1);
  reading("voltage", measurements, "voltage_v", "Power sensor", 2);
  reading("current", measurements, "current_a", "Power sensor", 1);
  ui["feedback-status"].textContent = describeSource(motor, "Controller feedback");
  for (const mode of ["requested", "applied"]) {
    for (const side of ["left", "right"]) {
      ui[mode + "-" + side].textContent = precision(sample(motor, mode + "_" + side + "_pwm"), 0);
    }
  }
  detail(ui["estimated-current"], sample(motor, "estimated_amps_total"), "A", status?.simulated ? "Simulated estimate" : "Estimated");
  detail(ui.acceleration, accelerationMagnitude(imu), "m/s²", describeSource(imu, "Measured"));
  detail(ui.rpm, sample(measurements, "rpm"), "RPM", describeSource(measurements, "Measured"));
  detail(ui.temperature, sample(measurements, "temperature_c"), "°C", describeSource(measurements, "Measured"));
}

function setOptions(select, choices, placeholder) {
  const signature = JSON.stringify(choices);
  if (select.dataset.choices === signature) return;
  const previous = select.value;
  select.dataset.choices = signature;
  select.replaceChildren(new Option(placeholder, ""), ...choices.map(({ id, label }) => new Option(label, id)));
  if (choices.some(({ id }) => id === previous)) select.value = previous;
}

function nameOf(choices, id) {
  return choices?.find((choice) => choice.id === id)?.label || id || "—";
}

function renderTrial() {
  const active = status?.active;
  const configurations = status?.configurations || [];
  const testTypes = status?.test_types || [];
  const motors = status?.motors || [];
  setOptions(ui.configuration, configurations.map(({ id, label }) => ({ id, label })), "Select configuration");
  setOptions(ui["test-type"], testTypes, "Select test type");

  const configuration = configurations.find(({ id }) => id === ui.configuration.value);
  const configurationMotors = configuration?.motors || [];
  ui["configuration-detail"].hidden = !configurationMotors.length;
  ui["configuration-detail"].textContent = [configurationMotors.join(" · "), configuration?.hardware_status].filter(Boolean).join(" — ");
  const individual = ui["test-type"].value === "individual";
  ui["motor-field"].hidden = !individual;
  const diagnosticMotors = configuration?.diagnostic_motors || [];
  setOptions(ui.motor, motors.filter(({ id }) => diagnosticMotors.includes(id)), "Select motor");
  ui.motor.required = individual;

  ui["trial-form"].hidden = Boolean(active);
  ui["active-trial"].hidden = !active;
  ui["trial-state"].textContent = active ? "Recording" : "Idle";
  ui["trial-state"].dataset.recording = String(Boolean(active));
  if (active) {
    ui["active-id"].textContent = active.run_id;
    ui["active-context"].textContent = [
      nameOf(configurations, active.configuration),
      nameOf(testTypes, active.test_type),
      active.motor_id,
    ].filter(Boolean).join(" · ");
  }
  const locked = !online || submitting || Boolean(active);
  ui.configuration.disabled = locked;
  ui["test-type"].disabled = locked;
  ui.notes.disabled = locked;
  ui.motor.disabled = locked || !individual;
  ui.start.disabled = locked || !configuration || !ui["test-type"].value || (individual && !ui.motor.value);
  ui["stop-recording"].disabled = !online || submitting || !active;
}

function renderStatus() {
  ui.connection.dataset.state = online ? "online" : "offline";
  ui.connection.textContent = online ? "Recorder online" : "Recorder offline";
  ui.mode.textContent = !online ? "No live readings" : status.simulated ? "Simulation" : "Live boat";
  ui.mode.dataset.simulated = String(Boolean(online && status?.simulated));
  ui["refresh-history"].disabled = !online || loadingHistory;
  renderTelemetry(online ? status.latest : null);
  renderTrial();
}

async function request(path, options) {
  const response = await fetch(path, {
    cache: "no-store",
    signal: AbortSignal.timeout(5000),
    ...options,
  });
  if (!response.ok) {
    const data = await response.json().catch(() => ({}));
    throw new Error(data.error || "Request failed (" + response.status + ").");
  }
  return response.json();
}

async function pollStatus() {
  if (polling || submitting) return;
  polling = true;
  const epoch = statusEpoch;
  try {
    const next = await request("/api/status");
    if (epoch !== statusEpoch) return;
    const recovered = !online;
    const ended = status?.active && !next.active;
    status = next;
    online = true;
    renderStatus();
    if (next.error) showNotice(ui["trial-message"], next.error, true);
    else if (ui["trial-message"].textContent === disconnectedMessage) showNotice(ui["trial-message"], "");
    if (recovered || ended || !historyOnline) void refreshHistory();
  } catch {
    if (epoch !== statusEpoch) return;
    online = false;
    renderStatus();
    showNotice(ui["trial-message"], disconnectedMessage, true);
  } finally {
    polling = false;
  }
}

async function recordingCommand(action, body) {
  submitting = true;
  statusEpoch += 1;
  renderTrial();
  showNotice(ui["trial-message"], "");
  try {
    status = await request("/api/" + action, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    showNotice(ui["trial-message"], status.error || (action === "stop" ? "Recording saved." : ""), Boolean(status.error));
    if (action === "stop") {
      ui.notes.value = "";
      void refreshHistory();
    }
  } catch (error) {
    showNotice(ui["trial-message"], error.message, true);
    // Re-read state before allowing a retry if a response went missing.
    online = false;
  } finally {
    submitting = false;
    renderStatus();
    if (!online) void pollStatus();
  }
}

function when(value) {
  const date = new Date(value);
  return value && Number.isFinite(date.getTime()) ? date.toLocaleString() : "—";
}

function exportLink(runId, file, name) {
  const link = element("a", name);
  link.href = "/api/runs/" + encodeURIComponent(runId) + "/" + file;
  link.download = runId + "-" + file;
  link.setAttribute("aria-label", "Download " + name + " for " + runId);
  return link;
}

function renderHistory() {
  const rows = document.createDocumentFragment();
  for (const run of runs) {
    const row = element("tr");
    const choiceCell = element("td");
    const label = element("label", undefined, "run-choice");
    const input = element("input");
    input.type = "checkbox";
    input.value = run.run_id;
    input.checked = selected.has(run.run_id);
    input.addEventListener("change", () => selectRun(run.run_id, input));
    const caption = element("span", nameOf(status?.test_types, run.test_type));
    caption.append(element("small", run.run_id));
    label.append(input, caption);
    choiceCell.append(label);

    const configuration = element("td");
    const type = element("span", run.simulated ? "Simulation" : "Live", "type-label");
    type.dataset.simulated = String(run.simulated);
    const configurationName = nameOf(status?.configurations, run.configuration);
    configuration.append(element("div", [configurationName, run.motor_id].filter(Boolean).join(" · ")), type);
    const files = element("td");
    files.append(exportLink(run.run_id, "records.csv", "CSV"), exportLink(run.run_id, "report.json", "JSON"));
    row.append(choiceCell, configuration, element("td", when(run.started_utc)), files);
    rows.append(row);
  }
  ui["run-rows"].replaceChildren(rows);
  ui["history-wrap"].hidden = !runs.length;
  showNotice(ui["history-message"], runs.length ? "" : "No saved recordings.");
}

async function refreshHistory() {
  if (loadingHistory) return;
  loadingHistory = true;
  ui["refresh-history"].disabled = true;
  try {
    const data = await request("/api/runs");
    runs = data.runs;
    historyOnline = true;
    const available = new Set(runs.map(({ run_id: id }) => id));
    for (const id of selected) {
      if (!available.has(id)) selected.delete(id);
    }
    renderHistory();
    renderComparison();
  } catch {
    historyOnline = false;
    showNotice(ui["history-message"], "Could not load run history.", true);
  } finally {
    loadingHistory = false;
    ui["refresh-history"].disabled = !online;
  }
}

function runName(id) {
  const run = runs.find(({ run_id }) => run_id === id);
  const label = nameOf(status?.configurations, run?.configuration);
  return label + (run?.simulated ? " (simulated)" : "") + " · " + id;
}

async function selectRun(id, input) {
  if (!input.checked) {
    selected.delete(id);
    renderComparison();
    return;
  }
  if (selected.size >= 3) {
    input.checked = false;
    showNotice(ui["comparison-message"], "Deselect a run before adding a fourth.", true);
    return;
  }
  selected.add(id);
  renderComparison();
  if (reports.has(id)) return;
  try {
    reports.set(id, await request("/api/runs/" + encodeURIComponent(id) + "/report.json"));
    renderComparison();
  } catch (error) {
    selected.delete(id);
    renderHistory();
    renderComparison();
    showNotice(ui["comparison-message"], error.message, true);
  }
}

function chartPoints(report, key) {
  const series = report.series?.[key];
  return Array.isArray(series) ? series.filter(({ t }) => Number.isFinite(t) && t >= 0) : [];
}

function selectedReports() {
  return Array.from(selected, (id, index) => ({
    id,
    report: reports.get(id),
    color: compareColors[index],
    marker: compareMarkers[index],
  })).filter(({ report }) => report);
}

function renderComparison() {
  const entries = selectedReports();
  ui["chart-speed"].setAttribute("aria-pressed", String(chartMode === "speed"));
  ui["chart-yaw"].setAttribute("aria-pressed", String(chartMode === "yaw"));
  const groups = entries.map((entry) => ({ ...entry, points: chartPoints(entry.report, chartMode) }));
  const withData = groups.filter(({ points }) => points.some(({ value }) => Number.isFinite(value)));

  const rows = entries.map(({ id, report }) => {
    const metrics = report.metrics || {};
    const row = element("tr");
    const name = element("th", runName(id));
    name.scope = "row";
    row.append(name, ...[
      metrics.peak_speed_mps, metrics.mean_speed_mps, metrics.sustained_speed_mps, metrics.peak_yaw_rate_dps,
    ].map((value) => element("td", precision(value, 2))));
    return row;
  });
  ui["results-rows"].replaceChildren(...rows);
  ui["results-wrap"].hidden = !rows.length;
  ui["chart-wrap"].hidden = !withData.length;

  if (!selected.size) {
    showNotice(ui["comparison-message"], "Select up to three recordings from Run history to compare.");
    return;
  }
  if (entries.length < selected.size) {
    showNotice(ui["comparison-message"], "Loading selected recordings…");
  } else if (!withData.length) {
    showNotice(ui["comparison-message"], "No valid " + chartModes[chartMode].title.toLowerCase() + " samples in the selected recordings.");
  } else if (withData.length < groups.length) {
    const unavailable = groups.filter((group) => !withData.includes(group)).map(({ id }) => id);
    showNotice(ui["comparison-message"], "No samples for " + unavailable.join(", ") + ".");
  } else {
    showNotice(ui["comparison-message"], "");
  }

  ui["chart-description"].textContent = chartModes[chartMode].title +
    " relative to elapsed run time. Summary metrics are available in the comparison table.";
  const legend = withData.map(({ id, marker, color }) => {
    const key = element("span", marker, "line-key");
    key.dataset.color = String(compareColors.indexOf(color));
    key.setAttribute("aria-hidden", "true");
    const item = element("li");
    const run = runName(id);
    item.append(key, element("span", run));
    return item;
  });
  ui["chart-legend"].replaceChildren(...legend);
  if (withData.length) drawChart(withData);
}

function drawChart(groups) {
  const canvas = ui.chart;
  const bounds = canvas.getBoundingClientRect();
  const width = bounds.width;
  const height = bounds.height;
  if (width < 120 || height < 80) return;
  const scale = Math.min(window.devicePixelRatio || 1, 2);
  canvas.width = Math.round(width * scale);
  canvas.height = Math.round(height * scale);
  const ctx = canvas.getContext("2d");
  if (!ctx) return;
  ctx.scale(scale, scale);

  let tMax = 1;
  let yMin = 0;
  let yMax = 0;
  for (const { points } of groups) {
    for (const { t, value } of points) {
      tMax = Math.max(tMax, t);
      if (Number.isFinite(value)) {
        yMin = Math.min(yMin, value);
        yMax = Math.max(yMax, value);
      }
    }
  }
  if (yMax === yMin) yMax += 1;
  const top = 15;
  const left = width < 370 ? 42 : 54;
  const right = width - 17;
  const bottom = height - 40;
  const x = (t) => left + t / tMax * (right - left);
  const y = (value) => bottom - (value - yMin) / (yMax - yMin) * (bottom - top);

  ctx.font = "11px system-ui, sans-serif";
  ctx.lineWidth = 1;
  ctx.strokeStyle = "#324653";
  ctx.fillStyle = "#adc0cb";
  ctx.textBaseline = "middle";
  ctx.textAlign = "right";
  const gridSteps = 4;
  for (let i = 0; i <= gridSteps; i += 1) {
    const value = yMin + (yMax - yMin) * i / gridSteps;
    const axis = y(value);
    ctx.beginPath();
    ctx.moveTo(left, axis);
    ctx.lineTo(right, axis);
    ctx.stroke();
    ctx.fillText(precision(value, yMax - yMin < 1 ? 2 : 1), left - 6, axis);
  }
  ctx.textAlign = "center";
  for (let i = 0; i <= gridSteps; i += 1) {
    const t = tMax * i / gridSteps;
    ctx.fillText(precision(t, tMax < 10 ? 1 : 0), x(t), bottom + 12);
  }
  ctx.fillText("Elapsed seconds", (left + right) / 2, height - 9);
  ctx.textAlign = "left";
  ctx.fillText(chartModes[chartMode].unit, 5, top);

  for (const { points, color, marker } of groups) {
    const originalIndex = compareMarkers.indexOf(marker);
    const deltas = points.slice(1).map(({ t }, index) => t - points[index].t)
      .filter((delta) => delta > 0).sort((a, b) => a - b);
    const gap = deltas.length >= 3 ? deltas[Math.floor(deltas.length / 2)] * 3.5 : Infinity;
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = 2.4;
    ctx.setLineDash([[], [7, 3], [2, 4]][originalIndex]);
    ctx.beginPath();
    let previous = null;
    for (const point of points) {
      if (!Number.isFinite(point.value)) {
        previous = null;
        continue;
      }
      if (!previous || point.t - previous.t > gap) ctx.moveTo(x(point.t), y(point.value));
      else ctx.lineTo(x(point.t), y(point.value));
      previous = point;
    }
    ctx.stroke();
    ctx.setLineDash([]);
    for (const point of points) {
      if (!Number.isFinite(point.value)) continue;
      ctx.beginPath();
      ctx.arc(x(point.t), y(point.value), 1.65, 0, Math.PI * 2);
      ctx.fill();
    }
  }
}

ui.configuration.addEventListener("change", renderTrial);
ui["test-type"].addEventListener("change", renderTrial);
ui.motor.addEventListener("change", renderTrial);
ui["trial-form"].addEventListener("submit", (event) => {
  event.preventDefault();
  if (ui.start.disabled) return;
  const body = {
    configuration: ui.configuration.value,
    test_type: ui["test-type"].value,
    notes: ui.notes.value,
  };
  if (body.test_type === "individual") body.motor_id = ui.motor.value;
  void recordingCommand("start", body);
});
ui["stop-recording"].addEventListener("click", () => {
  if (!ui["stop-recording"].disabled) void recordingCommand("stop", {});
});
ui["refresh-history"].addEventListener("click", refreshHistory);
for (const mode of Object.keys(chartModes)) {
  ui["chart-" + mode].addEventListener("click", () => {
    chartMode = mode;
    renderComparison();
  });
}
new ResizeObserver(() => {
  if (ui["chart-wrap"].hidden) return;
  const groups = selectedReports().map((entry) => ({ ...entry, points: chartPoints(entry.report, chartMode) }));
  drawChart(groups.filter(({ points }) => points.some(({ value }) => Number.isFinite(value))));
}).observe(ui.chart);
void pollStatus();
setInterval(pollStatus, 1000);

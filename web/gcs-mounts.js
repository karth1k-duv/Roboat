const panel = document.querySelector("#gcs-mounts");
const inchesToMeters = 0.0254;
const svgNamespace = "http://www.w3.org/2000/svg";
let useInches = true;

function element(tag, text, className) {
  const node = document.createElement(tag);
  if (text !== undefined) node.textContent = text;
  if (className) node.className = className;
  return node;
}

function svgElement(tag, attributes, text) {
  const node = document.createElementNS(svgNamespace, tag);
  for (const [name, value] of Object.entries(attributes)) node.setAttribute(name, value);
  if (text !== undefined) node.textContent = text;
  return node;
}

function button(text, type = "button") {
  const node = element("button", text, "binding-control");
  node.type = type;
  return node;
}

const content = element("div");
const status = element("p", "", "gcs-mount-status");
status.setAttribute("role", "status");
panel.append(content, status);

async function request(options = {}) {
  const response = await fetch("/api/gcs/mounts", {
    cache: "no-store", credentials: "same-origin", mode: "same-origin",
    signal: AbortSignal.timeout(4000), ...options,
  });
  if (!response.ok) {
    const error = await response.json().catch(() => ({}));
    throw Object.assign(new Error(error.error || "Sensor positions are unavailable."), { status: response.status });
  }
  return response.json();
}

async function load() {
  status.textContent = "Loading sensor positions…";
  content.replaceChildren();
  try {
    render(await request());
  } catch (error) {
    status.textContent = error.message;
    const retry = button("Retry loading sensor positions");
    retry.addEventListener("click", load);
    content.append(retry);
  }
}

function drawSketch(sketch, rows) {
  const points = rows.map(({ id, position, angles }) => ({
    id, x: position[0].value, y: position[1].value, yaw: angles[2].value,
  })).filter(({ x, y }) => Number.isFinite(x) && Number.isFinite(y) && Math.abs(x) <= 10 && Math.abs(y) <= 10);
  const port = points.filter(point => point.y > 0);
  const starboard = points.filter(point => point.y <= 0);
  const height = Math.max(230, 56 + 18 * Math.max(port.length, starboard.length));
  const middle = height / 2;
  const scale = 74 / Math.max(1, ...points.map(({ x, y }) => Math.max(Math.abs(x), Math.abs(y) * 1.5)));
  sketch.setAttribute("viewBox", `0 0 400 ${height}`);
  sketch.replaceChildren(
    svgElement("path", { class: "gcs-mount-hull", d: "M0 -94 Q38 -75 42 -30 V76 Q0 88 -42 76 V-30 Q-38 -75 0 -94 Z",
      transform: `translate(200 ${middle})` }),
    svgElement("path", { class: "gcs-mount-origin", d: `M195 ${middle} h10 M200 ${middle - 5} v10` }),
    svgElement("text", { x: 200, y: 16, "text-anchor": "middle" }, "Forward (+X)"),
    svgElement("text", { x: 12, y: 16 }, "Port (+Y)"),
    svgElement("text", { x: 200, y: height - 12, "text-anchor": "middle" }, "+ Origin"),
  );

  // Stack labels down either side so nearby mounts can keep their true positions.
  for (const [side, labelX, anchor] of [[port, 136, "end"], [starboard, 264, "start"]]) {
    side.sort((a, b) => b.x - a.x);
    let lastLabelY = 20;
    for (const [index, { id, x, y, yaw }] of side.entries()) {
      const left = 200 - y * scale;
      const top = middle - x * scale;
      const latestLabelY = height - 24 - 18 * (side.length - index - 1);
      const labelY = Math.max(lastLabelY + 18, Math.min(top, latestLabelY));
      lastLabelY = labelY;
      const label = svgElement("text", { x: labelX, y: labelY + 4, "text-anchor": anchor }, id);
      if (id.length > 17) {
        label.setAttribute("textLength", "123");
        label.setAttribute("lengthAdjust", "spacingAndGlyphs");
      }
      const marker = svgElement("g", { transform: `translate(${left} ${top})` });
      marker.append(svgElement("circle", { r: 3.5, class: "gcs-mount-dot" }));
      if (Number.isFinite(yaw) && Math.abs(yaw) <= 360) {
        marker.append(svgElement("path", { class: "gcs-mount-heading", d: "M0 -4 V-18 M-4 -14 L0 -18 L4 -14",
          transform: `rotate(${-yaw})` }));
      }
      const lineX = labelX + (anchor === "end" ? 5 : -5);
      sketch.append(svgElement("line", { class: "gcs-mount-leader", x1: lineX, y1: labelY, x2: left, y2: top }), marker, label);
    }
  }
}

function mountField(group, id, axis, value, position) {
  const cell = element("div", undefined, "gcs-mount-field");
  const label = element("label");
  const caption = element("span");
  const input = element("input");
  input.type = "number";
  input.step = "any";
  input.required = true;
  label.append(caption, input);
  cell.append(label);
  const equivalent = position ? element("small") : null;
  if (equivalent) {
    equivalent.id = `gcs-mount-${id}-${axis}-meters`;
    input.setAttribute("aria-describedby", equivalent.id);
    cell.append(equivalent);
  }
  group.append(cell);
  return { id, axis, value, position, caption, input, equivalent, limit: position ? 10 : 360 };
}

function render(config, notice = "") {
  let saving = false;
  let reloadRequired = false;
  const metadata = element("dl", undefined, "gcs-mount-meta");
  for (const [term, value] of [
    ["Active version", config.version], ["Config name", config.name],
    ["Source", config.source === "default" ? "Repo default" : "Active file"],
    ["Archived versions", config.versions.join(", ") || "None"],
  ]) {
    const pair = element("div");
    pair.append(element("dt", term), element("dd", value));
    metadata.append(pair);
  }

  const form = element("form", undefined, "gcs-mount-form");
  form.noValidate = true;
  const unitsLabel = element("label", "Units", "gcs-mount-units");
  const units = element("select");
  for (const [value, text] of [["in", "inches / degrees"], ["m", "meters / degrees"]]) {
    const option = element("option", text);
    option.value = value;
    units.append(option);
  }
  units.value = useInches ? "in" : "m";
  unitsLabel.append(units);

  const layout = element("div", undefined, "gcs-mount-layout");
  const sketch = svgElement("svg", { class: "gcs-mount-sketch", role: "img",
    "aria-label": "Top-down sensor positions and headings. Forward is up and port is left." });
  const editor = element("div", undefined, "gcs-mount-editor");
  const rows = Object.entries(config.sensors).map(([id, sensor]) => {
    const group = element("fieldset");
    group.append(element("legend", id));
    const grid = element("div", undefined, "gcs-mount-fields");
    group.append(grid);
    editor.append(group);
    return {
      id,
      position: ["X", "Y", "Z"].map((axis, index) => mountField(grid, id, axis, sensor.position_m[index], true)),
      angles: ["Roll", "Pitch", "Yaw"].map((axis, index) => mountField(grid, id, axis, sensor.rpy_deg[index], false)),
    };
  });
  const fields = rows.flatMap(row => [...row.position, ...row.angles]);
  layout.append(sketch, editor);

  const save = button("Save", "submit");
  const reload = button("Reload sensor positions");
  const actions = element("div", undefined, "gcs-mount-actions");
  actions.append(save, reload);
  form.append(unitsLabel, layout, actions);
  content.replaceChildren(metadata, form);

  function displayFields() {
    for (const { axis, value, position, caption, input } of fields) {
      const unit = position ? units.value : "°";
      caption.textContent = `${axis} (${unit})`;
      const displayed = position && useInches ? value / inchesToMeters : value;
      if (!Number.isFinite(displayed)) input.value = "";
      else if (position && Math.abs(value) <= 10) input.value = displayed.toFixed(useInches ? 2 : 4);
      else input.value = String(displayed);
    }
  }

  function update() {
    let validation = "";
    for (const { id, axis, value, input, equivalent, limit } of fields) {
      const finite = Number.isFinite(value);
      const valid = finite && Math.abs(value) <= limit;
      input.setAttribute("aria-invalid", String(!valid));
      input.disabled = saving;
      if (equivalent) {
        equivalent.hidden = !useInches;
        equivalent.textContent = finite ? `${value.toFixed(4)} m` : "—";
      }
      if (!valid && !validation) {
        const bounds = equivalent ? "between -10 and 10 m" : "between -360 and 360°";
        validation = `${id} ${axis} must be ${finite ? bounds : "a finite number"}.`;
      }
    }
    units.disabled = saving;
    save.disabled = saving || reloadRequired || Boolean(validation);
    reload.hidden = !reloadRequired;
    status.textContent = reloadRequired ? notice : validation || notice;
    drawSketch(sketch, rows);
  }

  for (const field of fields) {
    field.input.addEventListener("input", () => {
      const value = field.input.valueAsNumber;
      field.value = field.position && useInches ? value * inchesToMeters : value;
      if (!reloadRequired) notice = "";
      update();
    });
  }
  units.addEventListener("change", () => {
    useInches = units.value === "in";
    displayFields();
    update();
  });
  reload.addEventListener("click", load);
  form.addEventListener("submit", async event => {
    event.preventDefault();
    if (save.disabled) return;
    const passwordInput = document.querySelector("#password");
    const password = passwordInput.value.trim();
    if (!password) {
      notice = "Enter the pilot password to save sensor positions.";
      update();
      passwordInput.focus();
      return;
    }
    const { version, name, frame } = config;
    const sensors = Object.fromEntries(rows.map(({ id, position, angles }) => [id, {
      position_m: position.map(field => field.value), rpy_deg: angles.map(field => field.value),
    }]));
    const headers = { "Content-Type": "application/json", "X-Pilot-Password": password };
    saving = true;
    notice = "Saving sensor positions…";
    update();
    try {
      const saved = await request({ method: "PUT", headers, body: JSON.stringify({ version, name, frame, sensors }) });
      render(saved, `Saved version ${saved.version}`);
    } catch (error) {
      saving = false;
      reloadRequired = error.status === 409;
      if (reloadRequired) notice = `${error.message} Reload sensor positions before saving.`;
      else notice = error.status === 401 ? "Check the pilot password." : error.message;
      update();
    }
  });

  displayFields();
  update();
}

load();

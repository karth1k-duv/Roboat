const endpoint = "/api/gcs/tuning";
const settings = document.querySelector("#gcs-settings");
const tabs = settings.querySelector(".gcs-settings-sections");
const pane = settings.querySelector(".gcs-settings-pane");
const editors = new Map();

function element(tag, text = "", className = "") {
  const item = document.createElement(tag);
  item.textContent = text;
  item.className = className;
  return item;
}

async function request(path, options) {
  const response = await fetch(endpoint + path, { cache: "no-store", ...options });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || "Tuning is unavailable.");
  return result;
}

function button(text, type = "button") {
  const item = element("button", text, "binding-control");
  item.type = type;
  return item;
}

function addField(field, group, index, id) {
  const label = element("label");
  label.append(element("span", field.unit ? `${field.label} (${field.unit})` : field.label));
  const choices = field.type === "enum" ? field.enum : field.type === "boolean" ? [true, false] : null;
  const numeric = field.type === "integer" || field.type === "number";
  const input = element(choices ? "select" : "input");
  if (choices) {
    for (const choice of field.nullable ? [null, ...choices] : choices) {
      const option = element("option", choice === null ? "Unset" : choice === true ? "On" : choice === false ? "Off" : choice);
      option.value = JSON.stringify(choice);
      input.append(option);
    }
  } else if (numeric) {
    input.type = "number";
    input.min = field.min;
    input.max = field.max;
    input.step = field.step;
  } else {
    input.type = "text";
    input.maxLength = field.max_length;
  }
  input.required = !choices && !field.nullable;
  const detail = element("small", [
    field.help,
    numeric ? `Range ${field.min}–${field.max}.` : "",
    `Default ${field.default ?? "unset"}.`,
    field.live ? "Applies live." : "Applies next mission.",
  ].filter(Boolean).join(" "));
  detail.id = `gcs-tuning-description-${id}-${index}`;
  input.setAttribute("aria-describedby", detail.id);
  label.append(input);
  const wrapper = element("div", "", "gcs-mount-field");
  wrapper.append(label, detail);
  group.append(wrapper);
  return {
    show(value) { input.value = choices ? JSON.stringify(value) : value ?? ""; },
    read() {
      if (choices) return JSON.parse(input.value);
      if (field.nullable && input.value === "") return null;
      return numeric ? input.valueAsNumber : input.value;
    },
  };
}

function addSection(schema) {
  const id = `tuning-${schema.id}`;
  const tab = button(schema.label);
  tab.className = "";
  tab.id = `gcs-settings-tab-${id}`;
  tab.dataset.gcsTuning = "";
  tab.setAttribute("role", "tab");
  tab.setAttribute("aria-selected", "false");
  tab.tabIndex = -1;
  const panel = element("section", "", "gcs-settings-section gcs-module gcs-tuning");
  panel.id = `gcs-settings-${id}`;
  panel.setAttribute("role", "tabpanel");
  panel.setAttribute("aria-labelledby", tab.id);
  panel.hidden = true;
  tab.setAttribute("aria-controls", panel.id);
  const form = element("form", "", "gcs-mount-form");
  const controls = element("div", "", "gcs-mount-editor");
  const actions = element("div", "", "gcs-mount-actions");
  const save = button("Save", "submit");
  const reset = button("Reset to defaults");
  const reload = button("Reload settings");
  const status = element("p", "", "gcs-mount-status gcs-tuning-status");
  status.setAttribute("role", "status");
  actions.append(save, reset, reload);
  form.append(actions, status, controls);
  panel.append(element("h3", schema.label), form);
  pane.append(panel);
  tabs.append(tab);

  const groups = new Map();
  const fields = new Map(schema.fields.map((field, index) => {
    const name = field.group || "General";
    if (!groups.has(name)) {
      const group = element("fieldset");
      const grid = element("div", "", "gcs-sensor-settings-controls");
      group.append(element("legend", name), grid);
      controls.append(group);
      groups.set(name, grid);
    }
    return [field.key, addField(field, groups.get(name), index, id)];
  }));
  const path = "/" + encodeURIComponent(schema.id);
  let current = null;
  let busy = false;

  function setBusy(value) {
    busy = value;
    controls.inert = busy;
    save.disabled = reset.disabled = controls.hidden = !current;
    if (busy) save.disabled = reset.disabled = true;
    reload.disabled = busy;
  }

  function show(snapshot) {
    if (snapshot.schema_version !== schema.schema_version) {
      current = null;
      throw new Error("The tuning schema changed. Reload Ground Control to open the updated editor.");
    }
    current = snapshot;
    for (const [key, field] of fields) field.show(snapshot.values[key]);
  }

  async function load() {
    if (busy) return;
    setBusy(true);
    status.textContent = "Loading settings…";
    try {
      show(await request(path));
      status.textContent = "";
    } catch (error) {
      status.textContent = error.message;
    } finally {
      setBusy(false);
    }
  }

  async function write(useDefaults) {
    if (busy || !current) return;
    const passwordInput = document.querySelector("#password");
    const password = passwordInput.value.trim();
    if (!password) {
      status.textContent = "Enter the Pilot password to change tuning.";
      passwordInput.focus();
      return;
    }
    const { version, schema_version } = current;
    const body = { version, schema_version };
    if (!useDefaults) body.values = Object.fromEntries([...fields].map(([key, field]) => [key, field.read()]));
    setBusy(true);
    status.textContent = useDefaults ? "Restoring defaults…" : "Saving settings…";
    try {
      show(await request(path + (useDefaults ? "/reset" : ""), {
        method: "POST",
        headers: { "Content-Type": "application/json", "X-Pilot-Password": password },
        body: JSON.stringify(body),
      }));
      status.textContent = useDefaults ? "Defaults restored." : "Settings saved.";
    } catch (error) {
      status.textContent = error.message;
    } finally {
      setBusy(false);
      status.scrollIntoView({ block: "nearest" });
    }
  }

  setBusy(false);
  editors.set(tab.id, () => { if (!current) load(); });
  reload.addEventListener("click", load);
  reset.addEventListener("click", () => write(true));
  form.addEventListener("submit", event => {
    event.preventDefault();
    write(false);
  });
}

let discovering = false;
let loaded = false;
const retry = button("Retry tuning sections");
retry.dataset.gcsTuning = "";
retry.setAttribute("aria-label", "Retry loading tuning sections");
const discoveryStatus = element("p", "", "gcs-tuning-status");
discoveryStatus.setAttribute("role", "status");
discoveryStatus.hidden = retry.hidden = true;
tabs.after(discoveryStatus, retry);

function loadSelected() {
  if (!settings.hidden) editors.get(tabs.querySelector('[aria-selected="true"]')?.id)?.();
}

async function discover() {
  if (loaded || discovering) return;
  discovering = true;
  try {
    const result = await request("");
    for (const schema of result.sections) addSection(schema);
    loaded = true;
    discoveryStatus.hidden = retry.hidden = true;
    document.dispatchEvent(new CustomEvent("gcs:settings-sections-added"));
    loadSelected();
  } catch (error) {
    discoveryStatus.textContent = error.message;
    discoveryStatus.hidden = retry.hidden = false;
  } finally {
    discovering = false;
  }
}

retry.addEventListener("click", discover);
document.addEventListener("gcs:settings-section", loadSelected);
document.addEventListener("gcs:tab", event => {
  if (event.detail.tab === "settings") {
    discover();
    loadSelected();
  }
});
if (!settings.hidden) discover();

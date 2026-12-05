// Settings → Compass: calibrate the ZED magnetometer and watch its GPS alignment.
const root = document.querySelector("#gcs-compass");

if (root) {
  const readout = document.createElement("dl");
  readout.className = "gcs-compass-readout";
  const notice = document.createElement("p");
  notice.setAttribute("role", "status");
  const help = document.createElement("p");
  help.textContent = "Start, then turn the boat slowly through at least one full circle within a minute, with the "
    + "motors and electronics in their running positions. Afterwards, drive straight above 0.8 m/s with a GPS fix "
    + "so the magnetometer learns true north. Go to point then uses it for heading while stopped.";
  const actions = document.createElement("div");
  actions.className = "gcs-compass-actions";
  const start = document.createElement("button");
  start.type = "button";
  start.textContent = "Calibrate magnetometer";
  const clear = document.createElement("button");
  clear.type = "button";
  clear.textContent = "Clear calibration";
  actions.append(start, clear);
  root.append(readout, actions, notice, help);

  const rows = [
    ["Heading", state => state.heading_deg == null ? "Unavailable" : `${state.heading_deg.toFixed(1)}°`],
    ["Calibrated", state => state.calibrating
      ? `In progress · ${state.calibration_elapsed_s ?? 0}/${state.calibration_seconds} s · ${state.samples ?? 0} samples`
      : state.calibrated ? `Yes · ${Math.round(state.coverage_deg)}° covered` : "No"],
    ["Aligned to GPS", state => state.aligned ? "Yes" : state.calibrated ? `${state.alignment_updates ?? 0}/20` : "—"],
    ["Sensor", state => state.source === "zed1" ? "ZED front" : state.source === "zed2" ? "ZED rear" : "—"],
  ];
  const cells = rows.map(([label]) => {
    const term = document.createElement("dt");
    term.textContent = label;
    const value = document.createElement("dd");
    value.className = "gcs-readout";
    readout.append(term, value);
    return value;
  });

  let state = null;
  function render() {
    if (!state) return;
    rows.forEach(([, format], index) => { cells[index].textContent = format(state); });
    if (!notice.dataset.sticky) notice.textContent = state.reason ?? "";
    start.disabled = state.calibrating;
  }

  async function refresh() {
    try {
      const response = await fetch("/api/gcs/compass", { cache: "no-store" });
      if (response.ok) state = await response.json();
    } catch {
      state = null;
    }
    render();
  }

  async function post(action) {
    const password = document.querySelector("#password")?.value.trim();
    if (!password) {
      notice.dataset.sticky = "1";
      notice.textContent = "Enter the pilot password on the Pilot tab first.";
      return;
    }
    try {
      const response = await fetch(`/api/gcs/compass/${action}`, {
        method: "POST", headers: { "Content-Type": "application/json", "X-Pilot-Password": password }, body: "{}",
      });
      const body = await response.json();
      if (!response.ok) throw new Error(body.error || `Request failed (${response.status})`);
      delete notice.dataset.sticky;
      state = body;
    } catch (error) {
      notice.dataset.sticky = "1";
      notice.textContent = error.message;
    }
    render();
  }

  start.addEventListener("click", () => post("calibrate"));
  clear.addEventListener("click", () => {
    if (window.confirm("Clear the magnetometer calibration?")) post("clear");
  });
  refresh();
  setInterval(refresh, 1000);
}

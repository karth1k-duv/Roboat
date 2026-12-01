"use strict";

const ui = {
  connection: document.querySelector("#connection"),
  mode: document.querySelector("#mode"),
  form: document.querySelector("#pilot-form"),
  code: document.querySelector("#code"),
  arm: document.querySelector("#arm"),
  stop: document.querySelector("#stop"),
  notice: document.querySelector("#notice"),
  power: document.querySelector("#power"),
  powerReading: document.querySelector("#power-reading"),
  powerLimit: document.querySelector("#power-limit"),
  budget: document.querySelector("#budget-amps"),
  budgetReading: document.querySelector("#budget-amps-reading"),
  leftEstimate: document.querySelector("#left-estimate"),
  rightEstimate: document.querySelector("#right-estimate"),
  totalEstimate: document.querySelector("#estimated-total"),
  joystick: document.querySelector("#joystick"),
  knob: document.querySelector("#joystick-knob"),
  history: document.querySelector("#motor-history"),
  graphReadout: document.querySelector("#graph-readout"),
  left: document.querySelector("#left-output"),
  right: document.querySelector("#right-output"),
  directions: document.querySelectorAll(".direction"),
};
const keys = new Map([
  ["ArrowUp", "forward"], ["KeyW", "forward"],
  ["ArrowDown", "reverse"], ["KeyS", "reverse"],
  ["ArrowLeft", "left"], ["KeyA", "left"],
  ["ArrowRight", "right"], ["KeyD", "right"],
]);
const heldKeys = new Map();
const heldPointers = new Map();
const motorHistory = [];
const joystick = { pointer: null, forward: 0, turn: 0, x: 0, y: 0 };
let configuredBudget = null;
let status = null;
let session = null;
let arming = false;
let armController = null;
let driveController = null;
let readingStatus = false;
let notice = "";

function codeText() {
  return ui.code.value.trim().toUpperCase();
}

function directionsHeld() {
  return new Set([...heldKeys.values(), ...heldPointers.values()]);
}

function setText(element, value) {
  if (element.textContent !== value) element.textContent = value;
}

function pwmText(pwm) {
  if (!status?.online) return "—";
  if (pwm === 0) return "0% · Brake";
  return Math.round(Math.abs(pwm) * 100 / 255) + "% · " + (pwm > 0 ? "Fwd" : "Rev");
}

function updateStatus(data) {
  status = data;
  const now = performance.now();
  motorHistory.push({
    time: now,
    left: data?.online ? data.left : null,
    right: data?.online ? data.right : null,
  });
  while (motorHistory.length && motorHistory[0].time < now - 60000) motorHistory.shift();
}

function renderJoystick() {
  ui.knob.style.transform = "translate(" + joystick.x + "px, " + joystick.y + "px)";
  ui.joystick.dataset.held = joystick.pointer !== null;
}

function render() {
  const online = Boolean(status?.online);
  const occupied = Boolean(status?.armed || status?.firmware_armed);
  const armed = Boolean(session && status?.firmware_armed);
  const pending = arming || Boolean(session && !armed);

  ui.connection.dataset.online = online;
  setText(ui.connection, online ? (status.simulated ? "Simulation" : "Arduino online")
    : status ? "Arduino offline" : "Server offline");
  ui.mode.dataset.armed = armed;
  let mode = "Disarmed";
  if (armed) mode = "Armed";
  else if (pending) mode = "Arming…";
  else if (occupied) mode = "Controls in use";
  setText(ui.mode, mode);
  setText(ui.notice, notice);

  ui.code.disabled = pending || armed;
  ui.arm.disabled = !online || occupied || pending || !codeText();
  ui.stop.disabled = !codeText();
  if (status) ui.power.max = status.max_power;
  if (status && configuredBudget !== status.max_budget_amps) {
    ui.budget.max = status.max_budget_amps;
    ui.budget.value = status.max_budget_amps;
    configuredBudget = status.max_budget_amps;
  }
  setText(ui.powerReading, ui.power.value + "%");
  setText(ui.powerLimit, ui.power.max + "% command ceiling per motor");
  setText(ui.budgetReading, ui.budget.value + " A");
  const amps = value => typeof value === "number" ? value.toFixed(1) + " A" : "— A";
  setText(ui.leftEstimate, "Est. " + amps(status?.estimated_amps_left));
  setText(ui.rightEstimate, "Est. " + amps(status?.estimated_amps_right));
  setText(ui.totalEstimate, amps(status?.estimated_amps_total));
  setText(ui.left, pwmText(status?.left));
  setText(ui.right, pwmText(status?.right));
  ui.joystick.disabled = !armed;
  renderJoystick();

  const active = directionsHeld();
  for (const button of ui.directions) {
    button.disabled = !armed;
    button.dataset.held = armed && active.has(button.dataset.direction);
  }
}

async function request(path, { code, body, signal, keepalive = false } = {}) {
  const headers = {};
  if (code) headers["X-Boat-Code"] = code;
  if (body) headers["Content-Type"] = "application/json";
  const response = await fetch("/api/" + path, {
    method: code ? "POST" : "GET",
    headers,
    body: body ? JSON.stringify(body) : undefined,
    signal,
    keepalive,
    cache: "no-store",
  });
  const data = await response.json();
  if (!response.ok) throw new Error(data.error);
  return data;
}

async function pollStatus() {
  if (session || arming || readingStatus || document.hidden) return;
  readingStatus = true;
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), 650);
  try {
    const data = await request("status", { signal: controller.signal });
    if (!session && !arming) updateStatus(data);
  } catch {
    if (!session && !arming) updateStatus(null);
  } finally {
    clearTimeout(timer);
    readingStatus = false;
    render();
  }
}

async function arm(event) {
  event.preventDefault();
  if (ui.arm.disabled) return;
  const code = codeText();
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), 650);
  armController = controller;
  arming = true;
  notice = "";
  clearInputs();
  render();
  try {
    const data = await request("arm", { code, signal: controller.signal });
    if (armController !== controller) return;
    if (document.hidden || !document.hasFocus()) {
      stopPilot("Controls stopped when the page lost focus.");
      return;
    }
    session = { code, lease: data.lease, sequence: 0 };
    updateStatus(data);
    ui.arm.blur();
  } catch (error) {
    if (armController === controller) {
      notice = error.name === "AbortError" ? "Arm request timed out." : error.message;
    }
  } finally {
    clearTimeout(timer);
    if (armController === controller) {
      armController = null;
      arming = false;
      render();
      sendDrive();
    }
  }
}

function clearInputs() {
  heldKeys.clear();
  heldPointers.clear();
  resetJoystick();
}

function resetJoystick() {
  const pointer = joystick.pointer;
  joystick.pointer = null;
  joystick.forward = joystick.turn = joystick.x = joystick.y = 0;
  if (pointer !== null && ui.joystick.hasPointerCapture(pointer)) {
    ui.joystick.releasePointerCapture(pointer);
  }
  renderJoystick();
}

function stopPilot(message = "Controls stopped.") {
  const code = session?.code || codeText();
  session = null;
  arming = false;
  armController?.abort();
  armController = null;
  driveController?.abort();
  driveController = null;
  clearInputs();
  notice = message;
  render();
  if (!code) return;
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), 650);
  request("stop", { code, signal: controller.signal, keepalive: true })
    .then(data => {
      if (session || arming) return;
      updateStatus(data);
      render();
    })
    .catch(error => {
      if (session || arming || notice !== message) return;
      notice = error.name === "Error" ? error.message : "Stop reply unavailable. Check the connection.";
      render();
    })
    .finally(() => clearTimeout(timer));
}

async function sendDrive(replace = false) {
  if (!session || document.hidden) return;
  if (driveController && !replace) return;
  driveController?.abort();
  const controller = new AbortController();
  driveController = controller;
  const timer = setTimeout(() => controller.abort(), 250);
  const held = directionsHeld();
  let forward = Number(held.has("forward")) - Number(held.has("reverse"));
  let turn = Number(held.has("right")) - Number(held.has("left"));
  if (joystick.pointer !== null) {
    forward = joystick.forward;
    turn = joystick.turn;
  }
  const body = {
    lease: session.lease,
    seq: ++session.sequence,
    forward,
    turn,
    power: ui.power.valueAsNumber,
    budget_amps: ui.budget.valueAsNumber,
  };
  try {
    const data = await request("drive", { code: session.code, body, signal: controller.signal });
    if (driveController === controller) {
      updateStatus(data);
      if (!data.armed) stopPilot("Control ended. Arm again to drive.");
      else render();
    }
  } catch (error) {
    if (driveController === controller) {
      const message = error.name === "Error" ? error.message : "Control link lost. Arm again to drive.";
      stopPilot(message);
    }
  } finally {
    clearTimeout(timer);
    if (driveController === controller) driveController = null;
  }
}

function inputChanged() {
  render();
  sendDrive(true);
}

ui.form.addEventListener("submit", arm);
ui.code.addEventListener("input", render);
ui.power.addEventListener("input", inputChanged);
ui.budget.addEventListener("input", inputChanged);
ui.stop.addEventListener("click", () => stopPilot());

function moveJoystick(event) {
  const bounds = ui.joystick.getBoundingClientRect();
  const radius = Math.max(1, (bounds.width - ui.knob.offsetWidth) / 2 - 9);
  let x = (event.clientX - bounds.left - bounds.width / 2) / radius;
  let y = (event.clientY - bounds.top - bounds.height / 2) / radius;
  const distance = Math.hypot(x, y);
  const magnitude = Math.min(1, distance);
  const divisor = Math.max(1, distance);
  x /= divisor;
  y /= divisor;
  joystick.x = x * radius;
  joystick.y = y * radius;
  const deadZone = 0.08;
  const gain = magnitude > deadZone ? (magnitude - deadZone) / (1 - deadZone) / magnitude : 0;
  joystick.turn = Math.round(x * gain * 1000) / 1000;
  joystick.forward = Math.round(-y * gain * 1000) / 1000;
  renderJoystick();
}

ui.joystick.addEventListener("pointerdown", event => {
  if (ui.joystick.disabled || event.button !== 0 || joystick.pointer !== null) return;
  event.preventDefault();
  clearInputs();
  joystick.pointer = event.pointerId;
  ui.joystick.setPointerCapture(event.pointerId);
  moveJoystick(event);
  inputChanged();
});
ui.joystick.addEventListener("pointermove", event => {
  if (joystick.pointer === event.pointerId) moveJoystick(event);
});
for (const eventName of ["pointerup", "pointercancel", "lostpointercapture"]) {
  ui.joystick.addEventListener(eventName, event => {
    if (joystick.pointer !== event.pointerId) return;
    resetJoystick();
    inputChanged();
  });
}
ui.joystick.addEventListener("contextmenu", event => event.preventDefault());

for (const button of ui.directions) {
  button.addEventListener("pointerdown", event => {
    if (button.disabled || event.button !== 0) return;
    event.preventDefault();
    resetJoystick();
    button.setPointerCapture(event.pointerId);
    heldPointers.set(event.pointerId, button.dataset.direction);
    inputChanged();
  });
  for (const eventName of ["pointerup", "pointercancel", "lostpointercapture"]) {
    button.addEventListener(eventName, event => {
      if (heldPointers.delete(event.pointerId)) inputChanged();
    });
  }
  button.addEventListener("contextmenu", event => event.preventDefault());
}

window.addEventListener("keydown", event => {
  if (event.code === "Escape" || (event.code === "Space" && (session || arming))) {
    if (event.repeat) return;
    event.preventDefault();
    stopPilot();
    return;
  }
  const increaseThrust = event.key === "+" || event.key === "=" || event.code === "NumpadAdd";
  const decreaseThrust = event.key === "-" || event.code === "NumpadSubtract";
  if (increaseThrust || decreaseThrust) {
    const editingText = event.target.isContentEditable
      || event.target instanceof HTMLTextAreaElement
      || (event.target instanceof HTMLInputElement && event.target.type !== "range");
    if (editingText || event.ctrlKey || event.altKey || event.metaKey || event.isComposing) return;
    event.preventDefault();
    if (event.repeat) return;
    ui.power.valueAsNumber = Math.max(
      Number(ui.power.min),
      Math.min(Number(ui.power.max), ui.power.valueAsNumber + (increaseThrust ? 5 : -5)),
    );
    inputChanged();
    return;
  }
  const direction = keys.get(event.code);
  if (!direction || !session || !status?.firmware_armed || event.target instanceof HTMLInputElement) {
    return;
  }
  event.preventDefault();
  if (event.repeat) return;
  resetJoystick();
  heldKeys.set(event.code, direction);
  inputChanged();
});
window.addEventListener("keyup", event => {
  if (heldKeys.delete(event.code)) {
    event.preventDefault();
    inputChanged();
  }
});

function leaveControls() {
  if (session || arming) stopPilot("Controls stopped when the page lost focus.");
}

window.addEventListener("blur", leaveControls);
window.addEventListener("pagehide", leaveControls);
document.addEventListener("visibilitychange", () => {
  if (document.hidden) leaveControls();
  else pollStatus();
});

function drawHistory() {
  const canvas = ui.history;
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (!width || !height) return;
  const pixels = window.devicePixelRatio || 1;
  if (canvas.width !== Math.round(width * pixels) || canvas.height !== Math.round(height * pixels)) {
    canvas.width = Math.round(width * pixels);
    canvas.height = Math.round(height * pixels);
  }
  const context = canvas.getContext("2d");
  context.setTransform(pixels, 0, 0, pixels, 0, 0);
  context.clearRect(0, 0, width, height);
  const now = performance.now();
  const plot = { x: 38, y: 20, width: width - 49, height: height - 48 };
  const maximum = status?.max_power || Number(ui.power.max);
  context.font = "11px system-ui, sans-serif";
  context.lineWidth = 1;
  context.fillStyle = "#a6beca";
  context.textAlign = "left";
  context.fillText("PWM %", 0, 10);
  for (let tick = 0; tick <= 5; tick++) {
    const y = plot.y + plot.height * tick / 5;
    context.beginPath();
    context.strokeStyle = "#304657";
    context.moveTo(plot.x, y);
    context.lineTo(plot.x + plot.width, y);
    context.stroke();
    context.textAlign = "right";
    context.fillText(Math.round(maximum * (1 - tick / 5)), plot.x - 8, y + 4);
  }
  for (let tick = 0; tick <= 4; tick++) {
    const x = plot.x + plot.width * tick / 4;
    context.textAlign = tick === 4 ? "right" : "left";
    context.fillText(tick === 4 ? "Now" : (60 - tick * 15) + "s ago", x, height - 5);
  }
  context.save();
  context.beginPath();
  context.rect(plot.x, plot.y, plot.width, plot.height);
  context.clip();
  for (const [motor, color] of [["left", "#79dfcd"], ["right", "#facb8d"]]) {
    context.beginPath();
    context.strokeStyle = color;
    context.lineWidth = 2;
    context.setLineDash(motor === "right" ? [6, 4] : []);
    let previous = null;
    for (const sample of motorHistory) {
      if (sample[motor] === null || sample.time < now - 60000) {
        previous = null;
        continue;
      }
      const x = plot.x + (sample.time - now + 60000) / 60000 * plot.width;
      const y = plot.y + plot.height * (1 - Math.abs(sample[motor]) / 255 * 100 / maximum);
      if (previous !== null && sample.time - previous < 750) context.lineTo(x, y);
      else context.moveTo(x, y);
      previous = sample.time;
    }
    context.stroke();
  }
  context.restore();
}

ui.history.addEventListener("pointermove", event => {
  const bounds = ui.history.getBoundingClientRect();
  const position = Math.max(0, Math.min(1, (event.clientX - bounds.left - 38) / (bounds.width - 49)));
  const timestamp = performance.now() - (1 - position) * 60000;
  const sample = motorHistory.reduce((nearest, item) => (
    nearest === null || Math.abs(item.time - timestamp) < Math.abs(nearest.time - timestamp)
      ? item : nearest
  ), null);
  if (sample === null || Math.abs(sample.time - timestamp) > 750) {
    ui.graphReadout.hidden = true;
    return;
  }
  const label = value => value === null ? "No data" : Math.round(Math.abs(value) / 255 * 100) + "%";
  ui.graphReadout.textContent = Math.round((performance.now() - sample.time) / 1000)
    + "s ago · Left " + label(sample.left) + " · Right " + label(sample.right);
  ui.graphReadout.hidden = false;
});
ui.history.addEventListener("pointerleave", () => { ui.graphReadout.hidden = true; });

new ResizeObserver(drawHistory).observe(ui.history);
setInterval(drawHistory, 250);
setInterval(sendDrive, 100);
setInterval(pollStatus, 500);
pollStatus();

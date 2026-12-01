import { setupBindings, xboxButtons } from "./bindings.js";

const ui = {
  connection: document.querySelector("#connection"),
  mode: document.querySelector("#mode"),
  form: document.querySelector("#pilot-form"),
  code: document.querySelector("#code"),
  arm: document.querySelector("#arm"),
  stop: document.querySelector("#stop"),
  gamepad: document.querySelector("#gamepad"),
  gamepadStatus: document.querySelector("#gamepad-status"),
  gate: document.querySelector("#gate"),
  gateStart: document.querySelector("#run-gate"),
  gateStatus: document.querySelector("#gate-status"),
  gateMap: document.querySelector("#gate-map"),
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
const bindings = setupBindings();
const heldKeys = new Map();
const heldPointers = new Map();
const motorHistory = [];
const joystick = { pointer: null, forward: 0, turn: 0, x: 0, y: 0 };
const GAMEPAD_DEAD_ZONE = 0.15;
let currentPad = null;
let padCommand = null;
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

function findGamepad() {
  if (!ui.gamepad.checked || !window.isSecureContext || typeof navigator.getGamepads !== "function") {
    return null;
  }
  const { stick, buttons } = bindings.xbox;
  try {
    return Array.from(navigator.getGamepads()).find(pad => (
      pad?.connected && pad.mapping === "standard"
      && (!session?.pad || (session.pad.index === pad.index && session.pad.id === pad.id))
      && Object.values(buttons).every(button => pad.buttons[button])
      && Number.isFinite(pad.axes[stick]) && Number.isFinite(pad.axes[stick + 1])
    )) ?? null;
  } catch {
    return null;
  }
}

function gamepadCentered(pad) {
  const { stick } = bindings.xbox;
  return Math.hypot(pad.axes[stick], pad.axes[stick + 1]) <= GAMEPAD_DEAD_ZONE;
}

function gamepadCanArm() {
  const { buttons } = bindings.xbox;
  return !ui.gamepad.checked || Boolean(currentPad && gamepadCentered(currentPad)
    && !currentPad.buttons[buttons.enable].pressed && !currentPad.buttons[buttons.stop].pressed);
}

function pollGamepad() {
  currentPad = findGamepad();
  if (session?.pad) {
    if (!currentPad) {
      stopPilot("Gamepad disconnected. Arm again to drive.");
      return;
    }
    const { stick, buttons } = bindings.xbox;
    if (currentPad.buttons[buttons.stop].pressed) {
      stopPilot("Stopped from the gamepad.");
      return;
    }
    const enable = currentPad.buttons[buttons.enable].pressed;
    if (session.gate && enable) {
      stopPilot("Gate run stopped. Release " + xboxButtons[buttons.enable] + " and arm manual controls.");
      return;
    }
    const previouslyDriving = Boolean(padCommand);
    if (!session.gate && status?.firmware_armed && enable && (padCommand || gamepadCentered(currentPad))) {
      const x = currentPad.axes[stick];
      const y = currentPad.axes[stick + 1];
      const radius = Math.hypot(x, y);
      const magnitude = Math.min(1, radius);
      const scale = magnitude > GAMEPAD_DEAD_ZONE
        ? (magnitude - GAMEPAD_DEAD_ZONE) / ((1 - GAMEPAD_DEAD_ZONE) * radius) : 0;
      padCommand = { forward: -y * scale, turn: x * scale };
    } else {
      padCommand = null;
    }
    const up = currentPad.buttons[buttons.thrustUp].pressed;
    const down = currentPad.buttons[buttons.thrustDown].pressed;
    const step = Number(up && !session.pad.up) - Number(down && !session.pad.down);
    session.pad.up = up;
    session.pad.down = down;
    const changedThrust = step && !session.gate && status?.firmware_armed;
    if (changedThrust) changeThrust(step * 5);
    if (changedThrust || (previouslyDriving && !padCommand)) inputChanged();
  }
  renderArmButtons();
}

function renderArmButtons() {
  const busy = Boolean(session || arming || status?.armed || status?.firmware_armed);
  const canArm = status?.online && !busy && codeText() && gamepadCanArm();
  ui.arm.disabled = !canArm;
  ui.gateStart.disabled = !canArm || !status?.simulated;
  ui.gamepad.disabled = Boolean(session || arming);
  bindings.lock(busy);
  ui.gamepadStatus.hidden = !ui.gamepad.checked;
  if (!ui.gamepad.checked) return;
  const { stick, buttons } = bindings.xbox;
  const driveStick = stick === 0 ? "Left stick" : "Right stick";
  const enable = xboxButtons[buttons.enable];
  const stop = xboxButtons[buttons.stop];
  let message = "Plug in the controller and press a button to connect.";
  if (!window.isSecureContext) message = "Open the pilot page through localhost or HTTPS for gamepad access.";
  else if (session?.gate) message = `${stop} stops. ${enable} requests manual takeover.`;
  else if (padCommand) message = `${driveStick} steers. Release ${enable} to brake. ${stop} disarms.`;
  else if (session?.pad) message = `Center the ${driveStick.toLowerCase()} and hold ${enable} to steer.`;
  else if (currentPad && !gamepadCanArm()) message = `Center the stick and release ${enable} and ${stop} before arming.`;
  else if (currentPad) message = "Xbox controller ready. Arm controls to use it.";
  setText(ui.gamepadStatus, message);
}

function drawGate() {
  const gate = status?.gate;
  if (!gate) return;
  const canvas = ui.gateMap;
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (!width || !height) return;
  const pixels = window.devicePixelRatio || 1;
  const pixelWidth = Math.round(width * pixels);
  const pixelHeight = Math.round(height * pixels);
  if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
    canvas.width = pixelWidth;
    canvas.height = pixelHeight;
  }
  const context = canvas.getContext("2d");
  context.setTransform(pixels, 0, 0, pixels, 0, 0);
  context.clearRect(0, 0, width, height);
  const scale = Math.min(height / 17.5, width / 11);
  const center = width / 2;
  const gateLine = height / 3;
  context.strokeStyle = "#617a89";
  context.beginPath();
  context.moveTo(center - gate.buoy_half_spacing * scale, gateLine);
  context.lineTo(center + gate.buoy_half_spacing * scale, gateLine);
  context.stroke();
  context.font = "12px system-ui, sans-serif";
  context.textAlign = "center";
  for (const [side, color, label] of [[-1, "#a9db79", "Green"], [1, "#e98083", "Red"]]) {
    const x = center + side * gate.buoy_half_spacing * scale;
    context.fillStyle = color;
    context.beginPath();
    context.arc(x, gateLine, 5, 0, 2 * Math.PI);
    context.fill();
    context.fillText(label, x, gateLine - 11);
  }
  context.save();
  context.translate(center + gate.x * scale, gateLine - gate.y * scale);
  context.rotate(gate.heading);
  const bow = -gate.boat_length * scale / 2;
  const edge = gate.boat_beam * scale / 2;
  context.fillStyle = "#79dfcd";
  context.beginPath();
  context.moveTo(0, bow);
  context.lineTo(edge, bow + 10);
  context.lineTo(edge, -bow);
  context.lineTo(-edge, -bow);
  context.lineTo(-edge, bow + 10);
  context.closePath();
  context.fill();
  context.restore();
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
  if (armed) mode = session.gate ? "Gate run" : "Armed";
  else if (pending) mode = "Arming…";
  else if (occupied) mode = "Controls in use";
  setText(ui.mode, mode);
  setText(ui.notice, notice);

  ui.code.disabled = pending || armed;
  renderArmButtons();
  ui.gate.hidden = !status?.simulated;
  ui.gateMap.hidden = !status?.gate;
  const gate = status?.gate;
  const phase = gate?.phase;
  const tracking = phase === "approach" || phase === "crossing";
  setText(ui.gateStatus, gate ? gate.message + (tracking && !gate.pair_visible
    ? " Using simulated position after the buoys leave view." : "")
    : "Enter the pilot code to start a practice run.");
  drawGate();
  ui.stop.disabled = !codeText();
  ui.power.disabled = ui.budget.disabled = Boolean(session?.gate);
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
  const webSteering = armed && !session.pad && !session.gate;
  ui.joystick.disabled = !webSteering;
  renderJoystick();

  const active = directionsHeld();
  for (const button of ui.directions) {
    button.disabled = !webSteering;
    button.dataset.held = webSteering && active.has(button.dataset.direction);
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

async function arm(event, gate = false) {
  event.preventDefault();
  if ((gate ? ui.gateStart : ui.arm).disabled) return;
  currentPad = findGamepad();
  if (!gamepadCanArm()) return;
  const { buttons } = bindings.xbox;
  const pad = currentPad ? {
    index: currentPad.index, id: currentPad.id,
    up: currentPad.buttons[buttons.thrustUp].pressed,
    down: currentPad.buttons[buttons.thrustDown].pressed,
  } : null;
  const code = codeText();
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), 650);
  armController = controller;
  arming = true;
  notice = "";
  clearInputs();
  render();
  try {
    const data = await request(gate ? "gate" : "arm", { code, signal: controller.signal });
    if (armController !== controller) return;
    if (document.hidden || !document.hasFocus()) {
      stopPilot("Controls stopped when the page lost focus.");
      return;
    }
    session = { code, lease: data.lease, sequence: 0, pad, gate };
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
  padCommand = null;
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
  if (session.pad || session.gate) {
    forward = session.gate ? 0 : (padCommand?.forward ?? 0);
    turn = session.gate ? 0 : (padCommand?.turn ?? 0);
  } else if (joystick.pointer !== null) {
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

function changeThrust(points) {
  ui.power.valueAsNumber = Math.max(
    Number(ui.power.min),
    Math.min(Number(ui.power.max), ui.power.valueAsNumber + points),
  );
}

ui.form.addEventListener("submit", event => arm(event));
ui.gateStart.addEventListener("click", event => arm(event, true));
ui.gamepad.addEventListener("change", pollGamepad);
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
  if (bindings.captureKey(event)) return;
  if (event.code === "Escape" || (event.code === "Space" && (session || arming))) {
    if (event.repeat) return;
    event.preventDefault();
    stopPilot();
    return;
  }
  if (event.ctrlKey || event.altKey || event.metaKey || event.isComposing) return;
  const editing = event.target.isContentEditable
    || event.target instanceof HTMLTextAreaElement || event.target instanceof HTMLSelectElement
    || (event.target instanceof HTMLInputElement && event.target.type !== "range");
  if (editing) return;
  const action = bindings.keyAction(event);
  if (action === "stop") {
    if (event.repeat || (!session && !arming)) return;
    event.preventDefault();
    stopPilot();
    return;
  }
  if (action === "thrustUp" || action === "thrustDown") {
    if (session?.gate) return;
    event.preventDefault();
    if (event.repeat) return;
    changeThrust(action === "thrustUp" ? 5 : -5);
    inputChanged();
    return;
  }
  if (!action || !session || session.pad || session.gate || !status?.firmware_armed
    || event.target instanceof HTMLInputElement) {
    return;
  }
  event.preventDefault();
  if (event.repeat) return;
  resetJoystick();
  heldKeys.set(event.code, action);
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
window.addEventListener("gamepaddisconnected", event => {
  if (session?.pad?.index === event.gamepad.index) stopPilot("Gamepad disconnected. Arm again to drive.");
});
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
new ResizeObserver(drawGate).observe(ui.gateMap);
setInterval(drawHistory, 250);
setInterval(pollGamepad, 40);
setInterval(sendDrive, 100);
setInterval(pollStatus, 500);
pollStatus();

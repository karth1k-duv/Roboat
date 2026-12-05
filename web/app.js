import {
  drawHistory, recordMotorSample, renderMap, renderTelemetry, setText, setupCameraPreviews, setupDashboardTabs,
} from "./dashboard.js";
import { setupBindings, xboxButtons } from "./bindings.js";

const ui = {
  connection: document.querySelector("#connection"),
  mode: document.querySelector("#mode"),
  linkMode: document.querySelector("#link-mode"),
  form: document.querySelector("#pilot-form"),
  password: document.querySelector("#password"),
  arm: document.querySelector("#arm"),
  stop: document.querySelector("#stop"),
  actuatorArm: document.querySelector("#actuator-arm"),
  actuatorState: document.querySelector("#actuator-state"),
  actuatorStatus: document.querySelector("#actuator-status"),
  actuatorPositions: document.querySelectorAll("[data-actuator-position]"),
  gamepad: document.querySelector("#gamepad"),
  gamepadStatus: document.querySelector("#gamepad-status"),
  gamepadHttps: document.querySelector("#gamepad-https"),
  gate: document.querySelector("#gate"),
  gateStart: document.querySelector("#run-gate"),
  gateStatus: document.querySelector("#gate-status"),
  gateMap: document.querySelector("#gate-map"),
  mapView: document.querySelector("#map-view"),
  mapItems: document.querySelector("#map-items"),
  notice: document.querySelector("#notice"),
  power: document.querySelector("#power"),
  powerReading: document.querySelector("#power-reading"),
  powerLimit: document.querySelector("#power-limit"),
  budget: document.querySelector("#budget-amps"),
  budgetReading: document.querySelector("#budget-amps-reading"),
  trim: document.querySelector("#trim"),
  trimReading: document.querySelector("#trim-reading"),
  u92Trim: document.querySelector("#u92-trim"),
  u92TrimReading: document.querySelector("#u92-trim-reading"),
  motorSet: document.querySelector("#motor-set"),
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
const thrustKeys = new Map();
const keyboardThrust = { direction: 0, nextStep: 0 };
const THRUST_HOLD_DELAY_MS = 300;
const THRUST_REPEAT_MS = 150;
const heldPointers = new Map();
const motorHistory = [];
const joystick = { pointer: null, forward: 0, turn: 0, x: 0, y: 0 };
const GAMEPAD_DEAD_ZONE = 0.15;
// Many Xbox sticks top out around 0.85 of full deflection; treat that as full so a fully
// pushed stick reaches 100% instead of about 80%.
const GAMEPAD_FULL_DEFLECTION = 0.85;
let currentPad = null;
let padCommand = null;
let configuredBudget = null;
let status = null;
let liveMap = null;
let readingMap = false;
let session = null;
let arming = false;
let armController = null;
let driveController = null;
let readingStatus = false;
let notice = "";
let switchingMode = false;
let actuatorSession = null;
let actuatorAction = null;
let actuatorHeartbeat = null;
let actuatorArmed = false;
let actuatorNotice = "";
let actuatorPad = null;

function passwordText() {
  return ui.password.value.trim();
}

export function pilotDriveLease() {
  return session && !session.gate && !session.degraded ? session.lease : null;
}

function isPilotTab() {
  return typeof window.gcsIsPilotTab !== "function" || window.gcsIsPilotTab();
}

function canUsePilot() {
  return isPilotTab() && !document.hidden && document.hasFocus();
}

function isCompactMonitor() {
  return document.documentElement.dataset.compactMonitor === "true";
}

function directionsHeld() {
  return new Set([...heldKeys.values(), ...heldPointers.values()]);
}

function updateStatus(data) {
  if (status?.simulated !== data?.simulated && data) motorHistory.length = 0;
  if (data?.simulated !== status?.simulated) liveMap = null;
  status = data;
  recordMotorSample(motorHistory, data);
  document.dispatchEvent(new CustomEvent("gcs:pilot-status", { detail: data }));
}

function renderJoystick() {
  const displayedPad = session?.pad ? padCommand
    : !session && !arming && currentPad && canUsePilot() ? gamepadInput(currentPad) : null;
  const radius = displayedPad ? joystickRadius(ui.joystick.offsetWidth) : 0;
  const x = displayedPad ? displayedPad.turn * radius : joystick.x;
  const y = displayedPad ? -displayedPad.forward * radius : joystick.y;
  ui.knob.style.transform = `translate(${x}px, ${y}px)`;
  ui.joystick.dataset.held = joystick.pointer !== null || Boolean(displayedPad && (x || y));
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

function gamepadInput(pad) {
  const { stick } = bindings.xbox;
  const x = pad.axes[stick];
  const y = pad.axes[stick + 1];
  const radius = Math.hypot(x, y);
  const magnitude = Math.min(1, (radius - GAMEPAD_DEAD_ZONE) / (GAMEPAD_FULL_DEFLECTION - GAMEPAD_DEAD_ZONE));
  const scale = radius > GAMEPAD_DEAD_ZONE ? magnitude / radius : 0;
  return { forward: -y * scale, turn: x * scale };
}

function gamepadCanArm() {
  const { buttons } = bindings.xbox;
  return !ui.gamepad.checked || Boolean(currentPad && gamepadCentered(currentPad)
    && !currentPad.buttons[buttons.enable].pressed && !currentPad.buttons[buttons.stop].pressed);
}

function pollGamepad() {
  const active = canUsePilot();
  currentPad = findGamepad();
  if (currentPad) {
    const { actuator, stop } = bindings.xbox.buttons;
    const pressed = currentPad.buttons[actuator].pressed;
    const samePad = actuatorPad?.index === currentPad.index && actuatorPad.button === actuator;
    if (currentPad.buttons[stop].pressed && (actuatorSession || actuatorAction)) {
      stopPilot("Stopped from the gamepad.");
      return;
    }
    if (active && samePad && pressed && !actuatorPad.pressed) toggleActuator();
    actuatorPad = { index: currentPad.index, button: actuator, pressed };
  } else {
    if (actuatorPad && (actuatorSession || actuatorAction)) {
      actuatorPad = null;
      stopPilot("Gamepad disconnected. Arm again.");
      return;
    }
    actuatorPad = null;
  }
  if (session?.pad) {
    if (!currentPad) {
      stopPilot("Gamepad disconnected. Arm again to drive.");
      return;
    }
    const { buttons } = bindings.xbox;
    if (currentPad.buttons[buttons.stop].pressed) {
      stopPilot("Stopped from the gamepad.");
      return;
    }
    const up = currentPad.buttons[buttons.thrustUp].pressed;
    const down = currentPad.buttons[buttons.thrustDown].pressed;
    const pressed = Number(up && !session.pad.up) - Number(down && !session.pad.down);
    session.pad.up = up;
    session.pad.down = down;
    if (!active) return;
    const enable = currentPad.buttons[buttons.enable].pressed;
    if (session.gate && enable) {
      stopPilot("Gate run stopped. Release " + xboxButtons[buttons.enable] + " and arm manual controls.");
      return;
    }
    const previouslyDriving = Boolean(padCommand);
    if (!session.gate && status?.firmware_armed && enable && (padCommand || gamepadCentered(currentPad))) {
      padCommand = gamepadInput(currentPad);
    } else {
      padCommand = null;
    }
    const held = Number(up) - Number(down);
    const direction = !session.gate && status?.firmware_armed && held
      && (pressed === held || session.pad.thrust.direction === held) ? held : 0;
    const changedThrust = repeatThrust(session.pad.thrust, direction);
    if (changedThrust || (previouslyDriving && !padCommand)) inputChanged();
  }
  updateKeyboardThrust();
  renderJoystick();
  renderArmButtons();
}

function renderArmButtons() {
  const busy = Boolean(session || arming || status?.armed || status?.firmware_armed);
  const canArm = !isCompactMonitor() && canUsePilot() && status?.online && !modeChanging() && !busy && passwordText() && gamepadCanArm();
  ui.arm.disabled = !canArm;
  ui.gateStart.disabled = !canArm || !status?.simulated;
  ui.gamepad.disabled = Boolean(session || arming);
  bindings.lock(busy || actuatorArmed || Boolean(actuatorAction));
  ui.gamepadStatus.hidden = !ui.gamepad.checked;
  ui.gamepadHttps.hidden = window.isSecureContext || !status?.https_port;
  if (!ui.gamepadHttps.hidden) {
    ui.gamepadHttps.href = `https://${window.location.hostname}:${status.https_port}/`;
  }
  if (!ui.gamepad.checked) return;
  const { stick, buttons } = bindings.xbox;
  const driveStick = stick === 0 ? "Left stick" : "Right stick";
  const enable = xboxButtons[buttons.enable];
  const stop = xboxButtons[buttons.stop];
  let message = "Plug in the controller and press a button to connect.";
  if (!window.isSecureContext) message = status?.https_port
    ? "Xbox access requires the Roboat certificate on this device."
    : "Open the pilot page through localhost or HTTPS for gamepad access.";
  else if (session?.gate) message = `${stop} stops. ${enable} requests manual takeover.`;
  else if (padCommand) message = `${driveStick} steers. Release ${enable} to brake. ${stop} disarms.`;
  else if (session?.pad) message = `Center the ${driveStick.toLowerCase()} and hold ${enable} to steer.`;
  else if (currentPad && !gamepadCanArm()) message = `Center the stick and release ${enable} and ${stop} before arming.`;
  else if (currentPad) message = "Xbox controller ready. Arm controls to use it.";
  setText(ui.gamepadStatus, message);
}

async function pollLiveMap() {
  if (status?.simulated || !status || !isPilotTab() || ui.mapView.hidden || document.hidden || readingMap) return;
  readingMap = true;
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 650);
  try {
    liveMap = await request("map", { signal: controller.signal });
  } catch {
    liveMap = null;
  } finally {
    clearTimeout(timeout);
    readingMap = false;
    render();
  }
}

function render() {
  const online = Boolean(status?.online);
  const occupied = Boolean(status?.armed || status?.firmware_armed);
  const armed = Boolean(session && status?.firmware_armed);
  const pending = arming || Boolean(session && !armed);

  ui.connection.dataset.online = online;
  setText(ui.connection, modeChanging() ? "Switching mode"
    : online ? (status.simulated ? "Simulation" : "Arduino online")
    : status ? (status.simulated ? "Starting simulation" : "Arduino offline") : "Server offline");
  if (status) ui.linkMode.value = status.simulated ? "simulation" : "realtime";
  ui.linkMode.disabled = isCompactMonitor() || !status || !passwordText() || modeChanging();
  ui.mode.dataset.armed = armed;
  let mode = "Disarmed";
  if (armed) mode = session.gate ? "Gate run" : "Armed";
  else if (pending) mode = "Arming…";
  else if (occupied) mode = "Controls in use";
  setText(ui.mode, mode);
  const linkPaused = Boolean(session && (session.degraded || (session.lastReply && performance.now() - session.lastReply > 350)))
    || Boolean(status?.armed && status.link_paused);
  setText(ui.notice, notice || (linkPaused ? "Link paused · motors stopped" : ""));

  ui.password.disabled = pending || armed || modeChanging() || Boolean(actuatorSession || actuatorAction);
  renderArmButtons();
  renderActuator();
  ui.gate.hidden = isCompactMonitor() || !status?.simulated;
  drawMap();
  ui.stop.disabled = !(passwordText() || session || arming || actuatorSession || actuatorAction);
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
  for (const [slider, reading] of [[ui.trim, ui.trimReading], [ui.u92Trim, ui.u92TrimReading]]) {
    const trim = slider.valueAsNumber;
    setText(reading, trim > 0 ? `Right −${trim}%` : trim < 0 ? `Left −${-trim}%` : "Even");
  }
  renderTelemetry(ui, status);
  const webSteering = armed && canUsePilot() && !session.pad && !session.gate;
  ui.joystick.disabled = !webSteering;
  renderJoystick();

  const active = directionsHeld();
  for (const button of ui.directions) {
    button.disabled = !webSteering;
    button.dataset.held = webSteering && active.has(button.dataset.direction);
  }
}

async function request(path, { password, body, signal, keepalive = false } = {}) {
  const headers = {};
  if (password) headers["X-Pilot-Password"] = password;
  if (body) headers["Content-Type"] = "application/json";
  const response = await fetch("/api/" + path, {
    method: password ? "POST" : "GET",
    headers,
    body: body ? JSON.stringify(body) : undefined,
    signal,
    keepalive,
    cache: "no-store",
  });
  const data = await response.json();
  if (!response.ok) throw Object.assign(new Error(data.error), { status: response.status });
  return data;
}

function renderActuator() {
  const info = status?.actuator;
  const ready = !isCompactMonitor() && Boolean(info?.online && passwordText() && !modeChanging());
  ui.actuatorArm.disabled = !ready || actuatorArmed || Boolean(actuatorAction || info?.pending);
  for (const button of ui.actuatorPositions) {
    button.disabled = !ready || !actuatorArmed || Boolean(actuatorAction);
  }
  ui.actuatorState.dataset.armed = actuatorArmed;
  setText(ui.actuatorState, actuatorArmed ? "Armed" : "Disarmed");
  const label = status?.simulated ? "Simulated position" : "Commanded position";
  const position = { A: "Up", B: "Down" }[info?.position] ?? "unknown";
  setText(ui.actuatorStatus, actuatorNotice || (info?.online
    ? `${label} ${position}. Arm for one position change.`
    : "Servo link unavailable."));
}

function clearActuator(message = "") {
  actuatorAction?.abort();
  actuatorHeartbeat?.abort();
  actuatorAction = actuatorHeartbeat = actuatorSession = null;
  actuatorArmed = false;
  actuatorNotice = message;
}

async function actuatorRequest(action, position) {
  if (!canUsePilot() || actuatorAction) return;
  if (action === "arm" ? ui.actuatorArm.disabled : !actuatorArmed) return;
  const password = actuatorSession?.password || passwordText();
  const controller = new AbortController();
  actuatorHeartbeat?.abort();
  actuatorHeartbeat = null;
  actuatorAction = controller;
  actuatorNotice = "";
  if (action === "position") actuatorArmed = false;
  const timer = setTimeout(() => controller.abort(), 250);
  render();
  try {
    const data = await request("actuator/" + action, {
      password, body: { lease: actuatorSession?.lease, position }, signal: controller.signal,
    });
    if (actuatorAction !== controller) return;
    if (action === "arm") actuatorSession = { password, lease: data.lease };
    actuatorSession.lastConfirmed = performance.now();
    actuatorSession.timeout = data.heartbeat_timeout_ms === undefined ? 350 : data.heartbeat_timeout_ms;
    actuatorArmed = data.armed;
    if (status) status.actuator = data;
  } catch (error) {
    if (actuatorAction !== controller) return;
    clearActuator(error.name === "AbortError" ? "Servo request timed out." : error.message);
  } finally {
    clearTimeout(timer);
    if (actuatorAction === controller) actuatorAction = null;
    render();
    sendActuatorHeartbeat();
  }
}

async function sendActuatorHeartbeat() {
  if (!actuatorSession || actuatorHeartbeat || actuatorAction || document.hidden) return;
  const controller = new AbortController();
  actuatorHeartbeat = controller;
  const timer = setTimeout(() => controller.abort(), 200);
  const active = actuatorSession;
  const { password, lease } = active;
  try {
    const data = await request("actuator/heartbeat", { password, body: { lease }, signal: controller.signal });
    if (actuatorHeartbeat !== controller) return;
    active.lastConfirmed = performance.now();
    actuatorArmed = data.armed;
    if (status) status.actuator = data;
  } catch (error) {
    if (actuatorHeartbeat !== controller) return;
    if (error.status) {
      clearActuator(error.message);
    } else if (active.timeout !== null && performance.now() - active.lastConfirmed >= active.timeout) {
      clearActuator("Servo heartbeat timed out. Arm again.");
    }
  } finally {
    clearTimeout(timer);
    if (actuatorHeartbeat === controller) actuatorHeartbeat = null;
    render();
  }
}

// One gamepad press arms the actuator if needed, then makes its single
// position change; the server disarms the actuator after that change.
async function toggleActuator() {
  if (!actuatorArmed) {
    if (ui.actuatorArm.disabled) return;
    await actuatorRequest("arm");
    if (!actuatorArmed) return;
  }
  actuatorRequest("position", status?.actuator?.position === "B" ? "A" : "B");
}

async function pollStatus(checkArmed = false) {
  if ((session && !checkArmed) || arming || switchingMode || readingStatus || document.hidden) return;
  const active = session;
  const previous = status;
  readingStatus = true;
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), 650);
  try {
    const data = await request("status", { signal: controller.signal });
    setupCameraPreviews(data.camera_previews);
    if (session === active && status === previous && !arming && !switchingMode) updateStatus(data);
  } catch {
    if (!session && !arming && !switchingMode) updateStatus(null);
  } finally {
    clearTimeout(timer);
    readingStatus = false;
    render();
  }
}

async function arm(event, gate = false) {
  event.preventDefault();
  if (!canUsePilot() || (gate ? ui.gateStart : ui.arm).disabled) return;
  currentPad = findGamepad();
  if (!gamepadCanArm()) return;
  const { buttons } = bindings.xbox;
  const pad = currentPad ? {
    index: currentPad.index, id: currentPad.id,
    up: currentPad.buttons[buttons.thrustUp].pressed,
    down: currentPad.buttons[buttons.thrustDown].pressed,
    thrust: { direction: 0, nextStep: 0 },
  } : null;
  const password = passwordText();
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), 650);
  armController = controller;
  arming = true;
  notice = "";
  clearKeyboardThrust();
  clearInputs();
  render();
  try {
    const data = await request(gate ? "gate" : "arm", { password, signal: controller.signal });
    if (armController !== controller) return;
    if (gate && !canUsePilot()) {
      stopPilot(isPilotTab() ? "Controls stopped when the page lost focus." : "Controls stopped when leaving Pilot.");
      return;
    }
    session = { password, lease: data.lease, sequence: 0, pad, gate };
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

function releaseControls() {
  clearKeyboardThrust();
  clearActuator();
  session = null;
  arming = false;
  armController?.abort();
  armController = null;
  driveController?.abort();
  driveController = null;
  clearInputs();
}

function modeChanging() {
  return switchingMode || Boolean(status?.mode_transition);
}

async function changeLinkMode() {
  if (isCompactMonitor() || !status || modeChanging() || !passwordText()) return;
  const mode = ui.linkMode.value;
  const password = session?.password || actuatorSession?.password || passwordText();
  releaseControls();
  switchingMode = true;
  notice = "";
  render();
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), 650);
  try {
    updateStatus(await request("mode", { password, body: { mode }, signal: controller.signal }));
  } catch (error) {
    notice = error.name === "AbortError" ? "Mode request timed out." : error.message;
  } finally {
    clearTimeout(timer);
    switchingMode = false;
    render();
    pollStatus();
  }
}

function stopPilot(message = "Controls stopped.") {
  const password = session?.password || actuatorSession?.password || passwordText();
  releaseControls();
  notice = message;
  render();
  if (!password) return;
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), 650);
  request("stop", { password, signal: controller.signal, keepalive: true })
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
  if (!session) return;
  if (driveController && !replace) return;
  driveController?.abort();
  const controller = new AbortController();
  driveController = controller;
  const timer = setTimeout(() => controller.abort(), 250);
  let forward = 0;
  let turn = 0;
  // After a failed reply, send neutral until the server answers again.
  if (canUsePilot() && !session.gate && !session.degraded) {
    if (session.pad) {
      forward = padCommand?.forward ?? 0;
      turn = padCommand?.turn ?? 0;
    } else if (joystick.pointer !== null) {
      forward = joystick.forward;
      turn = joystick.turn;
    } else {
      const held = directionsHeld();
      forward = Number(held.has("forward")) - Number(held.has("reverse"));
      turn = Number(held.has("right")) - Number(held.has("left"));
    }
  }
  const body = {
    lease: session.lease,
    seq: ++session.sequence,
    forward,
    turn,
    power: ui.power.valueAsNumber,
    budget_amps: ui.budget.valueAsNumber,
    trim: ui.trim.valueAsNumber,
    u92_trim: ui.u92Trim.valueAsNumber,
    motors: ui.motorSet.value,
  };
  try {
    const data = await request("drive", { password: session.password, body, signal: controller.signal });
    if (driveController === controller) {
      // The server holds the motors at zero after a lapse until it sees one neutral packet.
      session.degraded = Boolean(data.link_paused);
      session.lastReply = performance.now();
      updateStatus(data);
      if (!data.armed) stopPilot("Control ended. Arm again to drive.");
      else render();
    }
  } catch (error) {
    if (driveController !== controller) return;
    if (session.gate || (error.status >= 400 && error.status < 500)) {
      const message = error.name === "Error" ? error.message : "Control link lost. Arm again to drive.";
      stopPilot(message);
    } else {
      session.degraded = true;
      render();
      pollStatus(true);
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

function repeatThrust(repeat, direction) {
  const now = performance.now();
  const changedDirection = direction !== repeat.direction;
  repeat.direction = direction;
  if (!direction || (!changedDirection && now < repeat.nextStep)) return false;
  repeat.nextStep = now + (changedDirection ? THRUST_HOLD_DELAY_MS : THRUST_REPEAT_MS);
  const previous = ui.power.valueAsNumber;
  const next = Math.max(
    Number(ui.power.min),
    Math.min(Number(ui.power.max), previous + direction * 5),
  );
  if (next === previous) return false;
  ui.power.valueAsNumber = next;
  return true;
}

function updateKeyboardThrust() {
  if (!thrustKeys.size || session?.gate || modeChanging() || !canUsePilot()) {
    keyboardThrust.direction = 0;
    return;
  }
  const directions = new Set(thrustKeys.values());
  const direction = Number(directions.has(1)) - Number(directions.has(-1));
  if (repeatThrust(keyboardThrust, direction)) inputChanged();
}

function clearKeyboardThrust() {
  thrustKeys.clear();
  keyboardThrust.direction = 0;
}

ui.form.addEventListener("submit", event => arm(event));
ui.gateStart.addEventListener("click", event => arm(event, true));
ui.gamepad.addEventListener("change", pollGamepad);
ui.password.addEventListener("input", render);
ui.power.addEventListener("input", inputChanged);
ui.budget.addEventListener("input", inputChanged);
// Balance and motor choice are per-boat settings, so they persist in this browser.
for (const [control, key, fallback] of [
  [ui.trim, "roboat.motor-trim.v1", "0"],
  [ui.u92Trim, "roboat.u92-trim.v1", "0"],
  [ui.motorSet, "roboat.motor-set.v1", "all"],
]) {
  control.value = localStorage.getItem(key) ?? fallback;
  if (!control.value) control.value = fallback;
  control.addEventListener(control === ui.motorSet ? "change" : "input", () => {
    localStorage.setItem(key, control.value);
    inputChanged();
  });
}
ui.stop.addEventListener("click", () => stopPilot());
ui.linkMode.addEventListener("change", changeLinkMode);
ui.actuatorArm.addEventListener("click", () => actuatorRequest("arm"));
for (const button of ui.actuatorPositions) {
  button.addEventListener("click", () => actuatorRequest("position", button.dataset.actuatorPosition));
}

function joystickRadius(width) {
  return Math.max(1, (width - ui.knob.offsetWidth) / 2 - 9);
}

function moveJoystick(event) {
  const bounds = ui.joystick.getBoundingClientRect();
  const radius = joystickRadius(bounds.width);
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
  if (!canUsePilot() || ui.joystick.disabled || event.button !== 0 || joystick.pointer !== null) return;
  event.preventDefault();
  clearInputs();
  joystick.pointer = event.pointerId;
  ui.joystick.setPointerCapture(event.pointerId);
  moveJoystick(event);
  inputChanged();
});
ui.joystick.addEventListener("pointermove", event => {
  if (canUsePilot() && joystick.pointer === event.pointerId) moveJoystick(event);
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
    if (!canUsePilot() || button.disabled || event.button !== 0) return;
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

function isEditing(target) {
  return target.isContentEditable
    || target instanceof HTMLTextAreaElement || target instanceof HTMLSelectElement
    || (target instanceof HTMLInputElement && target.type !== "range");
}

window.addEventListener("focusin", event => {
  if (isEditing(event.target)) clearKeyboardThrust();
});

window.addEventListener("keydown", event => {
  // Esc stops from anywhere. Space stops an active Go-to-point run or Pilot controls.
  const gotoDriving = status?.drive_source === "goto";
  if (event.code === "Escape" || (event.code === "Space" && (gotoDriving ||
      (canUsePilot() && !isEditing(event.target) && (session || arming || actuatorSession || actuatorAction))))) {
    if (event.repeat) return;
    event.preventDefault();
    stopPilot();
    return;
  }
  if (!canUsePilot()) return;
  if (bindings.captureKey(event)) return;
  if (event.ctrlKey || event.altKey || event.metaKey || event.isComposing) return;
  if (isEditing(event.target)) return;
  const action = bindings.keyAction(event);
  if (action === "actuator" && actuatorArmed) {
    event.preventDefault();
    if (!event.repeat) toggleActuator();
    return;
  }
  if (action === "stop") {
    if (event.repeat || (!session && !arming && !actuatorSession && !actuatorAction)) return;
    event.preventDefault();
    stopPilot();
    return;
  }
  if (action === "thrustUp" || action === "thrustDown") {
    if (session?.gate || modeChanging()) return;
    event.preventDefault();
    if (event.repeat) return;
    thrustKeys.set(event.code, action === "thrustUp" ? 1 : -1);
    updateKeyboardThrust();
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
  if (!canUsePilot()) {
    clearKeyboardThrust();
    heldKeys.clear();
    return;
  }
  if (thrustKeys.delete(event.code)) {
    event.preventDefault();
    updateKeyboardThrust();
  }
  if (heldKeys.delete(event.code)) {
    event.preventDefault();
    inputChanged();
  }
});

function leaveControls(message = "Controls stopped when the page lost focus.") {
  clearKeyboardThrust();
  clearInputs();
  // The servo session is short-lived; leaving Pilot still ends it.
  if (actuatorSession || actuatorAction) clearActuator("Servo disarmed when leaving Pilot.");
  if (session?.pad) session.pad.thrust.direction = 0;
  if (session?.gate) stopPilot(message);
  else inputChanged();
}

window.addEventListener("blur", () => leaveControls());
// Closing or navigating away ends the session; only tab and focus changes keep it.
window.addEventListener("pagehide", () => {
  if (session || arming || actuatorSession || actuatorAction) stopPilot("Controls stopped when leaving the page.");
  else leaveControls();
});
window.addEventListener("focus", render);
window.addEventListener("gamepaddisconnected", event => {
  if (session?.pad?.index === event.gamepad.index) stopPilot("Gamepad disconnected. Arm again to drive.");
  else if (actuatorPad?.index === event.gamepad.index && actuatorSession) {
    stopPilot("Gamepad disconnected. Arm again.");
  }
});
document.addEventListener("visibilitychange", () => {
  if (document.hidden) leaveControls();
  else pollStatus();
});

function drawMotorHistory() {
  drawHistory(ui.history, motorHistory, status?.max_power || Number(ui.power.max));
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

setupDashboardTabs(id => {
  if (id === "tab-map") {
    liveMap = null;
    render();
    pollLiveMap();
  }
});

document.addEventListener("gcs:tab", event => {
  if (event.detail?.tab !== "pilot") leaveControls("Controls stopped when leaving Pilot.");
  else render();
});

document.addEventListener("gcs:layout", event => {
  if (event.detail?.monitor && (session || arming || actuatorSession || actuatorAction)) {
    stopPilot("Controls stopped when switching to Monitor.");
  }
  render();
});

function drawMap() {
  renderMap(ui.gateMap, ui.mapItems, ui.gateStatus, status, liveMap, "Simulation · Run the gate to plot both buoys.");
}

new ResizeObserver(drawMotorHistory).observe(ui.history);
new ResizeObserver(drawMap).observe(ui.gateMap);
setInterval(drawMotorHistory, 250);
setInterval(pollGamepad, 40);
setInterval(sendDrive, 100);
setInterval(sendActuatorHeartbeat, 80);
setInterval(pollStatus, 100);
setInterval(pollLiveMap, 500);
pollStatus();

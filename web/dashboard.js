export function setText(element, value) {
  if (element.textContent !== value) element.textContent = value;
}

// Canvas text uses the page's own type tokens (--font-ui / --font-mono in gcs-shell.css).
let rootStyle;
export function canvasFont(size, token = "--font-mono", weight = 400) {
  rootStyle ??= getComputedStyle(document.documentElement);
  const family = rootStyle.getPropertyValue(token).trim() || (token === "--font-ui" ? "system-ui, sans-serif" : "monospace");
  return `${weight} ${size}px ${family}`;
}

function pwmText(status, pwm) {
  if (!status?.online) return "—";
  if (pwm === 0) return "0% · Brake";
  return Math.round(Math.abs(pwm) * 100 / 255) + "% · " + (pwm > 0 ? "Fwd" : "Rev");
}

function mapObjects(status, liveMap) {
  if (!status) return [];
  if (!status.simulated) return liveMap?.objects ?? [];
  const gate = status.gate;
  if (!gate) return [];
  const sin = Math.sin(gate.heading);
  const cos = Math.cos(gate.heading);
  return [
    [-gate.buoy_half_spacing, "Green buoy", "#a9db79"],
    [gate.buoy_half_spacing, "Red buoy", "#e98083"],
  ].map(([x, label, color]) => ({
    label, color, kind: "buoy",
    starboard_m: (x - gate.x) * cos + gate.y * sin,
    ahead_m: (x - gate.x) * sin - gate.y * cos,
  }));
}

// Squares fixed to the simulated water, so they slide and turn as the boat moves.
function drawWaterCheckerboard(context, pose, origin, scale, cell, reach) {
  const sin = Math.sin(pose.heading);
  const cos = Math.cos(pose.heading);
  const screen = (x, y) => {
    const dx = x - pose.x;
    const dy = y - pose.y;
    return [origin.x + (dx * cos - dy * sin) * scale, origin.y - (dx * sin + dy * cos) * scale];
  };
  const first = value => Math.floor((value - reach) / cell);
  const last = value => Math.ceil((value + reach) / cell);
  for (let i = first(pose.x); i <= last(pose.x); i++) {
    for (let j = first(pose.y); j <= last(pose.y); j++) {
      context.fillStyle = (i + j) % 2 ? "#0b0b0b" : "#1c1c1c";
      const corners = [[i, j], [i + 1, j], [i + 1, j + 1], [i, j + 1]]
        .map(([a, b]) => screen(a * cell, b * cell));
      context.beginPath();
      context.moveTo(...corners[0]);
      for (const corner of corners.slice(1)) context.lineTo(...corner);
      context.closePath();
      context.fill();
    }
  }
}

function drawGate(canvas, mapItems, status, liveMap) {
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (!width || !height) return;
  const markers = mapObjects(status, liveMap);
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
  const side = Math.max(5, ...markers.map(marker => Math.abs(marker.starboard_m) + 1));
  const ahead = Math.max(10, ...markers.map(marker => marker.ahead_m + 1));
  const astern = Math.max(4, ...markers.map(marker => -marker.ahead_m + 1));
  const scale = Math.min((width - 48) / (2 * side), (height - 64) / (ahead + astern));
  if (scale <= 0) return;
  const origin = { x: width / 2, y: 32 + (height - 64) * ahead / (ahead + astern) };
  const cell = Math.max(1, Math.ceil(28 / scale));
  const pose = status?.simulated ? status.gate : null;
  if (pose) {
    drawWaterCheckerboard(context, pose, origin, scale, cell, Math.hypot(width, height) / scale);
  } else {
    context.strokeStyle = "#232323";
    context.beginPath();
    for (let x = origin.x % (cell * scale); x < width; x += cell * scale) {
      context.moveTo(x, 0);
      context.lineTo(x, height);
    }
    for (let y = origin.y % (cell * scale); y < height; y += cell * scale) {
      context.moveTo(0, y);
      context.lineTo(width, y);
    }
    context.stroke();
  }
  context.font = canvasFont(14, "--font-ui");
  context.fillStyle = "#a39e93";
  context.textAlign = "left";
  context.fillText("Ahead ↑", 14, 22);
  context.fillText("Port", 14, height - 14);
  context.textAlign = "right";
  context.fillText("Starboard", width - 14, height - 14);
  context.textAlign = "center";
  context.fillText(`${cell} m per grid square`, origin.x, height - 14);

  context.fillStyle = "#c49c4d";
  context.beginPath();
  context.moveTo(origin.x, origin.y - 13);
  context.lineTo(origin.x + 8, origin.y - 4);
  context.lineTo(origin.x + 8, origin.y + 12);
  context.lineTo(origin.x - 8, origin.y + 12);
  context.lineTo(origin.x - 8, origin.y - 4);
  context.closePath();
  context.fill();
  context.fillText("Boat", origin.x, origin.y + 26);
  for (const marker of markers) {
    const x = origin.x + marker.starboard_m * scale;
    const y = origin.y - marker.ahead_m * scale;
    context.fillStyle = marker.color ?? (marker.kind === "buoy" ? "#e9ce98" : "#f4f1ea");
    context.beginPath();
    if (marker.kind === "buoy") context.arc(x, y, 5, 0, 2 * Math.PI);
    else context.rect(x - 5, y - 5, 10, 10);
    context.fill();
    context.fillText(marker.label, Math.max(60, Math.min(width - 60, x)), y - 10, 116);
  }

  const labels = markers.slice(0, 6).map(marker => {
    const at = Math.hypot(marker.starboard_m, marker.ahead_m).toFixed(1);
    return `${marker.label} · ${at} m`;
  });
  const signature = JSON.stringify(labels);
  if (mapItems.dataset.labels !== signature) {
    mapItems.dataset.labels = signature;
    mapItems.replaceChildren(...labels.map(label => {
      const item = document.createElement("li");
      item.textContent = label;
      return item;
    }));
    mapItems.hidden = !labels.length;
  }
}

export function renderMap(canvas, items, message, status, liveMap, idleMessage) {
  const gate = status?.gate;
  const phase = gate?.phase;
  const tracking = phase === "approach" || phase === "crossing";
  setText(message, gate ? gate.message + (tracking && !gate.pair_visible
    ? " Using simulated position after the buoys leave view." : "")
    : status?.simulated ? idleMessage
      : liveMap?.state === "current" ? (liveMap.objects.length
        ? "Live detections · distances from the boat." : "Live feed · no mapped objects.")
      : liveMap?.state === "stale" ? "Detection feed is stale. Waiting for a fresh snapshot."
      : liveMap?.state === "unavailable" ? "Waiting for a valid detection snapshot."
      : "No live detections. A calibrated detection feed is required.");
  drawGate(canvas, items, status, liveMap);
}

export function renderTelemetry(ui, status) {
  const amps = value => typeof value === "number" ? value.toFixed(1) + " A" : "— A";
  setText(ui.leftEstimate, "Est. " + amps(status?.estimated_amps_left));
  setText(ui.rightEstimate, "Est. " + amps(status?.estimated_amps_right));
  setText(ui.totalEstimate, amps(status?.estimated_amps_total));
  setText(ui.left, pwmText(status, status?.left));
  setText(ui.right, pwmText(status, status?.right));
}

export function attachCameraImage(image, path, streamUrl, onSignal = () => {}) {
  let active = false;
  let streaming = false;
  let timer = null;
  let requestedAt = 0;
  let retryStreamAt = 0;
  image.hidden = true;

  function startStream() {
    streaming = true;
    image.src = `${streamUrl}?t=${Date.now()}`;
  }

  function poll() {
    if (!active || streaming) return;
    const now = Date.now();
    if (streamUrl && now >= retryStreamAt) {
      startStream();
      return;
    }
    if (!requestedAt || now - requestedAt >= 1500) {
      requestedAt = now;
      image.src = `${path}?t=${now}`;
    }
    timer = setTimeout(poll, 500);
  }

  function showSignal(available) {
    image.hidden = !available;
    onSignal(available);
  }

  image.addEventListener("load", () => {
    if (!active) return;
    requestedAt = 0;
    showSignal(true);
  });
  image.addEventListener("error", () => {
    if (!active) return;
    requestedAt = 0;
    showSignal(false);
    if (streaming) {
      streaming = false;
      retryStreamAt = Date.now() + 5000;
      poll();
    }
  });

  return function setActive(next) {
    if (next === active) return;
    active = next;
    if (!active) {
      clearTimeout(timer);
      streaming = false;
      image.removeAttribute("src");
      requestedAt = 0;
      showSignal(false);
      return;
    }
    retryStreamAt = 0;
    poll();
  };
}

export function setupCameraPreviews(paths = []) {
  const panel = document.querySelector("#camera-views");
  const grid = panel.querySelector(".camera-grid");
  if (grid.childElementCount || !paths.length) return;
  document.querySelector("#camera-empty").hidden = true;
  paths.forEach((path, index) => {
    const figure = document.createElement("figure");
    figure.dataset.cameraUrl = path;
    const caption = document.createElement("figcaption");
    const image = document.createElement("img");
    const label = () => figure.dataset.cameraName || `Bow camera ${index + 1}`;
    image.alt = label();
    caption.textContent = `${label()} · Waiting for frames`;
    figure.append(image, caption);
    grid.append(figure);

    const setActive = attachCameraImage(image, path, path.replace(/\.jpg$/, ".mjpg"), available => {
      image.alt = label();
      caption.textContent = available ? label() : `${label()} · No signal`;
    });
    function refresh() {
      setActive(!document.hidden && !figure.closest("[hidden]"));
    }
    const visibility = new MutationObserver(refresh);
    for (let node = figure; node; node = node.parentElement) {
      visibility.observe(node, { attributes: true, attributeFilter: ["hidden"] });
    }
    document.addEventListener("visibilitychange", refresh);
    refresh();
  });
}

export function drawHistory(canvas, motorHistory, maximum) {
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
  context.font = canvasFont(14);
  context.lineWidth = 1;
  context.fillStyle = "#a39e93";
  context.textAlign = "left";
  context.fillText("PWM %", 0, 12);

  for (let tick = 0; tick <= 5; tick++) {
    const y = plot.y + plot.height * tick / 5;
    context.beginPath();
    context.strokeStyle = "#323232";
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
  for (const [motor, color] of [["left", "#c1a447"], ["right", "#f4f1ea"]]) {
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

export function recordMotorSample(motorHistory, status) {
  const now = performance.now();
  motorHistory.push({
    time: now,
    left: status?.online ? status.left : null,
    right: status?.online ? status.right : null,
  });
  while (motorHistory.length && motorHistory[0].time < now - 60000) motorHistory.shift();
}

export function setupDashboardTabs(onChange) {
  const dashboardTabs = [...document.querySelectorAll(".dashboard-tabs [role=tab]")];
  function showDashboardTab(selected) {
    for (const tab of dashboardTabs) {
      const active = tab === selected;
      tab.setAttribute("aria-selected", String(active));
      tab.tabIndex = active ? 0 : -1;
      document.getElementById(tab.getAttribute("aria-controls")).hidden = !active;
    }
    onChange(selected.id);
  }
  for (const tab of dashboardTabs) {
    tab.addEventListener("click", () => showDashboardTab(tab));
    tab.addEventListener("keydown", event => {
      const visibleTabs = dashboardTabs.filter(item => !item.hidden);
      const index = visibleTabs.indexOf(tab);
      const length = visibleTabs.length;
      const next = {
        ArrowLeft: (index + length - 1) % length, ArrowRight: (index + 1) % length,
        Home: 0, End: length - 1,
      }[event.key];
      if (next === undefined) return;
      event.preventDefault();
      event.stopPropagation();
      visibleTabs[next].focus();
      showDashboardTab(visibleTabs[next]);
    });
  }
}

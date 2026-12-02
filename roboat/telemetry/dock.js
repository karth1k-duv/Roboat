const status = document.querySelector("#status");
const streams = document.querySelector("#streams");
const run = document.querySelector("#run");
const cards = new Map();

function makeCard(stream) {
  const article = document.createElement("article");
  const title = document.createElement("h2");
  const boot = document.createElement("small");
  const stats = document.createElement("dl");
  const values = ["Illuminance", "Delivery", "Missing", "Last sample age", "Link"].map(label => {
    const group = document.createElement("div");
    const term = document.createElement("dt");
    const value = document.createElement("dd");
    term.textContent = label;
    group.append(term, value);
    stats.append(group);
    return value;
  });
  const chart = document.createElement("canvas");
  chart.setAttribute("role", "img");
  chart.setAttribute("aria-label", "Illuminance by sample sequence, with gaps for missing readings");
  title.textContent = stream.device;
  boot.textContent = "Boot " + stream.boot;
  article.append(title, boot, stats, chart);
  streams.append(article);
  return {values, chart};
}

function plot(chart, samples) {
  const width = chart.clientWidth;
  const height = chart.clientHeight;
  const ratio = window.devicePixelRatio || 1;
  chart.width = Math.round(width * ratio);
  chart.height = Math.round(height * ratio);
  const context = chart.getContext("2d");
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  const min = samples[0].sequence;
  const span = Math.max(1, samples.at(-1).sequence - min);
  const peak = Math.max(1, ...samples.map(sample => sample.lux ?? 0));
  const baseline = height - 24;
  const x = sample => 42 + ((sample.sequence - min) / span) * (width - 56);
  const y = sample => baseline - sample.lux / peak * (baseline - 18);
  context.fillStyle = "#b0c8d2";
  context.font = "11px system-ui";
  context.fillText(Math.round(peak) + " lx", 6, 16);
  context.fillText("0 lx", 6, baseline);
  context.fillText("Sample sequence", 42, height - 5);
  context.strokeStyle = "#79dfcd";
  context.fillStyle = "#79dfcd";
  context.lineWidth = 2;
  let previous = null;
  for (const sample of samples) {
    if (sample.lux === null) { previous = null; continue; }
    if (previous && sample.sequence === previous.sequence + 1) {
      context.beginPath();
      context.moveTo(x(previous), y(previous));
      context.lineTo(x(sample), y(sample));
      context.stroke();
    }
    context.fillRect(x(sample) - 1, y(sample) - 1, 3, 3);
    previous = sample;
  }
}

async function refresh() {
  try {
    const response = await fetch("/api/status", {cache: "no-store", signal: AbortSignal.timeout(2000)});
    if (!response.ok) throw new Error("Receiver unavailable");
    const data = await response.json();
    run.textContent = data.run_id;
    status.textContent = data.streams.length ? "" : "Waiting for sensor packets.";
    for (const stream of data.streams) {
      const key = stream.device + "/" + stream.boot;
      if (!cards.has(key)) cards.set(key, makeCard(stream));
      const {values, chart} = cards.get(key);
      const stats = [stream.lux === null ? "Invalid" : stream.lux + " lx",
        stream.received + " received", String(stream.missing), stream.age_seconds + " s", stream.state];
      values.forEach((value, index) => { value.textContent = stats[index]; });
      plot(chart, stream.samples);
    }
  } catch {
    status.textContent = "Dock receiver unavailable.";
  } finally {
    setTimeout(refresh, 1000);
  }
}
refresh();

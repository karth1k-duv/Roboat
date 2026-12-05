// Ground Control data and recorder controls are open on the Roboat network. Callers pass the
// Pilot password in `headers` only for writes that need it (deleting a saved run).
export async function gcsRequest(path, { method = "GET", body, raw = false, signal, headers: extra = {} } = {}) {
  const headers = { ...extra };
  if (body !== undefined) headers["Content-Type"] = "application/json";
  const response = await fetch("/api/gcs" + path, {
    method, headers, body: body === undefined ? undefined : JSON.stringify(body), cache: "no-store",
    credentials: "same-origin", mode: "same-origin",
    signal: signal || AbortSignal.timeout(path.startsWith("/lab/runs/") ? 13000 : 4000),
  });
  if (!response.ok) {
    const error = await response.json().catch(() => ({}));
    throw Object.assign(new Error(error.error || "Ground Control service is unavailable."), { status: response.status });
  }
  return raw ? response : response.json();
}

let stream;
let retry;
function connect() {
  if (stream || document.hidden) return;
  const schema = location.protocol === "https:" ? "wss:" : "ws:";
  stream = new WebSocket(schema + "//" + location.host + "/api/gcs/stream");
  stream.addEventListener("message", event => {
    document.dispatchEvent(new CustomEvent("gcs:stream", { detail: JSON.parse(event.data) }));
  });
  stream.addEventListener("close", () => {
    stream = null;
    clearTimeout(retry);
    retry = setTimeout(connect, 2500);
  });
}

document.addEventListener("visibilitychange", () => {
  if (document.hidden) stream?.close();
  else connect();
});
connect();

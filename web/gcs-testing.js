import { gcsRequest } from "/gcs-client.js";
import { mountCameraCards, renderUnoReadout } from "/gcs-sensors.js";
import { canvasFont } from "/dashboard.js";

const $ = (root, selector) => root.querySelector(selector);
const el = (tag, text, cls) => { const n = document.createElement(tag); if (text != null) n.textContent = text; if (cls) n.className = cls; return n; };
const esc = encodeURIComponent;
const fmt = (v, d = 2) => Number.isFinite(v) ? v.toFixed(d) : "—";
const sourceStates = new Map([["live","Live"],["stale","Stale"],["invalid","Invalid"],["not_fitted","Not fitted"],["not_configured","Not configured"],["waiting","No data yet"]]);
function sourceLabel(record, simulated, health) {
  if (record?.valid !== true) return sourceStates.get(health?.state) || "Unavailable";
  if (record.data?.uno_mode === "monitor") return "Uno monitor";
  if (simulated || record.data?.provenance === "simulated") return "Simulated";
  return record.data?.provenance === "controller_feedback" ? "Controller feedback" : "Measured";
}
const measurements = [
  ["Speed", "gps", "ground_speed_mps", "m/s"], ["Yaw rate", "imu", "yaw_rate_dps", "°/s"],
  ["Voltage", "measurements", "voltage_v", "V"], ["Current", "measurements", "current_a", "A"],
  ["RPM", "measurements", "rpm", "RPM"], ["Temperature", "measurements", "temperature_c", "°C"],
  ["Port PWM", "motor", "applied_left_pwm", "counts"], ["Starboard PWM", "motor", "applied_right_pwm", "counts"],
];

function runLabel(run) {
  const parts = [run.category_label || run.category || "Propulsion", run.test_type_label || run.test_type || "Run"];
  const started = new Date(run.started_utc);
  if (run.started_utc && Number.isFinite(started.getTime())) parts.push(started.toLocaleString(undefined, {month:"short",day:"numeric",hour:"numeric",minute:"2-digit"}));
  if (Number.isFinite(run.duration_s)) {
    const seconds = Math.round(run.duration_s);
    parts.push(seconds < 60 ? `${seconds} s` : `${Math.floor(seconds / 60)} min ${String(seconds % 60).padStart(2, "0")} s`);
  }
  return parts.join(" · ");
}

function renderRunLabel(node, run, suffix = "") {
  node.textContent = runLabel(run) + suffix;
  node.title = run.run_id;
  if (run.notes) node.append(el("span", run.notes, "gcs-run-notes"));
  node.append(el("small", run.run_id, "gcs-run-id"));
}

const testing = document.getElementById("gcs-testing");
const logs = document.getElementById("gcs-logs");
if (testing) mountTesting(testing.querySelector("[data-gcs-testing]") || testing);
if (logs) {
  let host = logs.querySelector("[data-gcs-logs]");
  if (!host) { host = document.createElement("div"); host.dataset.gcsLogs = ""; const content=$(logs,"#gcs-log-content"); if(content)content.append(host);else logs.append(host); }
  mountLogs(host);
}

function mountTesting(root) {
  root.innerHTML = `<div class="gcs-panel-head"><div><h2>Testing</h2><p>Record supervised experiments and review live observations. This panel does not control motors.</p></div><span class="gcs-pill" data-state="offline" data-recorder>Recorder offline</span></div>
  <div class="gcs-test-grid"><section class="gcs-card"><h3>New recording</h3><form data-form>
   <label>Category<select data-category required></select></label><label>Experiment<select data-experiment required></select></label>
   <label data-config-wrap>Propulsion configuration<select data-config></select></label>
   <fieldset><legend>Sources to record</legend><div data-sources class="gcs-checks"></div></fieldset>
   <label>Notes <span class="gcs-muted">(optional)</span><textarea data-notes maxlength="1000" rows="3"></textarea></label>
   <button type="submit" data-start disabled>Start recording</button></form>
   <div data-active hidden><strong>Recording</strong><p data-runid></p><label>Marker label<input data-marker maxlength="80" placeholder="e.g. wave or maneuver"></label><button type="button" data-mark>Save marker</button><button type="button" data-stop>Stop recording</button></div><p class="gcs-notice" role="status" data-message></p></section>
  <section class="gcs-card"><div class="gcs-panel-head"><h3 data-live-title>Live measurements</h3><span data-live-mode class="gcs-muted">Waiting for recorder</span></div><div data-live-cameras class="gcs-camera-cards" hidden></div><div data-uno><dl class="gcs-data-list"></dl></div><div data-live class="gcs-measure-grid"></div><canvas data-live-chart role="img" aria-label="Recent live measurements"></canvas></section></div>`;
  const category = $(root, "[data-category]"), experiment = $(root, "[data-experiment]"), form = $(root, "[data-form]");
  const cameraCards = $(root, "[data-live-cameras]");
  const unoReadout = $(root, "[data-uno]");
  const updateCameras = mountCameraCards(cameraCards,
    () => category.value === "camera" && !cameraCards.closest("[hidden]"));
  let status = null, online = false, busy = false, seq = 0, history = [], sourceCategory = null;
  let uno = null;
  const msg = (s, error = false) => { const n = $(root, "[data-message]"); n.textContent = s; n.dataset.error = String(error); };
  function fill(select, items, placeholder) { const signature=JSON.stringify([placeholder,items]); if(select.dataset.signature===signature)return; const old=select.value, frag = document.createDocumentFragment(); frag.append(new Option(placeholder, "")); for (const x of items) frag.append(new Option(x.label, x.id)); select.replaceChildren(frag); select.dataset.signature=signature; if (items.some(x => x.id === old)) select.value = old; }
  function choices() { return status?.categories?.length ? status.categories : [{id:"propulsion",label:"Propulsion",experiments:status?.test_types || [],sources:["gps","imu","motor","measurements"]}, {id:"camera",label:"Camera",experiments:[],sources:["camera"]}]; }
  function checkboxLabel(id) { const name=status?.source_catalog?.find(row=>row.id===id)?.label || id, health=status?.source_status?.[id], state=sourceStates.get(health?.state); return " "+name+(state?" · "+state+(health.reason?": "+health.reason:""):""); }
  function renderCategories() {
    const cats = choices(); fill(category, cats, "Select category"); if (!category.value && cats.length) category.value = cats[0].id;
    const c = cats.find(x => x.id === category.value), experiments = c?.experiments || (category.value === "propulsion" ? status?.test_types || [] : []);
    fill(experiment, experiments, "Select experiment");
    const propulsion = category.value === "propulsion";
    $(root,"[data-config-wrap]").hidden = !propulsion;
    const configs = status?.configurations || []; fill($(root,"[data-config]"), configs, "Select configuration");
    const sourceBox = $(root,"[data-sources]"), sources = c?.sources || [], signature=JSON.stringify(sources);
    if(sourceBox.dataset.sources!==signature||sourceCategory!==category.value){const old=new Map([...sourceBox.querySelectorAll("input")].map(input=>[input.value,input.checked]));sourceBox.replaceChildren(...sources.map(id=>{const label=el("label"),input=el("input");input.type="checkbox";input.value=id;input.checked=sourceCategory!==category.value?true:(old.has(id)?old.get(id):true);label.append(input,el("span",checkboxLabel(id)));return label;}));sourceBox.dataset.sources=signature;sourceCategory=category.value;}
    for(const label of sourceBox.children){const text=checkboxLabel(label.firstElementChild.value), span=label.lastElementChild;if(span.textContent!==text)span.textContent=text;}
    const active = status?.active; $(root,"[data-active]").hidden = !active; form.hidden = Boolean(active);
    const recorder=$(root,"[data-recorder]"); recorder.textContent=online?"Recorder online":"Recorder offline"; recorder.dataset.state=online?"online":"offline";
    if (active) renderRunLabel($(root,"[data-runid]"), active);
    const disabled = !online || busy || Boolean(active); $(root,"[data-start]").disabled = disabled || !category.value || !experiment.value || !sourceBox.querySelector("input:checked") || (propulsion && !$(root,"[data-config]").value);
    for (const b of root.querySelectorAll("[data-stop],[data-mark]")) b.disabled = !online || busy || !active;
  }
  function drawLive() {
    const cameraView = category.value === "camera";
    const box = $(root, "[data-live]"), canvas = $(root, "[data-live-chart]");
    const liveMode = $(root, "[data-live-mode]");
    $(root, "[data-live-title]").textContent = cameraView ? "Live cameras" : "Live measurements";
    cameraCards.hidden = !cameraView;
    box.hidden = canvas.hidden = liveMode.hidden = unoReadout.hidden = cameraView;
    updateCameras();
    if (cameraView) return;
    renderUnoReadout(unoReadout.firstElementChild, uno);
    const latest=status?.latest || {}; box.replaceChildren();
    const vals=[];
    for (const [label,key,field,unit] of measurements) { const rec=latest[key], value=rec?.valid===true?rec.data?.[field]:null; const item=el("article",undefined,"gcs-reading"); item.append(el("span",label),el("strong",fmt(value,field.includes("pwm")?0:2)),el("small",unit+" · "+sourceLabel(rec,status?.simulated,status?.source_status?.[key]))); box.append(item); vals.push(Number.isFinite(value)?value:null); }
    $(root,"[data-live-mode]").textContent = !online ? "No live readings" : status?.simulated ? "Simulation" : "Live boat";
    history.push(vals); if(history.length>40) history.shift();
    const rect=canvas.getBoundingClientRect(), dpr=Math.min(devicePixelRatio||1,2); if(rect.width<100) return;
    canvas.width=rect.width*dpr; canvas.height=145*dpr; const ctx=canvas.getContext("2d"); if(!ctx)return; ctx.scale(dpr,dpr); ctx.clearRect(0,0,rect.width,145); ctx.strokeStyle="#323232"; ctx.beginPath();ctx.moveTo(24,10);ctx.lineTo(24,125);ctx.lineTo(rect.width-6,125);ctx.stroke();
    const colors=["#c1a447","#f4f1ea","#e9ce98","#a39e93"]; for(let j=0;j<4;j++){const vals=history.map(r=>r[j]).filter(Number.isFinite);if(vals.length<2)continue;let min=Math.min(...vals),max=Math.max(...vals);if(min===max)max=min+1;ctx.strokeStyle=colors[j];ctx.beginPath();let started=false;history.forEach((r,i)=>{const v=r[j];if(!Number.isFinite(v)){started=false;return;}const x=25+i*(rect.width-33)/Math.max(1,history.length-1),y=120-(v-min)/(max-min)*100;if(!started){ctx.moveTo(x,y);started=true;}else ctx.lineTo(x,y);});ctx.stroke();}
  }
  async function poll() { if(busy)return; const n=++seq; try { status=await gcsRequest("/lab/status"); if(n!==seq)return; online=true; document.dispatchEvent(new CustomEvent("gcs:recorder-status",{detail:status})); renderCategories(); drawLive(); if(!status.active && !$(root,"[data-active]").hidden) msg("Recording stopped."); } catch { if(n!==seq)return; online=false; status=null; document.dispatchEvent(new CustomEvent("gcs:recorder-status",{detail:null})); renderCategories(); drawLive(); } }
  async function command(path, body) { busy=true; renderCategories(); msg(""); try { status=await gcsRequest(path,{method:"POST",body}); online=true; msg(status.error || ""); if(path.endsWith("/stop")) $(root,"[data-notes]").value=""; } catch(e) { msg(e.message||"Request failed.",true); } finally {busy=false;renderCategories();drawLive();void poll();} }
  category.addEventListener("change", () => { renderCategories(); drawLive(); }); experiment.addEventListener("change",renderCategories); $(root,"[data-config]").addEventListener("change",renderCategories); $(root,"[data-sources]").addEventListener("change",renderCategories);
  form.addEventListener("submit",e=>{e.preventDefault(); if($(root,"[data-start]").disabled)return; const cat=category.value, body={category:cat,test_type:experiment.value,sources:[...root.querySelectorAll("[data-sources] input:checked")].map(x=>x.value),notes:$(root,"[data-notes]").value}; if(cat==="propulsion")body.configuration=$(root,"[data-config]").value; void command("/lab/start",body);});
  $(root,"[data-stop]").addEventListener("click",()=>void command("/lab/stop",{})); $(root,"[data-mark]").addEventListener("click",()=>{const label=$(root,"[data-marker]").value.trim();if(label)void command("/lab/marker",{label});});
  document.addEventListener("gcs:pilot-status", event => { uno = event.detail?.uno; });
  window.addEventListener("resize",drawLive); void poll(); setInterval(poll,2000); document.addEventListener("gcs:tab",e=>{if(e.detail?.tab==="testing")void poll();});
}

function mountLogs(root) {
  root.innerHTML = `<div class="gcs-panel-head"><div><h2>Logs</h2><p>Filter saved runs, inspect reports, replay records, compare series, or download raw data.</p></div><button type="button" data-refresh>Refresh</button></div><div class="gcs-log-filters"><label>Category<select data-filter-category><option value="">All categories</option></select></label><label>Find run<input data-filter-text type="search" placeholder="Run ID, note, experiment"></label></div><p class="gcs-notice" data-log-message role="status">Loading run history…</p><div class="gcs-run-list" data-run-list></div><section class="gcs-card" data-detail hidden><div class="gcs-panel-head"><h3 data-title></h3><div data-downloads></div></div><div class="gcs-metrics" data-metrics></div><div class="gcs-log-tools"><label>Measurement<select data-series><option value="speed">Ground speed</option><option value="yaw">Yaw rate</option><option value="voltage">Voltage</option><option value="current">Current</option><option value="rpm">RPM</option><option value="temperature">Temperature</option><option value="accuracy">Accuracy (m)</option><option value="latency">Latency (ms)</option><option value="cpu">CPU (%)</option><option value="gpu">GPU (%)</option><option value="frame_rate">Frame rate (fps)</option></select></label><button type="button" data-compare>Add to comparison</button><button type="button" data-replay>Load replay</button></div><canvas data-chart role="img" aria-label="Selected run measurement over elapsed time"></canvas><p class="gcs-muted" data-provenance></p><div data-replay-panel hidden><div class="gcs-panel-head"><h4>Record playback</h4><div><button data-play type="button">Play</button><button data-prev type="button">Previous</button><button data-next type="button">Next</button></div></div><p data-replay-info></p><pre data-record></pre></div></section><section class="gcs-card" data-compare-panel hidden><h3>Run comparison (up to 3)</h3><div data-compare-items></div><canvas data-compare-chart role="img" aria-label="Compared run measurements"></canvas></section>`;
  let runs=[], current=null, report=null, records=[], offset=0, total=0, hasMore=false, replayEpoch=0, timer=null, compare=[];
  const say=(s,error=false)=>{const n=$(root,"[data-log-message]");n.textContent=s;n.dataset.error=String(error);};
  const api=(path,options)=>gcsRequest(path,options);
  const visibleRuns=()=>runs.filter(r=>(!$(root,"[data-filter-category]").value||r.category===$(root,"[data-filter-category]").value)&&(!$(root,"[data-filter-text]").value||JSON.stringify(r).toLowerCase().includes($(root,"[data-filter-text]").value.toLowerCase())));
  function renderRuns(){const list=$(root,"[data-run-list]"), rows=visibleRuns(); list.replaceChildren(...rows.map(r=>{const card=el("article",undefined,"gcs-run");const title=el("button",undefined,"gcs-run-open");renderRunLabel(title,r);title.type="button";title.addEventListener("click",()=>void openRun(r));card.append(title,el("span",r.simulated?"Simulated":"Measured",r.simulated?"gcs-simulated":""));const del=el("button","Delete","gcs-run-delete");del.type="button";del.addEventListener("click",()=>void deleteRun(r));card.append(del);return card;}));if(!rows.length)say(runs.length?"No runs match these filters.":"No saved runs.");else say("");}
  async function deleteRun(r){const password=document.querySelector("#password")?.value.trim();if(!password){say("Enter the pilot password on the Pilot tab to delete a run.",true);return;}if(!confirm(`Delete run ${r.run_id}? It moves to the archive's .trash folder on the Jetson.`))return;try{await api("/lab/runs/delete",{method:"POST",body:{run_id:r.run_id},headers:{"X-Pilot-Password":password}});if(current&&current.run_id===r.run_id)current=null;say(`Deleted ${r.run_id}.`);await refresh();}catch(e){say(e.status===401?"Check the pilot password.":(e.message||"Could not delete the run."),true);}}
  async function refresh(){try{const d=await api("/lab/runs");runs=d.runs||[];const f=$(root,"[data-filter-category]"), old=f.value, cats=[...new Set(runs.map(r=>r.category).filter(Boolean))];f.replaceChildren(new Option("All categories",""),...cats.map(id=>new Option(id,id)));if(cats.includes(old))f.value=old;renderRuns();}catch(e){say(e.message||"Could not load run history.",true);}}
  function url(id,file){return "/lab/runs/"+esc(id)+"/"+file;}
  async function download(id,file){try{const response=await api(url(id,file),{raw:true});if(!response.ok){const data=await response.json().catch(()=>({}));throw new Error(data.error||`Download failed (${response.status}).`);}const objectUrl=URL.createObjectURL(await response.blob()),a=el("a");a.href=objectUrl;a.download=id+"-"+file;document.body.append(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(objectUrl),1000);}catch(e){say(e.message||"Download failed.",true);}}
  function renderChart(canvas,series,key,color="#c1a447"){const rect=canvas.getBoundingClientRect();if(rect.width<120)return;const dpr=Math.min(devicePixelRatio||1,2);canvas.width=rect.width*dpr;canvas.height=220*dpr;const ctx=canvas.getContext("2d");ctx.scale(dpr,dpr);ctx.clearRect(0,0,rect.width,220);ctx.strokeStyle="#323232";ctx.beginPath();ctx.moveTo(35,12);ctx.lineTo(35,187);ctx.lineTo(rect.width-8,187);ctx.stroke();const valid=(series||[]).filter(p=>Number.isFinite(p.t)&&Number.isFinite(p.value));if(valid.length<2)return;let xmax=Math.max(...valid.map(p=>p.t),1), min=Math.min(...valid.map(p=>p.value)),max=Math.max(...valid.map(p=>p.value));if(max===min)max=min+1;ctx.strokeStyle=color;ctx.lineWidth=2;ctx.beginPath();valid.forEach((p,i)=>{const x=36+p.t/xmax*(rect.width-48),y=180-(p.value-min)/(max-min)*156;i?ctx.lineTo(x,y):ctx.moveTo(x,y);});ctx.stroke();ctx.fillStyle="#a39e93";ctx.font=canvasFont(14);ctx.fillText(key+" · "+fmt(min)+" to "+fmt(max),40,207);}
  function renderDetail(){if(!report)return;$(root,"[data-detail]").hidden=false;renderRunLabel($(root,"[data-title]"),current);const downloads=$(root,"[data-downloads]");downloads.replaceChildren(...[["Report JSON","report.json"],["Records CSV","records.csv"],["Records JSONL","records.jsonl"]].map(([n,f])=>{const a=el("button",n);a.type="button";a.addEventListener("click",()=>void download(current.run_id,f));return a;}));const metrics=report.metrics||{},estimateKeys=new Set(["peak_acceleration_mps2","peak_deceleration_mps2","estimated_stop_time_s","estimated_stop_distance_m"]),items=Object.entries(metrics).map(([k,v])=>[k+(estimateKeys.has(k)?" (estimated)":""),v]);for(const channel of report.electrical_and_rpm||[])for(const [k,v] of Object.entries(channel))if(k!=="asset_id"&&k!=="provenance")items.push([`${channel.asset_id} ${k} (${channel.provenance})`,v]);$(root,"[data-metrics]").replaceChildren(...items.map(([k,v])=>{const d=el("div");d.append(el("small",k.replaceAll("_"," ")),el("strong",fmt(v)));return d;}));const key=$(root,"[data-series]").value;renderChart($(root,"[data-chart]"),report.series?.[key],key);const method=report.method||{},estimateNotes=[method.acceleration,method.stop].filter(Boolean).join(" ");$(root,"[data-provenance]").textContent=(current.simulated?"Simulated run":"Measured run")+" · Estimates: acceleration is derived from GPS speed; stop metrics are estimates. "+estimateNotes+" Electrical and RPM values retain measured, estimated, or simulated provenance.";renderReplay();}
  let reportEpoch=0;
  async function openRun(run){current=run;const epoch=++reportEpoch;replayEpoch++;if(timer){clearTimeout(timer);timer=null;$(root,"[data-play]").textContent="Play";}report=null;records=[];offset=0;total=0;hasMore=false;cursor=0;$(root,"[data-detail]").hidden=true;$(root,"[data-replay-panel]").hidden=true;try{const result=await api(url(run.run_id,"report.json"));if(epoch!==reportEpoch)return;report=result;run.report=result;renderDetail();}catch(e){if(epoch===reportEpoch)say(e.message||"Could not load report.",true);}}
  let cursor=0;async function loadReplay(reset=true){if(!current)return;const runId=current.run_id;if(reset){replayEpoch++;offset=0;records=[];cursor=0;total=0;hasMore=true;}const epoch=replayEpoch,requestOffset=offset;if(!hasMore)return;try{const page=await api(url(runId,"replay.json")+"?offset="+requestOffset+"&limit=100");if(epoch!==replayEpoch||current?.run_id!==runId)return;const incoming=page.records||[],seen=new Set(records.map(r=>`${r.source}:${r.sequence}:${r.capture_seconds}`));for(const rec of incoming){const key=`${rec.source}:${rec.sequence}:${rec.capture_seconds}`;if(!seen.has(key)){seen.add(key);records.push(rec);}}total=Number.isFinite(page.total)?page.total:records.length;const next=page.next_offset;hasMore=Number.isFinite(next)&&next>requestOffset&&next<total;offset=Number.isFinite(next)&&next>requestOffset?next:requestOffset+incoming.length;renderReplay();}catch(e){$(root,"[data-replay-info]").textContent=e.message||"Replay unavailable for this run.";}}
  function renderReplay(){const panel=$(root,"[data-replay-panel]");if(panel.hidden)return;cursor=Math.min(cursor,Math.max(0,records.length-1));const rec=records[cursor];$(root,"[data-replay-info]").textContent=records.length?`Record ${cursor+1} of ${total||records.length}${hasMore?" · more records available":""}`:"No records loaded.";$(root,"[data-record]").textContent=rec?JSON.stringify(rec,null,2):"";$(root,"[data-prev]").disabled=cursor<=0;$(root,"[data-next]").disabled=cursor>=records.length-1&&!hasMore;}
  function renderComparison(){const panel=$(root,"[data-compare-panel]");panel.hidden=!compare.length;$(root,"[data-compare-items]").replaceChildren(...compare.map(r=>{const b=el("button");renderRunLabel(b,r," ×");b.type="button";b.addEventListener("click",()=>{compare=compare.filter(x=>x.run_id!==r.run_id);renderComparison();});return b;}));const key=$(root,"[data-series]").value,canvas=$(root,"[data-compare-chart]"),rect=canvas.getBoundingClientRect();if(rect.width<120)return;const dpr=Math.min(devicePixelRatio||1,2);canvas.width=rect.width*dpr;canvas.height=220*dpr;const ctx=canvas.getContext("2d");ctx.scale(dpr,dpr);ctx.clearRect(0,0,rect.width,220);ctx.strokeStyle="#323232";ctx.beginPath();ctx.moveTo(35,12);ctx.lineTo(35,187);ctx.lineTo(rect.width-8,187);ctx.stroke();const colors=["#c1a447","#f4f1ea","#a39e93"];const datasets=compare.map(r=>({r,points:r.report?.series?.[key]||[]}));const all=datasets.flatMap(x=>x.points).filter(p=>Number.isFinite(p.t)&&Number.isFinite(p.value));if(!all.length)return;const xmax=Math.max(...all.map(p=>p.t),1),min=Math.min(...all.map(p=>p.value)),max=Math.max(...all.map(p=>p.value),min+1);datasets.forEach(({points},i)=>{const valid=points.filter(p=>Number.isFinite(p.t)&&Number.isFinite(p.value));if(valid.length<2)return;ctx.strokeStyle=colors[i];ctx.lineWidth=2;ctx.beginPath();valid.forEach((p,j)=>{const x=36+p.t/xmax*(rect.width-48),y=180-(p.value-min)/(max-min)*156;j?ctx.lineTo(x,y):ctx.moveTo(x,y);});ctx.stroke();});}
  $(root,"[data-refresh]").addEventListener("click",refresh);$(root,"[data-filter-category]").addEventListener("change",renderRuns);$(root,"[data-filter-text]").addEventListener("input",renderRuns);$(root,"[data-series]").addEventListener("change",renderDetail);
  $(root,"[data-compare]").addEventListener("click",()=>{if(!current||compare.some(x=>x.run_id===current.run_id))return;if(compare.length>=3){say("Remove a run before adding a fourth.",true);return;}compare.push({ ...current,report });renderComparison();});
  $(root,"[data-replay]").addEventListener("click",()=>{cursor=0;$(root,"[data-replay-panel]").hidden=false;void loadReplay();});$(root,"[data-prev]").addEventListener("click",()=>{cursor=Math.max(0,cursor-1);renderReplay();});$(root,"[data-next]").addEventListener("click",async()=>{if(cursor>=records.length-1&&hasMore)await loadReplay(false);if(cursor<records.length-1)cursor++;renderReplay();});
  $(root,"[data-play]").addEventListener("click",e=>{if(timer){clearTimeout(timer);timer=null;e.target.textContent="Play";return;}e.target.textContent="Pause";const advance=async()=>{if(cursor>=records.length-1&&hasMore)await loadReplay(false);if(cursor>=records.length-1){timer=null;e.target.textContent="Play";return;}cursor++;renderReplay();timer=setTimeout(advance,350);};timer=setTimeout(advance,350);});
  document.addEventListener("gcs:tab",e=>{if(e.detail?.tab==="logs")void refresh();});window.addEventListener("resize",()=>{if(report)renderDetail();});void refresh();
}

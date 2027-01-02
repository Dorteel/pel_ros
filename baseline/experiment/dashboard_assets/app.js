"use strict";
const byId = id => document.getElementById(id);
const number = value => Number(value || 0).toLocaleString();
const display = value => value === undefined || value === null ? "—" : String(value);
const datasetName = value => ({coco: "COCO", visual_genome: "Visual Genome"}[value] || display(value));
const graphName = value => ({wikidata: "Wikidata", dbpedia: "DBpedia", yago: "YAGO"}[value] || display(value));
let selectedRun = null;
let selectedRecord = null;
let currentSnapshot = null;
let loading = false;
let renderedRankingsKey = null;

function node(tag, className, value) {
  const element = document.createElement(tag);
  if (className) element.className = className;
  if (value !== undefined) element.textContent = value;
  return element;
}
function show(id, value) { byId(id).textContent = display(value); }
function duration(start, end) {
  if (!start) return "—";
  const seconds = Math.max(0, Math.floor(((end ? Date.parse(end) : Date.now()) - Date.parse(start)) / 1000));
  if (!Number.isFinite(seconds)) return "—";
  const hours = Math.floor(seconds / 3600);
  const minutes = Math.floor(seconds % 3600 / 60);
  return hours ? `${hours}h ${minutes}m` : minutes ? `${minutes}m ${seconds % 60}s` : `${seconds}s`;
}
function percent(value, total) { return total ? Math.max(0, Math.min(100, 100 * value / total)) : 0; }
function bars(success, failure, total, parent) {
  const a = node("div", "success-bar"), b = node("div", "failure-bar");
  a.style.width = `${percent(success, total)}%`;
  b.style.width = `${percent(failure, total)}%`;
  parent.append(a, b);
}
function key(record) { return [record.dataset, record.graph, record.entry_index, record.condition].join("|"); }
function renderDetail(record) {
  const area = byId("ranking-detail");
  area.replaceChildren();
  if (!record) { area.append(node("p", "subtle", "No ranking has been saved yet.")); return; }
  area.append(node("h4", "", record.label));
  area.append(node("p", "subtle", `${datasetName(record.dataset)} · ${graphName(record.graph)} · ${record.condition} · entry ${record.entry_index + 1}`));
  if (record.status === "failed") {
    area.append(node("p", "failure-message", `${display(record.query_error?.type || record.error_type)}: ${display(record.error)}`));
    if (record.query_error?.detail) area.append(node("p", "subtle", record.query_error.detail));
    area.append(node("p", "subtle", "No ranking was produced. This is not a miss."));
    return;
  }
  const ranking = record.ranking || [];
  if (!ranking.length) { area.append(node("p", "subtle", "Successful query, no candidate entities returned.")); return; }
  const list = node("div", "candidate-list");
  ranking.forEach((candidate, index) => {
    const row = node("div", "candidate");
    const content = node("div");
    content.append(node("strong", "", candidate.iri));
    const details = [`Name: ${display(candidate.source_name)}`];
    if (candidate.link_count !== null && candidate.link_count !== undefined) details.push(`Links: ${number(candidate.link_count)}`);
    if (candidate.semantic_score !== null && candidate.semantic_score !== undefined) details.push(`Similarity: ${Number(candidate.semantic_score).toFixed(3)}`);
    if (candidate.class_labels && candidate.class_labels.length) details.push(`Classes: ${candidate.class_labels.join(", ")}`);
    content.append(node("div", "candidate-meta", details.join(" · ")));
    row.append(node("span", "candidate-num", String(index + 1)), content);
    list.append(row);
  });
  area.append(list);
}
function renderRankings(records) {
  const list = byId("ranking-list");
  const chosen = records.find(record => key(record) === selectedRecord) || records[0];
  selectedRecord = chosen ? key(chosen) : null;
  const renderKey = JSON.stringify([selectedRun, selectedRecord, records.map(key)]);
  if (renderKey === renderedRankingsKey) return;
  renderedRankingsKey = renderKey;
  const previous = list.scrollTop;
  list.replaceChildren();
  if (!records.length) list.append(node("p", "subtle", "No saved records yet."));
  for (const record of records) {
    const button = node("button", `ranking-button${key(record) === selectedRecord ? " selected" : ""}`);
    button.type = "button";
    const content = node("span", "text");
    content.append(node("b", "", record.label), node("small", "", `${graphName(record.graph)} · ${record.condition}`));
    button.append(content, node("span", `row-status ${record.status}`, record.status === "ok" ? "OK" : "Failed"));
    button.addEventListener("click", () => { selectedRecord = key(record); renderRankings(records); });
    list.append(button);
  }
  list.scrollTop = previous;
  renderDetail(chosen);
}
function renderGroups(groups) {
  const area = byId("groups"); area.replaceChildren();
  if (!groups.length) { area.append(node("p", "subtle", "No per-group progress recorded.")); return; }
  for (const group of groups) {
    const item = node("div", "group");
    const header = node("div", "group-header");
    header.append(node("span", "", `${datasetName(group.dataset)} · ${graphName(group.graph)}`), node("span", "", `${number(group.completed + group.failed)} / ${number(group.planned)}`));
    const track = node("div", "group-track");
    bars(group.completed, group.failed, group.planned, track);
    item.append(header, track); area.append(item);
  }
}
function render(snapshot) {
  currentSnapshot = snapshot;
  byId("dashboard").hidden = false;
  byId("notice").hidden = true;
  const status = snapshot.status || "idle";
  byId("status").className = `badge ${status}`;
  show("status", status);
  const completed = snapshot.completed_rankings, failed = snapshot.failed_rankings, planned = snapshot.planned_rankings;
  const processed = completed + failed;
  show("percent", `${percent(processed, planned).toFixed(1)}%`);
  show("processed", `${number(processed)} / ${number(planned)} processed`);
  byId("progress").setAttribute("aria-valuenow", percent(processed, planned));
  byId("success-bar").style.width = `${percent(completed, planned)}%`;
  byId("failure-bar").style.width = `${percent(failed, planned)}%`;
  show("completed", number(completed)); show("failed", number(failed)); show("pending", number(Math.max(0, planned - processed)));
  show("mode", snapshot.acquisition === "local_snapshot" ? "Local frozen snapshot" : snapshot.mode === "live" ? "Live acquisition" : "Offline replay");
  show("queries", snapshot.recorded_queries === null ? "—" : number(snapshot.recorded_queries));
  const current = snapshot.current || {};
  show("active-label", current.label || (status === "running" ? "Waiting…" : "—"));
  show("active-dataset", datasetName(current.dataset)); show("active-graph", graphName(current.graph));
  show("active-condition", current.condition); show("active-entry", current.entry_index === undefined ? "—" : number(current.entry_index + 1));
  renderTime(); renderGroups(snapshot.groups); renderRankings(snapshot.recent);
}
function renderTime() {
  if (!currentSnapshot) return;
  const snapshot = currentSnapshot;
  const stop = snapshot.finished_at || (snapshot.status === "running" ? null : snapshot.updated_at);
  show("elapsed", duration(snapshot.started_at, stop));
  show("current-state", snapshot.current ? `Active for ${duration(snapshot.current.started_at)}` : "No active condition");
  show("updated", snapshot.updated_at ? `Progress updated ${duration(snapshot.updated_at)} ago` : "No live progress file");
}
function connection(connected, message) {
  byId("connection-dot").className = `dot ${connected ? "connected" : "error"}`;
  show("connection", message);
}
async function request(path) {
  const response = await fetch(path, {cache: "no-store"});
  if (!response.ok) throw new Error(`HTTP ${response.status}`);
  return response.json();
}
function renderSetup(items) {
  const panel = byId("setup-panel");
  panel.hidden = !items.length;
  const cards = byId("setup-cards");
  cards.replaceChildren();
  const gb = bytes => (Number(bytes || 0) / 1e9).toFixed(1) + " GB";
  const stageNames = {
    waiting_download: "Waiting for download",
    waiting_index_lock: "Queued for index build",
    indexing: "Building index",
    index_ready: "Index ready",
    starting_server: "Starting local endpoint",
    server_ready: "Local endpoint ready",
    smoke_test: "Testing 12 conditions",
    smoke_passed: "Pilot passed",
    running_experiment: "Running full COCO",
    complete: "COCO complete",
    incomplete: "Run incomplete",
    failed: "Setup failed",
  };
  for (const info of items) {
    const card = node("div", "setup-card");
    const header = node("div", "group-header");
    header.append(node("strong", "", graphName(info.graph)), node("span", "subtle", info.download_state === "complete" ? "Verified" : info.download_state));
    card.append(header);
    const track = node("div", "group-track");
    bars(info.downloaded_bytes, 0, info.total_bytes, track);
    card.append(track, node("p", "setup-size", `${gb(info.downloaded_bytes)} / ${gb(info.total_bytes)} · ${info.verified_files}/${info.total_files} files verified`));
    if (info.stage) {
      card.append(node("strong", "setup-stage", stageNames[info.stage] || info.stage));
      if (info.indexed_triples) card.append(node("p", "subtle", `${number(info.indexed_triples)} indexed triples`));
      else if (info.parsed_triples) card.append(node("p", "subtle", `${number(info.parsed_triples)} triples parsed`));
      if (info.stage === "indexing" && info.latest_index_message) card.append(node("p", "index-message", info.latest_index_message));
      if (info.error) card.append(node("p", "failure-message", info.error));
      const runName = info.run_name || info.pilot_name;
      if (runName) {
        const button = node("button", "setup-open", info.run_name ? "Open full run" : "Open pilot");
        button.type = "button";
        button.addEventListener("click", () => { selectedRun = runName; selectedRecord = null; refresh(); });
        card.append(button);
      }
    }
    cards.append(card);
  }
}
async function refresh() {
  if (loading) return;
  loading = true;
  try {
    const runs = await request("/api/runs");
    try { renderSetup(await request("/api/pipelines")); } catch (_) { /* Existing run monitoring stays available. */ }
    const select = byId("run-select");
    if (!runs.some(run => run.name === selectedRun)) { selectedRun = runs[0]?.name || null; selectedRecord = null; }
    const names = runs.map(run => run.name).join("\n");
    if (select.dataset.names !== names || !select.options.length) {
      select.replaceChildren();
      if (!runs.length) select.append(node("option", "", "No runs yet"));
      for (const run of runs) { const option = node("option", "", `${run.name} · ${run.mode || "run"}`); option.value = run.name; select.append(option); }
      select.dataset.names = names;
    }
    select.disabled = !runs.length;
    if (selectedRun) { select.value = selectedRun; render(await request(`/api/run?name=${encodeURIComponent(selectedRun)}`)); }
    else { currentSnapshot = null; byId("dashboard").hidden = true; byId("notice").hidden = false; show("notice", "Waiting for an experiment to create its first run."); byId("status").className = "badge idle"; show("status", "Waiting"); }
    connection(true, "Connected · local");
  } catch (error) {
    connection(false, "Reconnect pending");
    byId("notice").hidden = false;
    show("notice", `Unable to refresh (${error.message}). Retrying automatically.`);
  } finally { loading = false; }
}
byId("run-select").addEventListener("change", event => { selectedRun = event.target.value; selectedRecord = null; refresh(); });
refresh(); setInterval(refresh, 2000); setInterval(renderTime, 1000);

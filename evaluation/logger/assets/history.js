"use strict";
document.title = "MobilizeAnything · Evaluation history";
document.querySelector(".eyebrow").textContent = "MOBILIZE ANYTHING / EVALUATION HISTORY";
document.querySelector(".reconstruction").hidden = true;
$("follow").checked = false;
$("follow").parentElement.hidden = true;
const batchBenchmark = location.pathname.replaceAll("/", "");
const isBatch = ["libero-pro", "byorobotsim"].includes(batchBenchmark);
const navigation = element("nav", undefined, "history-navigation");
navigation.setAttribute("aria-label", "Evaluation viewers");
for (const [label, path] of [["Individual runs", "/"], ["LIBERO-Pro batch", "/libero-pro"], ["BYORobotSim batch", "/byorobotsim"]]) {
    const link = element("a", label);
    link.href = path;
    if (location.pathname.replace(/\/$/, "") === path.replace(/\/$/, "")) link.setAttribute("aria-current", "page");
    navigation.append(link);
}
document.querySelector("header").after(navigation);
const dimensions = !isBatch ? ["benchmark", "task_suite", "task", "run_id"]
    : batchBenchmark === "libero-pro" ? ["task_suite", "task", "seed"]
        : ["task_suite", "robot", "layout", "style", "task", "seed"];
const labels = {benchmark: "Benchmark", task_suite: "Task suite", task: "Task", run_id: "Run ID",
    seed: "Seed", robot: "Robot", layout: "Layout", style: "Style"};
const selectors = dimensions.map((key, index) => {
    const label = labels[key];
    const select = element("select");
    select.id = `run-level-${index}`;
    select.setAttribute("aria-label", label);
    const field = element("label", undefined, "run-field");
    field.append(element("span", label), select);
    return {select, field};
});
const refresh = element("button", "Refresh runs", "history-button");
const toolbar = element("nav", undefined, "run-selector");
toolbar.setAttribute("aria-label", "Select an evaluation");
const selectorHeading = element("div", undefined, "run-selector-heading");
selectorHeading.append(element("span", "Select evaluation"), refresh);
const selectorFields = element("div", undefined, "run-selector-fields");
selectorFields.append(...selectors.map(({field}) => field));
const batchSelect = element("select");
batchSelect.setAttribute("aria-label", "Batch run ID");
const batchField = element("label", undefined, "run-field batch-run-field");
batchField.append(element("span", "Run ID"), batchSelect);
const summary = element("section", undefined, "batch-summary");
summary.setAttribute("aria-label", "Batch statistics");
if (isBatch) toolbar.append(batchField, summary);
toolbar.append(selectorHeading, selectorFields);
navigation.after(toolbar);
let availableRuns = [];
let batchSequence = 0;
function selectedEpisode() {
    return availableRuns.find((run) => run.parts.every((value, level) => value === selectors[level].select.value));
}
function selectedRun() {
    if (isBatch) return selectedEpisode()?.id;
    return selectors.map(({select}) => select.value).join("/");
}
function episodeKey(episode) {
    return episode.id || `${batchBenchmark}-batch/${batchSelect.value}/${episode.label}`;
}
function populateSelectors(preferred = []) {
    let matches = availableRuns;
    selectors.forEach(({select}, level) => {
        const values = [...new Set(matches.map((run) => run.parts[level]))];
        if (isBatch || level < 3) values.sort((a, b) => a.localeCompare(b, undefined, {numeric: true}));
        else values.sort().reverse();
        select.replaceChildren(...values.map((value) => {
            const option = element("option", value);
            option.value = value;
            return option;
        }));
        select.disabled = !values.length;
        if (!values.length) select.append(element("option", isBatch ? "No episodes available" : "No runs available"));
        if (values.includes(preferred[level])) select.value = preferred[level];
        select.title = select.value;
        matches = matches.filter((run) => run.parts[level] === select.value);
    });
}
const videoPanel = $("frame").closest("section");
videoPanel.classList.add("recordings-panel");
const videoHeading = element("div", undefined, "panel-heading");
const cameraCount = element("span", "0 cameras", "badge");
videoHeading.append(element("h2", "Camera recordings"), cameraCount);
videoPanel.replaceChildren(videoHeading);
const videos = element("div", undefined, "recording-grid");
videoPanel.append(videos, element("p", "Simulation time · select a conversation step to seek all cameras", "caption recording-note"));
// Keep live rendering's camera hooks detached; recorded videos are rendered below.
const cameraHooks = element("div");
cameraHooks.hidden = true;
for (const id of ["camera", "frame", "camera-empty", "camera-caption"]) {
    const node = element(id === "camera" ? "select" : "div");
    node.id = id;
    cameraHooks.append(node);
}
document.body.append(cameraHooks);
const configPanel = element("section", undefined, "panel history-config");
const configDetails = element("details");
const configText = element("pre");
configDetails.append(element("summary", "Full evaluation configuration"), configText);
const downloads = element("div", undefined, "history-downloads");
configPanel.append(configDetails, downloads);
document.querySelector("aside").append(configPanel);
let loadSequence = 0;
function clearRollout(message) {
    ++loadSequence;
    cards.clear();
    goalKey = "";
    render({state: {}, history: [], history_limit: 0, images: [], models: {},
        activity: "Recorded evaluation", outcome: null, statistics: {}});
    $("instruction").textContent = isBatch ? `${batchBenchmark} batch evaluation` : "Evaluation history";
    $("timeline").replaceChildren(element("p", message, "empty"));
    videos.replaceChildren();
    cameraCount.textContent = "0 cameras";
    configText.textContent = "";
    downloads.replaceChildren();
    $("connection").textContent = message;
}
function addDownloads(files) {
    for (const [name, url] of Object.entries(files || {})) {
        const link = element("a", name);
        link.href = url;
        link.download = name;
        downloads.append(link);
    }
}
async function loadRun() {
    const sequence = ++loadSequence;
    if (!availableRuns.length) return;
    const runId = selectedRun();
    const episode = isBatch ? selectedEpisode() : null;
    if (!runId) {
        clearRollout(episode?.error || (episode?.success === null
            ? "Episode pending; no recording available yet." : "No recording available for this completed episode."));
        addDownloads(episode?.files);
        if (episode) history.replaceState(null, "", `#${encodeURIComponent(episodeKey(episode))}`);
        return;
    }
    $("connection").textContent = "Loading…";
    try {
        const response = await fetch(`/api/run?id=${encodeURIComponent(runId)}`);
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        const data = await response.json();
        if (sequence !== loadSequence) return;
        cards.clear();
        goalKey = "";
        $("timeline").replaceChildren();
        render(data);
        $("instruction").textContent = data.state.instruction || data.config.context?.description || runId;
        $("history-label").textContent = `${data.history.length} recorded events · click a step to seek videos`;
        $("connection").textContent = data.outcome?.reason || "Incomplete recording";
        $("connection").className = "badge";
        configText.textContent = JSON.stringify(data.config, null, 4);
        $("feedback").textContent += data.recording.errors?.length ? `\nRecording errors: ${data.recording.errors.join("; ")}` : "";
        videos.replaceChildren();
        cameraCount.textContent = `${data.recording.cameras.length} cameras`;
        const players = [];
        for (const camera of data.recording.cameras) {
            const video = element("video");
            video.controls = true;
            video.preload = "metadata";
            video.src = camera.url;
            video.setAttribute("aria-label", camera.camera_id);
            players.push({video, camera});
            const tile = element("figure", undefined, "recording-tile");
            tile.append(element("figcaption", camera.camera_id), video);
            videos.append(tile);
        }
        if (!players.length) videos.append(element("p", "No finalized camera videos. Refresh after the run ends.", "empty"));
        for (const entry of data.history) {
            const card = cards.get(entry.id);
            if (!card) continue;
            const seek = element("button", `▶ Step ${entry.step}`, "seek-step");
            seek.addEventListener("click", () => {
                for (const {video, camera} of players) {
                    const frames = data.frames.filter((frame) => frame.camera_id === camera.camera_id);
                    const frame = frames.find((frame) => frame.step >= entry.step) || frames.at(-1);
                    if (frame) { video.pause(); video.currentTime = frame.seconds; }
                }
            });
            card.prepend(seek);
        }
        downloads.replaceChildren();
        for (const name of ["conversation.jsonl", "events.jsonl", "report.json", "config.json"]) {
            const link = element("a", name);
            link.href = data.download_prefix + name;
            link.download = name;
            downloads.append(link);
        }
        addDownloads(episode?.files);
        if (episode?.error) {
            $("connection").textContent = "Execution error";
            $("feedback").textContent += `\n${episode.error}`;
        }
        history.replaceState(null, "", `#${encodeURIComponent(runId)}`);
    } catch (error) {
        if (sequence !== loadSequence) return;
        clearRollout(`Unable to load recording: ${error.message}`);
    }
}
function renderBatchStatistics(data) {
    summary.replaceChildren();
    const rate = (stats) => stats.success_rate === null ? "—" : `${(100 * stats.success_rate).toFixed(1)}%`;
    const total = data.overall;
    summary.append(element("h2", "Run statistics"), element("p",
        `${rate(total)} success · ${total.successes}/${total.completed} successful · ${total.completed}/${total.total} completed · ${total.pending} pending · ${total.errors} execution errors`));
    summary.append(element("p", "Success rates use completed episodes, including execution errors as unsuccessful. Pending episodes are excluded.", "caption"));
    const table = element("table");
    const caption = element("caption", batchBenchmark === "byorobotsim" ? "Success by task suite and robot" : "Success by task suite");
    const head = element("thead");
    const headings = element("tr");
    const groupKeys = batchBenchmark === "byorobotsim" ? ["task_suite", "robot"] : ["task_suite"];
    for (const label of [...groupKeys.map((key) => labels[key]), "Success rate", "Success / completed", "Errors", "Pending"]) {
        const th = element("th", label);
        th.scope = "col";
        headings.append(th);
    }
    head.append(headings);
    const body = element("tbody");
    for (const stats of data.statistics) {
        const row = element("tr");
        for (const value of [...groupKeys.map((key) => stats[key]), rate(stats),
            `${stats.successes} / ${stats.completed}`, stats.errors, stats.pending]) row.append(element("td", value));
        body.append(row);
    }
    table.append(caption, head, body);
    summary.append(table);
}
async function loadBatch(preferredId = "") {
    const sequence = ++batchSequence;
    availableRuns = [];
    populateSelectors();
    summary.replaceChildren();
    clearRollout(batchSelect.value ? "Loading batch…" : "Select a run ID to view statistics and rollouts.");
    if (!batchSelect.value) return;
    try {
        const response = await fetch(`/api/batch?benchmark=${batchBenchmark}&id=${encodeURIComponent(batchSelect.value)}`);
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        const data = await response.json();
        if (sequence !== batchSequence) return;
        renderBatchStatistics(data);
        availableRuns = data.episodes.map((episode) => ({...episode, parts: dimensions.map((key) => String(episode[key]))}));
        const preferred = availableRuns.find((run) => episodeKey(run) === preferredId);
        populateSelectors(preferred?.parts);
        if (availableRuns.length) await loadRun();
        else clearRollout("No episodes recorded for this batch yet. Refresh as evaluations start.");
    } catch (error) {
        if (sequence === batchSequence) clearRollout(`Unable to load batch: ${error.message}`);
    }
}
async function listRuns() {
    refresh.disabled = true;
    try {
        const response = await fetch(isBatch ? `/api/batches?benchmark=${batchBenchmark}` : "/api/runs");
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        const runs = await response.json();
        const preferred = availableRuns.length ? (isBatch ? episodeKey(selectedEpisode()) : selectedRun())
            : decodeURIComponent(location.hash.slice(1));
        if (isBatch) {
            const selected = batchSelect.value || preferred.split("/")[1];
            batchSelect.replaceChildren(element("option", runs.length ? "Select run ID…" : "No batch runs available"));
            batchSelect.firstChild.value = "";
            for (const run of runs) {
                const option = element("option", run.id);
                option.value = run.id;
                batchSelect.append(option);
            }
            batchSelect.disabled = !runs.length;
            if (runs.some((run) => run.id === selected)) batchSelect.value = selected;
            await loadBatch(preferred);
            return;
        }
        availableRuns = runs.map((run) => ({...run, parts: run.id.split("/")}))
            .filter((run) => run.parts.length === 4);
        populateSelectors(preferred.split("/"));
        if (!availableRuns.length) {
            clearRollout("No recorded evaluations in this log folder.");
        } else await loadRun();
    } catch (error) {
        $("connection").textContent = `Unable to list runs: ${error.message}`;
    } finally {
        refresh.disabled = false;
    }
}
selectors.forEach(({select}, level) => select.addEventListener("change", () => {
    populateSelectors(selectors.slice(0, level + 1).map(({select}) => select.value));
    loadRun();
}));
refresh.addEventListener("click", listRuns);
batchSelect.addEventListener("change", () => {
    history.replaceState(null, "", location.pathname);
    loadBatch();
});
listRuns();

"use strict";
document.title = "MobilizeAnything · Evaluation history";
document.querySelector(".eyebrow").textContent = "MOBILIZE ANYTHING / EVALUATION HISTORY";
document.querySelector(".reconstruction").hidden = true;
$("follow").checked = false;
$("follow").parentElement.hidden = true;
const selectors = ["Benchmark", "Task suite", "Task", "Run ID"].map((label, index) => {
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
toolbar.append(selectorHeading, selectorFields);
document.querySelector("header").after(toolbar);
let availableRuns = [];
function selectedRun() {
    return selectors.map(({select}) => select.value).join("/");
}
function populateSelectors(preferred = []) {
    let matches = availableRuns;
    selectors.forEach(({select}, level) => {
        const values = [...new Set(matches.map((run) => run.parts[level]))];
        if (level < 3) values.sort((a, b) => a.localeCompare(b));
        else values.sort().reverse();
        select.replaceChildren(...values.map((value) => {
            const option = element("option", value);
            option.value = value;
            return option;
        }));
        select.disabled = !values.length;
        if (!values.length) select.append(element("option", "No runs available"));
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
async function loadRun() {
    const sequence = ++loadSequence;
    if (!availableRuns.length) return;
    const runId = selectedRun();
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
        history.replaceState(null, "", `#${encodeURIComponent(runId)}`);
    } catch (error) {
        if (sequence !== loadSequence) return;
        $("connection").textContent = `Unable to load recording: ${error.message}`;
    }
}
async function listRuns() {
    refresh.disabled = true;
    try {
        const response = await fetch("/api/runs");
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        const runs = await response.json();
        const preferred = availableRuns.length ? selectedRun() : decodeURIComponent(location.hash.slice(1));
        availableRuns = runs.map((run) => ({...run, parts: run.id.split("/")}))
            .filter((run) => run.parts.length === 4);
        populateSelectors(preferred.split("/"));
        if (!availableRuns.length) {
            ++loadSequence;
            cards.clear();
            goalKey = "";
            render({state: {}, history: [], history_limit: 0, images: [], models: {},
                activity: "Recorded evaluation", outcome: null, statistics: {}});
            $("instruction").textContent = "Evaluation history";
            $("timeline").replaceChildren(element("p", "No recorded evaluations in this log folder.", "empty"));
            videos.replaceChildren();
            cameraCount.textContent = "0 cameras";
            configText.textContent = "";
            downloads.replaceChildren();
            $("connection").textContent = "No recorded evaluations";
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
listRuns();

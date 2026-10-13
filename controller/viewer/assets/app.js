"use strict";
const $ = (id) => document.getElementById(id);
const pretty = (value) => Array.isArray(value) ? value.map(pretty).join(", ")
    : typeof value === "string" ? value : JSON.stringify(value, null, 4);
let version = -1;
let currentImages = [];
let goalKey = "";
const cards = new Map();
function element(tag, text, className) {
    const node = document.createElement(tag);
    if (text !== undefined) node.textContent = text;
    if (className) node.className = className;
    return node;
}
function showCamera() {
    const image = currentImages.find((item) => item.camera_id === $("camera").value);
    if (!image) return;
    if ($("frame").getAttribute("src") !== image.url) $("frame").src = image.url;
    $("frame").hidden = false;
    $("camera-empty").hidden = true;
    $("camera-caption").textContent = `${image.camera_id} · Observation step ${image.step}`;
}
$("camera").addEventListener("change", showCamera);
function decoded(value) {
    if (typeof value !== "string") return value;
    try { return JSON.parse(value); } catch { return value; }
}
function isPose(value) {
    return value && Array.isArray(value.position) && value.position.length === 3
        && Array.isArray(value.quaternion_wxyz) && value.quaternion_wxyz.length === 4;
}
function containsPose(value) {
    return isPose(value) || (value && typeof value === "object"
        && Object.values(value).some(containsPose));
}
function factValue(value) {
    if (isPose(value)) {
        const pose = element("div", undefined, "pose");
        for (const [label, components, className] of [
            ["Position · x, y, z (m)", value.position, "pose-position"],
            ["Quaternion · w, x, y, z", value.quaternion_wxyz, "pose-quaternion"],
        ]) {
            const group = element("div", undefined, `pose-group ${className}`);
            group.append(element("span", label, "pose-label"),
                element("span", components.map((component) => typeof component === "number"
                    ? component.toFixed(4) : String(component)).join(", "), "pose-values"));
            pose.append(group);
        }
        const extra = Object.fromEntries(Object.entries(value)
            .filter(([key]) => !["position", "quaternion_wxyz"].includes(key)));
        if (Object.keys(extra).length) facts(pose, extra);
        return pose;
    }
    if (Array.isArray(value) && containsPose(value)) {
        const list = element("div", undefined, "pose-list");
        for (const item of value) list.append(factValue(item));
        return list;
    }
    if (value && typeof value === "object" && containsPose(value)) {
        const group = element("div");
        facts(group, value);
        return group;
    }
    return element("span", pretty(value));
}
function facts(parent, values) {
    const list = element("dl", undefined, "facts");
    for (const [key, value] of Object.entries(values || {})) {
        if (value == null) continue;
        const detail = element("dd");
        detail.append(factValue(value));
        list.append(element("dt", key.replaceAll("_", " ")), detail);
    }
    parent.append(list);
}
function goals(parent, subgoals) {
    const list = element("ol", undefined, "plan-list");
    for (const goal of subgoals || []) {
        const item = element("li");
        item.append(element("strong", goal.detail || goal.id), element("small", `Success: ${goal.success_criteria}`));
        list.append(item);
    }
    parent.append(list);
}
function toolBadges(tools) {
    const group = element("div", undefined, "tool-badges");
    const colors = ["#81d9ca", "#b6a7ff", "#82b9ee", "#ffc184", "#f3a5cf", "#c2db8d"];
    for (const tool of tools) {
        const name = typeof tool === "string" ? tool : tool.name;
        const badge = element("span", name, "tool-badge");
        const hash = Array.from(name).reduce((sum, char) => sum + char.charCodeAt(0), 0);
        badge.style.setProperty("--tool-color", colors[hash % colors.length]);
        if (tool.description) badge.title = tool.description;
        group.append(badge);
    }
    return group;
}
function measurementTable(parent, caption, headers, rows) {
    if (!rows.length) return;
    const wrapper = element("div", undefined, "measurement-table");
    const table = element("table");
    table.append(element("caption", caption));
    const head = element("thead");
    const heading = element("tr");
    for (const label of headers) {
        const cell = element("th", label);
        cell.scope = "col";
        heading.append(cell);
    }
    head.append(heading);
    const body = element("tbody");
    for (const row of rows) {
        const tr = element("tr");
        row.forEach((value, index) => {
            const cell = element(index === 0 ? "th" : "td", value == null ? "—"
                : typeof value === "number" ? value.toFixed(4) : String(value));
            if (index === 0) cell.scope = "row";
            tr.append(cell);
        });
        body.append(tr);
    }
    table.append(head, body);
    wrapper.append(table);
    parent.append(wrapper);
}
function trajectoryResult(parent, output) {
    const fields = ["measured_joints", "joint_errors", "joint_velocity", "joint_effort"];
    const jointNames = new Set(fields.flatMap((key) => Object.keys(output[key] || {})));
    const remaining = Object.fromEntries(Object.entries(output).filter(([key]) =>
        ![...fields, "pose_errors", "trajectories"].includes(key)));
    facts(parent, remaining);
    measurementTable(parent, "Joint measurements", ["Joint", "Measured", "Error", "Velocity", "Effort"],
        Array.from(jointNames, (joint) => [joint, ...fields.map((key) => output[key]?.[joint])]));
    measurementTable(parent, "Tool pose errors", ["Measurement", "Error", "Unit"],
        Object.entries(output.pose_errors || {}).map(([key, value]) => [
            key === "position_m" ? "Position" : key === "rotation_rad" ? "Rotation" : key.replaceAll("_", " "),
            value, key === "position_m" ? "m" : key === "rotation_rad" ? "rad" : "—",
        ]));
    for (const candidate of output.trajectories || []) {
        const section = element("section", undefined, "trajectory-candidate");
        section.append(element("h3", `Candidate ${candidate.index + 1}`));
        trajectoryResult(section, candidate);
        parent.append(section);
    }
}
function jointResult(parent, output) {
    const fields = ["joint_positions", "joint_target_ranges", "joint_velocity", "joint_effort"];
    const names = new Set(fields.flatMap((key) => Object.keys(output[key] || {})));
    measurementTable(parent, "Joint measurements", ["Joint", "Position", "Lower limit", "Upper limit", "Velocity", "Effort"],
        Array.from(names, (joint) => [joint, output.joint_positions?.[joint],
            output.joint_target_ranges?.[joint]?.[0], output.joint_target_ranges?.[joint]?.[1],
            output.joint_velocity?.[joint], output.joint_effort?.[joint]]));
    measurementTable(parent, "Gripper commands", ["Gripper", "Command"],
        Object.entries(output.gripper_commands || {}));
    facts(parent, Object.fromEntries(Object.entries(output)
        .filter(([key]) => ![...fields, "gripper_commands"].includes(key))));
}
function toolUse(parent, name, status) {
    const heading = element("div", undefined, "decision tool-use");
    heading.append(element("span", "Tool Use:"), toolBadges([name]));
    if (status) heading.append(element("span", `· ${status}`, "tool-status"));
    parent.append(heading);
}
function toolArguments(parent, name, args) {
    if (name !== "command_joints") {
        facts(parent, args);
        return;
    }
    measurementTable(parent, "Requested joint changes", ["Joint", "Delta"], Object.entries(args?.joint_deltas || {}));
    measurementTable(parent, "Requested gripper commands", ["Gripper", "Command"], Object.entries(args?.grippers || {}));
    facts(parent, Object.fromEntries(Object.entries(args || {})
        .filter(([key]) => !["joint_deltas", "grippers"].includes(key))));
}
function decision(parent, value) {
    if (value.action === "tool") {
        toolUse(parent, value.tool);
        toolArguments(parent, value.tool, value.args);
    } else {
        parent.append(element("p", value.action === "finish" ? "Subgoal complete" : "Revise the plan", "decision"));
        parent.append(element("p", value.reason, "message"));
    }
}
function toolResult(parent, record) {
    toolUse(parent, record.tool, record.status);
    toolArguments(parent, record.tool, record.args);
    if (record.error) parent.append(element("p", record.error, "error-message"));
    const output = record.output;
    if (!output) return;
    if (["inspect_joints", "command_joints"].includes(record.tool)) {
        jointResult(parent, output);
        return;
    }
    if (record.tool === "trajectory") {
        trajectoryResult(parent, output);
        return;
    }
    const segmentations = Array.isArray(output.objects) ? [output]
        : ["sam3", "perceive"].includes(record.tool) && Array.isArray(output.results) ? output.results : null;
    if (segmentations) {
        for (const segmentation of segmentations) {
            const cameras = segmentation.camera || output.cameras?.join(", ");
            parent.append(element("p", `${segmentation.text} · ${segmentation.objects.length} detected objects · ${cameras}`, "message"));
            for (const object of segmentation.objects) {
                facts(parent, {object: object.object_id || `#${object.index}`, confidence: object.score,
                    points: object.point_count, points_ref: object.points_ref,
                    association: object.association_status, cameras: object.cameras?.join(", "),
                    depth: object.points_unavailable});
            }
            for (const ambiguity of segmentation.ambiguities || []) {
                parent.append(element("p", `${ambiguity.reason}: ${ambiguity.detection_ids.join(", ")}`, "message"));
            }
        }
    } else if (Array.isArray(output.grasps)) {
        parent.append(element("p", `${output.grasps.length} grasp candidates · collision unchecked`, "message"));
        facts(parent, {grasp_ref: output.grasp_ref});
    } else if (Array.isArray(output.solutions)) {
        parent.append(element("p", `${output.solutions.filter((s) => s.success).length} / ${output.solutions.length} reachable targets`, "message"));
        facts(parent, {collision_status: output.collision_status, grasp_indices: output.grasp_indices});
    } else {
        facts(parent, output);
    }
}
function addEntry(entry) {
    const card = element("article", undefined, "entry");
    card.dataset.side = ["model_request", "tool_start"].includes(entry.event) ? "right" : "left";
    card.dataset.kind = entry.event;
    const role = entry.role || (entry.event.startsWith("tool_") ? "tool"
        : entry.event === "plan" ? "planner"
        : entry.event === "actor_decision" ? "actor" : "controller");
    card.dataset.role = role;
    const head = element("div", undefined, "entry-head");
    const names = {model_request: "Request", model_response: "Result", model_error: "Error",
        tool_start: "Request", tool_result: "Result", actor_decision: "Decision", plan: "Plan"};
    const title = element("div", undefined, "entry-title");
    const actorRequest = entry.event === "model_request" && role === "actor";
    if (actorRequest) {
        title.append(element("strong", `Subgoal ${(entry.subgoal_index ?? 0) + 1}, Step ${entry.subgoal_step ?? 1}`));
    } else {
        title.append(element("span", role, "entry-role"), element("span", "·", "entry-separator"),
            element("strong", names[entry.event] || entry.event.replaceAll("_", " ")));
    }
    head.append(title, element("span", `${actorRequest ? "" : `Step ${entry.step} · `}${new Date(entry.timestamp * 1000).toLocaleTimeString()}`, "entry-time"));
    card.append(head);
    if (entry.event === "model_request") {
        const payload = decoded(entry.payload);
        if (payload && typeof payload === "object") {
            if (payload.subgoal) {
                const box = element("div", undefined, "subgoal-box");
                box.append(element("strong", payload.subgoal.id, "subgoal-id"),
                    element("p", payload.subgoal.detail, "subgoal-detail"),
                    element("span", "Success condition", "subgoal-label"),
                    element("p", payload.subgoal.success_criteria, "subgoal-success"));
                card.append(box);
            } else card.append(element("p", payload.instruction || "Review current observations", "decision"));
            facts(card, {remaining_steps: payload.remaining_environment_steps,
                prior_tool_calls: payload.tool_history?.length,
                feedback: payload.validation_feedback, replan_reason: payload.replan_reason});
            if (payload.available_tools?.length) {
                card.append(element("p", "Available tools", "subgoal-label"), toolBadges(payload.available_tools));
            }
        } else card.append(element("p", String(payload), "message"));
        if (entry.images?.length) card.append(element("p", `${entry.images.length} images supplied: ` +
            entry.images.map((image) => `${image.group} / ${image.camera_id} (step ${image.step})`).join("; "), "image-note"));
    } else if (entry.event === "tool_result" || entry.event === "tool_start") {
        if (entry.tool_history?.length) toolResult(card, entry.tool_history.at(-1));
    } else {
        const value = decoded(entry.decision || entry.text);
        if (value?.action) decision(card, value);
        else if (value?.subgoals || entry.subgoals) goals(card, value?.subgoals || entry.subgoals);
        else if (entry.error || value) card.append(element("p", pretty(entry.error || value), "message"));
    }
    const previews = element("div", undefined, entry.event === "model_request" ? "request-previews" : "tool-previews");
    for (const preview of entry.previews || []) {
        if (preview.caption.includes(" / grasp / Grasp candidates ")) continue;
        const figure = element("figure", undefined, "tool-preview");
        const link = element("a");
        link.href = preview.url;
        link.target = "_blank";
        link.rel = "noopener";
        const image = element("img");
        image.src = preview.url;
        image.alt = preview.caption;
        image.loading = "lazy";
        link.append(image);
        figure.append(link, element("figcaption", `${preview.caption} · step ${preview.step}`));
        previews.append(figure);
    }
    if (previews.childNodes.length) card.append(previews);
    const details = element("details");
    details.append(element("summary", "Raw event & request details"), element("pre", JSON.stringify(entry, null, 4)));
    card.append(details);
    return card;
}
function render(data) {
    const state = data.state;
    $("instruction").textContent = state.instruction || "Waiting for the agent…";
    $("activity").textContent = data.activity;
    $("status").textContent = state.status || "Idle";
    $("steps").textContent = `Step ${state.steps || 0}${state.remaining_steps == null ? "" : ` · ${state.remaining_steps} remaining`}`;
    $("revision").textContent = `Plan revision ${state.plan_revision || 0}`;
    $("models").textContent = Object.entries(data.models || {}).map(([role, model]) => `${role}: ${model}`).join(" · ") || "Model —";
    $("scene-status").textContent = data.scene?.status || "Waiting for scene data…";
    if (data.scene?.port) {
        const url = new URL(window.location.href);
        url.port = data.scene.port;
        url.pathname = "/";
        url.search = "";
        url.hash = "";
        if ($("scene").getAttribute("src") !== url.href) $("scene").src = url.href;
        $("scene").hidden = false;
        $("scene-link").href = url.href;
        $("scene-link").hidden = false;
    }
    $("history-label").textContent = `Latest ${data.history_limit} events · oldest first`;
    const timeline = $("timeline");
    const visibleHistory = data.history.filter((entry, index) => {
        if (["planner_request", "actor_request"].includes(entry.event)) return false;
        if (entry.event === "plan" || entry.event === "actor_decision") {
            const previous = data.history[index - 1];
            const role = entry.event === "plan" ? "planner" : "actor";
            if (previous?.event === "model_response" && previous.role === role) return false;
        }
        return true;
    });
    if (visibleHistory.length && !cards.size) timeline.replaceChildren();
    const ids = new Set(visibleHistory.map((entry) => entry.id));
    for (const [id, card] of cards) {
        if (!ids.has(id)) { card.remove(); cards.delete(id); }
    }
    if (!visibleHistory.length && !timeline.childNodes.length) {
        timeline.append(element("p", "Waiting for model and tool activity…", "empty"));
    }
    let added = false;
    for (const entry of visibleHistory) {
        if (cards.has(entry.id)) continue;
        const card = addEntry(entry);
        cards.set(entry.id, card);
        timeline.append(card);
        added = true;
    }
    if (added && $("follow").checked) timeline.scrollTop = timeline.scrollHeight;
    const cameraKey = JSON.stringify(data.images.map((image) => image.camera_id));
    if ($("camera").dataset.key !== cameraKey) {
        const selected = $("camera").value;
        $("camera").replaceChildren(...data.images.map((image) => {
            const option = element("option", image.camera_id);
            option.value = image.camera_id;
            return option;
        }));
        if (data.images.some((image) => image.camera_id === selected)) $("camera").value = selected;
        $("camera").dataset.key = cameraKey;
    }
    currentImages = data.images;
    showCamera();
    const goals = state.subgoals || [];
    const index = state.subgoal_index || 0;
    const nextGoalKey = JSON.stringify([goals, index, state.status]);
    if (goalKey !== nextGoalKey) {
        goalKey = nextGoalKey;
        $("progress").textContent = `${Math.min(index, goals.length)} / ${goals.length}`;
        $("goals").replaceChildren(...goals.map((goal, i) => {
            const status = i < index ? "finished" : i === index ? (state.status === "running" ? "active" : "stopped") : "pending";
            const row = element("li", undefined, `goal ${status}`);
            if (status === "active") row.setAttribute("aria-current", "step");
            row.append(element("span", status === "finished" ? "✓" : status === "active" ? "▶" : "○", "marker"));
            const body = element("div");
            body.append(element("strong", `${i + 1}. ${goal.id} · ${status}`), element("p", goal.detail), element("small", `Success: ${goal.success_criteria}`));
            row.append(body);
            return row;
        }));
        if (!goals.length) $("goals").append(element("li", "Waiting for a plan…", "empty"));
    }
    $("feedback").textContent = [...new Set([state.feedback, state.replan_reason, state.stop_reason, state.external_stop_reason].filter(Boolean))].join("\n") || "No feedback yet.";
    renderStatistics(data);
    $("outcome").textContent = data.outcome ? pretty(data.outcome) : "Episode has not ended.";
}
function renderStatistics(data) {
    const stats = data.statistics || {};
    const timing = stats.timing || {};
    const number = (value, unit = "") => Number.isFinite(value) ? `${value.toFixed(3)}${unit}` : "—";
    const root = $("statistics");
    root.replaceChildren();
    const table = (title, headings, rows) => {
        const wrap = element("div", undefined, "measurement-table");
        const node = element("table");
        node.append(element("caption", title));
        const head = element("thead");
        const tr = element("tr");
        headings.forEach((text) => tr.append(element("th", text)));
        head.append(tr);
        node.append(head);
        const body = element("tbody");
        rows.forEach((values) => {
            const row = element("tr");
            values.forEach((text, i) => row.append(element(i ? "td" : "th", String(text))));
            body.append(row);
        });
        node.append(body);
        wrap.append(node);
        root.append(wrap);
    };
    table("Speed & timing", ["Metric", "Value"], [
        ["Episode runner wall time", number(timing.session_wall_seconds, " s")],
        ["Simulated time (steps × timestep)", number(timing.simulated_seconds, " s")],
        ["Simulation execution wall time", number(timing.execution_wall_seconds, " s")],
        ["Wall seconds / simulated second", number(timing.wall_seconds_per_simulated_second, " s/s")],
        ["Simulation speed / real time", number(timing.realtime_factor, "×")],
        ["Average simulation step latency", number(timing.mean_step_wall_seconds == null ? null : timing.mean_step_wall_seconds * 1000, " ms")],
        ["Control timestep", number(timing.control_timestep, " s")],
        ["Steps / budget", `${timing.executed_steps ?? "—"} / ${timing.max_steps ?? "—"}`],
        ["Plans / validation errors / runner errors", `${stats.plans || 0} / ${stats.validation_errors || 0} / ${stats.runner_errors || 0}`],
        ["Task success", data.outcome ? (data.outcome.success ? "Yes" : "No") : "—"],
        ["Outcome / reward", `${data.outcome?.reason || "In progress"} / ${number(data.outcome?.total_reward)}`],
    ]);
    root.append(element("p", "Runner time includes controller thinking and feedback. Execution measures env.step, including transport and rendering. Ratios exclude controller thinking. Values update after simulation steps and at episode end.", "image-note"));
    table(`Tool calls · ${stats.tool_calls || 0}`, ["Tool", "Calls", "Wall s", "Steps"],
        Object.entries(stats.tools || {}).map(([name, row]) => [name, `${row.calls}(${row.success}/${row.error}/${row.interrupted}/${row.running})`, number(row.wall_seconds), row.steps]));
    root.append(element("p", "Calls: total(ok/errors/interrupted/running). Tool wall time covers completed or interrupted calls, including simulation steps; it overlaps execution time. Tool success reports tool completion, not task success.", "image-note"));
    table("Model usage", ["Role", "Calls", "Wall s (Avg s)", "Tokens in / out"],
        Object.entries(stats.models || {}).map(([role, row]) => [role, `${row.requests}(${row.responses}/${row.errors})`, `${number(row.wall_seconds)}(${number(row.responses + row.errors ? row.wall_seconds / (row.responses + row.errors) : null)})`, `${row.input_tokens} / ${row.output_tokens}`]));
    root.append(element("p", "Calls: total(responses/errors). Wall time: total(average) seconds. Tokens: input / output. Usage is summed from reported responses; calls count requests, including failures, but exclude internal retries.", "image-note"));
}

async function poll() {
    try {
        const response = await fetch(`/api/state?since=${version}`, {signal: AbortSignal.timeout(5000)});
        if (response.status !== 204) {
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            const data = await response.json();
            render(data);
            version = data.version;
        }
        $("connection").textContent = "● Connected";
        $("connection").className = "badge live";
    } catch (error) {
        $("connection").textContent = "Reconnecting…";
        $("connection").className = "badge offline";
    } finally {
        setTimeout(poll, 350);
    }
}
if (!document.body.dataset.history) poll();

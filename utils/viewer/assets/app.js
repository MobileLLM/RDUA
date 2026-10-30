"use strict";
const $ = (id) => document.getElementById(id);
const pretty = (value) => Array.isArray(value) ? value.map(pretty).join(", ")
    : typeof value === "string" ? value : JSON.stringify(value, null, 4);
let version = -1;
let currentImages = [];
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
function addEntry(entry) {
    const card = element("article", undefined, "entry");
    card.dataset.side = ["model_request", "tool_start"].includes(entry.event) ? "right" : "left";
    card.dataset.kind = entry.event;
    const role = entry.role || window.agentView?.entryRole?.(entry)
        || (entry.event.startsWith("tool_") ? "tool" : (window.agentView?.role || "agent"));
    card.dataset.role = role;
    const head = element("div", undefined, "entry-head");
    const names = {model_request: "Request", model_response: "Result", model_error: "Error",
        tool_start: "Request", tool_result: "Result"};
    const title = element("div", undefined, "entry-title");
    const customTitle = window.agentView?.entryTitle?.(entry);
    if (customTitle) {
        title.append(element("strong", customTitle));
    } else {
        title.append(element("span", role, "entry-role"), element("span", "·", "entry-separator"),
            element("strong", names[entry.event] || entry.event.replaceAll("_", " ")));
    }
    head.append(title, element("span", `${customTitle ? "" : `Step ${entry.step} · `}${new Date(entry.timestamp * 1000).toLocaleTimeString()}`, "entry-time"));
    card.append(head);
    if (window.agentView?.renderEntry) window.agentView.renderEntry(card, entry);
    else facts(card, entry.payload || entry.response || entry);
    const previews = element("div", undefined, entry.event === "model_request" ? "request-previews" : "tool-previews");
    for (const preview of entry.previews || []) {
        if (window.agentView?.hidePreview?.(preview)) continue;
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
    $("revision").textContent = "";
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
    const visibleHistory = window.agentView?.visibleHistory?.(data) || data.history;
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
    window.agentView?.renderProgress?.(data);
    $("outcome").textContent = data.outcome ? pretty(data.outcome) : "Run has not ended.";
}


function renderModelStatistics(data, root = $("statistics")) {
    const number = (value) => Number.isFinite(value) ? value.toFixed(3) : "—";
    measurementTable(root, "Model usage", ["Role", "Calls", "Wall s (Avg s)", "Tokens in / out"],
        Object.entries(data.statistics?.models || {}).map(([role, row]) => [role,
            `${row.requests}(${row.responses}/${row.errors})`,
            `${number(row.wall_seconds)}(${number(row.responses + row.errors ? row.wall_seconds / (row.responses + row.errors) : null)})`,
            `${row.input_tokens} / ${row.output_tokens}`]));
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
document.addEventListener("DOMContentLoaded", () => {
    if (!document.body.dataset.history) poll();
});

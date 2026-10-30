"use strict";

const regionNumber = (value) => Number.isFinite(value) ? value.toFixed(3) : "—";
let taskInstruction = "";
let taskContext = null;

function contextBadge(parent, label, value) {
    if (value == null || value === "") return;
    const badge = element("span", undefined, "context-badge");
    badge.append(element("span", label), element("strong", String(value)));
    parent.append(badge);
}

function regionDiagram(region) {
    const svg = document.createElementNS("http://www.w3.org/2000/svg", "svg");
    svg.setAttribute("viewBox", "0 0 260 160");
    svg.setAttribute("role", "img");
    svg.setAttribute("aria-label", `${region.id}: local mounting surface, u points right, v points up`);
    svg.classList.add("region-diagram");
    function shape(tag, attributes, text) {
        const node = document.createElementNS(svg.namespaceURI, tag);
        for (const [key, value] of Object.entries(attributes)) node.setAttribute(key, value);
        if (text !== undefined) node.textContent = text;
        svg.append(node);
    }
    const [u, v] = region.size_uv_m || [];
    if (![u, v].every((value) => Number.isFinite(value) && value > 0)) {
        shape("text", {x: 130, y: 80, "text-anchor": "middle"}, "Dimensions unavailable");
        return svg;
    }
    const scale = Math.min(170 / u, 80 / v);
    const width = u * scale, height = v * scale;
    shape("rect", {x: 130 - width / 2, y: 80 - height / 2, width, height, rx: 2, class: "region-surface"});
    shape("text", {x: 130, y: 24, "text-anchor": "middle"}, `u · ${regionNumber(u)} m`);
    shape("text", {x: 130, y: 150, "text-anchor": "middle"}, `v · ${regionNumber(v)} m`);
    shape("path", {d: "M130 80 H204 M198 75 L204 80 L198 85", class: "region-u"});
    shape("path", {d: "M130 80 V42 M125 48 L130 42 L135 48", class: "region-v"});
    shape("circle", {cx: 130, cy: 80, r: 3, class: "region-origin"});
    shape("text", {x: 211, y: 84, class: "region-u"}, "+u");
    shape("text", {x: 141, y: 50, class: "region-v"}, "+v");
    shape("text", {x: 137, y: 99}, "0, 0");
    return svg;
}

function mountRegion(region, index) {
    const card = element("section", undefined, "mount-region");
    const header = element("div", undefined, "region-heading");
    header.append(element("span", String(index + 1).padStart(2, "0"), "region-index"),
        element("h4", region.id || "Unnamed region"));
    card.append(header, regionDiagram(region));
    const position = element("div", undefined, "region-position");
    position.append(element("span", "World origin · m", "context-label"));
    const coordinates = element("div", undefined, "region-coordinates");
    ["x", "y", "z"].forEach((axis, i) => {
        const coordinate = element("span");
        coordinate.append(element("span", axis), element("strong", regionNumber(region.origin_world_m?.[i])));
        coordinates.append(coordinate);
    });
    position.append(coordinates);
    card.append(position);
    const normal = region.normal_world;
    if (Array.isArray(normal)) {
        const axis = normal.findIndex((component) => Math.abs(component) > 0.999);
        const facing = axis >= 0 ? `${normal[axis] > 0 ? "+" : "−"}${["X", "Y", "Z"][axis]}`
            : normal.map(regionNumber).join(", ");
        card.append(element("p", `Surface normal · ${facing} world`, "region-note"));
    }
    const details = element("details", undefined, "region-details");
    details.append(element("summary", "Orientation & local bounds"));
    measurementTable(details, "Local axes in world coordinates", ["Axis", "X", "Y", "Z"],
        [["u", region.u_axis_world], ["v", region.v_axis_world], ["Normal", region.normal_world]]
            .map(([label, vector]) => [label, ...[0, 1, 2].map((i) => vector?.[i])]));
    const quaternion = region.quaternion_wxyz;
    if (Array.isArray(quaternion)) {
        details.append(element("p", `Quaternion (w, x, y, z): ${quaternion.map(regionNumber).join(", ")}`, "region-note"));
    }
    const [u, v] = region.size_uv_m || [];
    if ([u, v].every((value) => Number.isFinite(value) && value > 0)) {
        details.append(element("p", `Local bounds · u: ±${regionNumber(u / 2)} m · v: ±${regionNumber(v / 2)} m`, "region-note"));
    }
    card.append(details);
    return card;
}

function taskLoaded(card, entry) {
    const context = entry.context || {};
    taskContext = {...context, regions: entry.regions || [], cameras: entry.camera_names || []};
    const task = element("div", undefined, "codesign-task");
    task.append(element("span", "TASK BRIEF", "context-label"));
    const language = context.instruction;
    const instruction = typeof language === "string" ? language : language?.canonical;
    taskInstruction = instruction || context.description || context.task || "Robot codesign";
    task.append(element("h3", taskInstruction));
    if (context.description && context.description !== instruction) {
        task.append(element("p", context.description, "task-description"));
    }
    const identity = element("div", undefined, "context-badges");
    for (const [label, key] of [["Suite", "suite"], ["Task", "task"], ["Layout", "layout"],
        ["Style", "style"], ["Seed", "seed"]]) contextBadge(identity, label, context[key]);
    task.append(identity);
    const budgets = element("div", undefined, "context-budgets");
    contextBadge(budgets, "Robot limit", context.max_robots);
    contextBadge(budgets, "Module limit", context.max_modules);
    if (Array.isArray(entry.regions)) contextBadge(budgets, "Mount regions", entry.regions.length);
    task.append(budgets);
    if (context.targets?.length) measurementTable(task, "Required targets", ["ID", "Description"],
        context.targets.map(target => [target.id, target.description]));
    if (Array.isArray(language?.paraphrases) && language.paraphrases.length) {
        const alternatives = element("details", undefined, "task-paraphrases");
        alternatives.append(element("summary", "Alternative task wording"));
        const list = element("ul");
        for (const text of language.paraphrases) list.append(element("li", text));
        alternatives.append(list);
        task.append(alternatives);
    }
    if (context.scope) task.append(element("p", context.scope, "task-scope"));
    task.append(element("h3", "Mounting regions", "regions-title"),
        element("p", "Red surfaces match the scene overlays. Each diagram shows its local u/v plane, scaled to fit, with the origin at the center. Dimensions are in metres.", "region-note"));
    const regions = element("div", undefined, "mount-region-grid");
    (entry.regions || []).forEach((region, index) => regions.append(mountRegion(region, index)));
    if (!regions.childElementCount) regions.append(element("p", "No mounting regions supplied.", "region-note"));
    task.append(regions);
    card.append(task);
}

function promptSections(instructions) {
    const text = typeof instructions === "string" ? instructions : "";
    const headings = /^(ROBOT SCHEMA|MOUNT SCHEMA|COMPONENT CATALOG|TASK INSTANCE AND REQUIRED TARGETS|ROBOT EXAMPLES|REFERENCE SYNTAX \(adapt morphology to the task\)):\r?\n/gm;
    const sections = {};
    let key = "instructions", start = 0;
    for (const match of text.matchAll(headings)) {
        sections[key] = text.slice(start, match.index).trim();
        key = match[1];
        start = match.index + match[0].length;
    }
    sections[key] = text.slice(start).trim();
    return sections;
}

function contextAttachment(name, source, label) {
    const attachment = element("details", undefined, "context-attachment");
    const summary = element("summary");
    const identity = element("span", undefined, "attachment-identity");
    identity.append(element("strong", name), element("span", label));
    const bytes = new Blob([source]).size;
    const size = bytes < 1024 ? `${bytes} B` : `${(bytes / 1024).toFixed(1)} KB`;
    summary.append(identity, element("span", `${source.split("\n").length} lines · ${size}`, "attachment-size"));
    const body = element("div", undefined, "attachment-body");
    const download = element("a", "Download file", "attachment-download");
    download.download = name;
    download.href = `data:text/plain;charset=utf-8,${encodeURIComponent(source)}`;
    const code = element("pre");
    code.append(element("code", source));
    code.tabIndex = 0;
    code.setAttribute("aria-label", name);
    body.append(download, code);
    attachment.append(summary, body);
    return attachment;
}

function submissionAttachments(parent, sources) {
    if (!sources || typeof sources !== "object" || Array.isArray(sources)) return sources;
    const metadata = {...sources};
    const files = [];
    if (sources.robot_yaml && typeof sources.robot_yaml === "object" && !Array.isArray(sources.robot_yaml)) {
        const robots = Object.entries(sources.robot_yaml);
        metadata.robot_yaml = Object.fromEntries(robots.map(([id, source]) => {
            if (typeof source !== "string") return [id, source];
            const name = robots.length === 1 ? "robot.yaml" : `${id}.robot.yaml`;
            files.push([name, source, `Robot hardware · ${id}`]);
            return [id, name];
        }));
    }
    if (typeof sources.mount_yaml === "string") {
        files.push(["mount.yaml", sources.mount_yaml, "Robot mount manifest"]);
        metadata.mount_yaml = "mount.yaml";
    }
    if (files.length) {
        const attachments = element("section", undefined, "context-attachments submission-attachments");
        attachments.append(element("h3", `Attachments · ${files.length}`));
        for (const [name, source, label] of files) attachments.append(contextAttachment(name, source, label));
        parent.append(attachments);
    }
    return metadata;
}

function validationAssignments(parent, assignments, targets) {
    const hasResults = Array.isArray(targets);
    if (!hasResults && (!assignments || typeof assignments !== "object" || Array.isArray(assignments))) return false;
    const rows = hasResults ? targets : Object.entries(assignments).map(([target_id, robot_id]) => ({target_id, robot_id}));
    if (!rows.length) {
        parent.append(element("p", "No target assignments supplied.", "region-note"));
        return true;
    }
    const headers = ["Target", "Assigned robot"];
    if (hasResults) headers.push("Status", "Position error", "Rotation error");
    measurementTable(parent, hasResults ? "Target assignments and reachability" : "Target assignments", headers,
        rows.map(row => {
            const robot = row.robot_id ?? assignments?.[row.target_id];
            const values = [row.target_id, robot == null || robot === "" ? "Unassigned" : pretty(robot)];
            if (hasResults) values.push(row.satisfied ? "✓ Satisfied" : row.status,
                row.position_error_m == null ? "—" : `${(row.position_error_m * 1000).toFixed(1)} mm`,
                row.orientation_error_rad == null ? "—" : `${(row.orientation_error_rad * 180 / Math.PI).toFixed(1)}°`);
            return values;
        }));
    return true;
}

function toolRequest(card, name, argumentsValue) {
    card.append(toolBadges([name]));
    const argumentsObject = decoded(argumentsValue);
    let metadata = argumentsObject;
    if (name === "submit") metadata = submissionAttachments(card, argumentsObject);
    if (name === "submit" && validationAssignments(card, argumentsObject?.assignments)) {
        metadata = Object.fromEntries(Object.entries(metadata).filter(([key]) => key !== "assignments"));
    }
    if (metadata && Object.keys(metadata).length) facts(card, metadata);
}

const catalogueNumber = (value) => Number.isFinite(value)
    ? Number(value.toFixed(3)).toString() : "—";

function componentCatalogue(parent, catalogue) {
    if (!catalogue || typeof catalogue !== "object" || Array.isArray(catalogue)) return false;
    const section = element("section", undefined, "component-catalogue");
    section.append(element("h3", "Component catalogue"),
        element("p", "Installed components supplied to the designer. — means the catalogue does not specify a value.", "region-note"));
    if (catalogue.arm) {
        const arm = element("div", undefined, "catalogue-arm");
        arm.append(element("strong", "Rigid arms"), element("p", catalogue.arm.description, "region-note"));
        const badges = element("div", undefined, "context-badges");
        if (Number.isFinite(catalogue.arm.cube_size_m)) {
            contextBadge(badges, "Cubic cell", `${catalogueNumber(catalogue.arm.cube_size_m)} m`);
        }
        contextBadge(badges, "Dimensions", "Configurable");
        arm.append(badges);
        section.append(arm);
    }
    function profiles(kind, caption, headers, values) {
        const profiles = catalogue[kind]?.profiles;
        if (!Array.isArray(profiles) || !profiles.length) return;
        const group = element("div", undefined, "catalogue-table");
        measurementTable(group, `${caption} · ${profiles.length} profiles`, headers,
            profiles.map((profile) => [profile.id, ...values(profile)]));
        group.querySelectorAll("tbody th").forEach((cell, index) => {
            if (profiles[index].description) cell.title = profiles[index].description;
        });
        const scroll = group.querySelector(".measurement-table");
        scroll.tabIndex = 0;
        scroll.setAttribute("role", "region");
        scroll.setAttribute("aria-label", `${caption} component profiles`);
        section.append(group);
    }
    profiles("joint", "Joints", ["Profile", "Size (m)", "Mass (kg)", "Actuation", "Rated (N·m)", "Max (N·m)"],
        (profile) => [Array.isArray(profile.size_m) ? profile.size_m.map(catalogueNumber).join(" × ") : "—",
            catalogueNumber(profile.mass_kg), profile.motorized === true ? "Motorized"
                : profile.motorized === false ? "Passive" : "—",
            catalogueNumber(profile.rated_torque_nm), catalogueNumber(profile.max_torque_nm)]);
    profiles("gripper", "Grippers", ["Profile", "Mechanism", "Jaws", "Opening (m)", "Stroke (m)", "Mass (kg)", "Force (N)"],
        (profile) => [profile.mechanism || "—", catalogueNumber(profile.jaw_count),
            catalogueNumber(profile.opening_range_m), catalogueNumber(profile.jaw_stroke_m),
            catalogueNumber(profile.mass_kg), catalogueNumber(profile.max_force_n)]);
    parent.append(section);
    return true;
}

function requestTaskContext(parent, context) {
    if (!context) return;
    const brief = element("section", undefined, "request-task-context");
    const language = context.instruction;
    const instruction = typeof language === "string" ? language : language?.canonical;
    if (instruction || context.description) brief.append(element("p", instruction || context.description, "request-task-instruction"));
    const badges = element("div", undefined, "context-badges");
    for (const [label, key] of [["Suite", "suite"], ["Task", "task"], ["Layout", "layout"], ["Style", "style"],
        ["Seed", "seed"], ["Robot limit", "max_robots"], ["Module limit", "max_modules"]]) {
        contextBadge(badges, label, context[key]);
    }
    brief.append(badges);
    if (context.cameras?.length) {
        brief.append(element("p", `Cameras · ${context.cameras.join(" · ")}`, "region-note"));
    }
    if (context.regions?.length) {
        const regions = element("details", undefined, "request-regions");
        regions.append(element("summary", `Mounting surfaces · ${context.regions.length} regions`));
        measurementTable(regions, "Mount geometry in metres", ["Region", "u × v", "World origin (x, y, z)"],
            context.regions.map((region) => [region.id,
                (region.size_uv_m || []).map(regionNumber).join(" × "),
                (region.origin_world_m || []).map(regionNumber).join(", ")]));
        brief.append(regions);
    }
    if (context.scope) brief.append(element("p", context.scope, "region-note"));
    parent.append(brief);
}

function modelRequest(card, entry) {
    card.classList.add("codesign-request");
    const metadata = element("div", undefined, "context-badges request-metadata");
    contextBadge(metadata, "Model", entry.model);
    if (entry.turn != null) contextBadge(metadata, "Turn", entry.turn + 1);
    contextBadge(metadata, "Messages", entry.message_count);
    card.append(metadata);
    requestTaskContext(card, entry.context || (entry.turn === 0 ? taskContext : null));
    const sections = promptSections(entry.instructions);
    const contract = element("details", undefined, "request-contract");
    contract.open = entry.turn == null || entry.turn === 0;
    contract.append(element("summary", "Design context · instructions, components & attachments"));
    if (sections.instructions) {
        const instructions = element("details", undefined, "request-instructions");
        instructions.append(element("summary", "Design instructions"), element("p", sections.instructions, "message"));
        contract.append(instructions);
    }
    const catalogueText = sections["COMPONENT CATALOG"];
    if (catalogueText) {
        let catalogue;
        try { catalogue = JSON.parse(catalogueText); } catch { /* Preserve the source attachment below. */ }
        if (!componentCatalogue(contract, catalogue)) {
            contract.append(element("p", "The catalogue could not be displayed as a table. Its original content is available in the attachment below.", "region-note"));
        }
    }
    const files = [
        ["robot.schema.yaml", sections["ROBOT SCHEMA"], "Robot construction schema"],
        ["mount.schema.yaml", sections["MOUNT SCHEMA"], "Mount manifest schema"],
        ["robot_examples.txt", sections["ROBOT EXAMPLES"], "Reference YAML examples as supplied"],
        ["component_catalogue.json", catalogueText, "Original component metadata"],
    ].filter(([, source]) => source);
    if (files.length) {
        const attachments = element("section", undefined, "context-attachments");
        attachments.append(element("h3", `Attachments · ${files.length}`));
        for (const [name, source, label] of files) attachments.append(contextAttachment(name, source, label));
        contract.append(attachments);
    }
    card.append(contract);
}

function designToolResult(card, entry) {
    const metadata = {...entry};
    card.classList.add("codesign-tool-result");
    card.dataset.result = entry.error || entry.valid === false || entry.satisfied === false ? "needs-work" : "ready";
    if (!document.getElementById("codesign-tool-style")) {
        const style = document.createElement("style");
        style.id = "codesign-tool-style";
        style.textContent = `.codesign-tool-result {border-left: 3px solid #469b84;}
            .codesign-tool-result[data-result="needs-work"] {border-left-color: #c58a47;}
            .codesign-tool-result h3 {margin: 18px 0 12px; letter-spacing: -.02em;}
            .codesign-tool-result table {width:100%; border-collapse:collapse; font-size:13px;}
            .codesign-tool-result td, .codesign-tool-result th {padding:10px 12px; text-align:left; border-bottom:1px solid #8883;}
            .codesign-tool-result .region-details {margin-top:12px; padding:10px 12px; border:1px solid #8883; border-radius:10px;}
            .codesign-tool-result summary {cursor:pointer; font-weight:600;}
            .codesign-tool-result > .tool-previews {display:grid; grid-template-columns:repeat(auto-fit, minmax(min(100%, max(120px, calc((100% - 30px) / 4))), 1fr)); gap:10px; margin-top:16px;}
            .codesign-tool-result .tool-preview {margin:0; min-width:0;}
            .codesign-tool-result .tool-preview img {aspect-ratio:1; max-height:180px; object-fit:contain;}
            .codesign-tool-result .tool-preview figcaption {overflow-wrap:anywhere;}`;
        document.head.append(style);
    }
    const heading = element("div", undefined, "context-badges");
    contextBadge(heading, "Tool", entry.name);
    contextBadge(heading, "Revision", entry.revision ?? 0);
    contextBadge(heading, "Status", entry.status || (entry.error ? "error" : "captured"));
    card.append(heading);
    if (entry.error) card.append(element("p", entry.error, "message"));
    if (entry.name === "submit") {
        card.append(element("h3", entry.valid ? "Design spawned" : "Design rejected"));
        card.append(element("p", entry.valid
            ? `${(entry.robot_ids || []).join(" · ")} — scene cameras: ${(entry.camera_names || []).join(" · ")}`
            : "The previous simulator state is preserved.", "region-note"));
        if (entry.design) metadata.design = submissionAttachments(card, entry.design);
    }
    if (entry.name === "view") {
        card.append(element("h3", `Scene · ${entry.camera || "camera"}`));
    }
    if (entry.name === "submit" && entry.valid) {
        const rows = entry.targets || [];
        card.append(element("h3", `${rows.filter(row => row.satisfied).length} / ${rows.length} targets satisfied`));
        validationAssignments(card, entry.assignments, entry.targets ?? (entry.assignments ? undefined : rows));
        for (const row of rows) {
            const detail = element("details", undefined, "region-details");
            detail.append(element("summary", `${row.satisfied ? "✓" : "○"} ${row.target_id} · ${row.robot_id || "unassigned"}`));
            if (row.error) detail.append(element("p", row.error, "message"));
            if (row.collisions?.length) measurementTable(detail, "Collisions", ["Bodies", "Penetration"],
                row.collisions.map(c => [c.bodies.join(" ↔ "), `${(c.penetration_m * 1000).toFixed(1)} mm`]));
            facts(detail, row);
            card.append(detail);
        }
        card.append(element("p", entry.scope || "Assignments must cover every required target.", "region-note"));
    }
    const raw = element("details", undefined, "region-details");
    raw.append(element("summary", "Complete tool result"));
    facts(raw, Object.fromEntries(Object.entries(metadata).filter(([key]) => !["previews", "images", "id", "timestamp"].includes(key))));
    card.append(raw);
}

window.agentView = {
    role: "designer",
    visibleHistory(data) {
        return data.history.filter((entry) => entry.event !== "agent_context");
    },
    entryTitle(entry) {
        return entry.event === "task_loaded" ? "Task loaded" : null;
    },
    renderEntry(card, entry) {
        if (entry.event === "task_loaded") {
            taskLoaded(card, entry);
        } else if (entry.event === "model_request") {
            modelRequest(card, entry);
        } else if (entry.event === "tool_result") {
            designToolResult(card, entry);
        } else if (entry.event === "tool_start") {
            toolRequest(card, entry.name, entry.arguments);
        } else if (entry.event === "model_response") {
            const response = entry.response || {};
            for (const item of response.output || []) {
                if (item.type === "function_call") {
                    toolRequest(card, item.name, item.arguments);
                } else for (const part of item.content || []) {
                    if (part.text || part.refusal) card.append(element("p", part.text || part.refusal, "message"));
                }
            }
        } else facts(card, Object.fromEntries(Object.entries(entry)
            .filter(([key]) => !["previews", "images", "id", "timestamp"].includes(key))));
    },
    renderProgress(data) {
        if (taskInstruction) $("instruction").textContent = taskInstruction;
        $("progress-panel").hidden = true;
        $("statistics").replaceChildren();
        renderModelStatistics(data);
        $("revision").textContent = "Robot design";
        $("feedback").textContent = data.outcome?.summary || data.outcome?.error || "Design in progress";
        $("scene-caption").textContent = "Robot geometry, cameras and mounting regions.";
    },
};

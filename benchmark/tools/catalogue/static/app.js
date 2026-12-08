/* Repository-backed workspace and robot design catalogue. */
"use strict";

const state = { catalogue: null, entry: null, selection: null, controller: null, taskQuery: "", scene: null };
const main = document.querySelector("#main");
const searchIcon = '<svg width="13" height="13" viewBox="0 0 20 20" fill="none" stroke="currentColor" stroke-width="1.4" aria-hidden="true"><circle cx="8.5" cy="8.5" r="5.5"/><path d="m13 13 4 4"/></svg>';

/** Escape authored metadata before inserting it into HTML or attributes. */
function escapeHTML(value = "") {
  return String(value).replace(/[&<>"']/g, character => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[character]));
}

/** Construct a shareable, history-aware catalogue route. */
function routeFor(selection) {
  return `#${new URLSearchParams(Object.entries(selection).filter(([, value]) => value != null)).toString()}`;
}

/** Read a JSON API response and surface server errors to the current view. */
async function api(path, options = {}) {
  const response = await fetch(path, options);
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || `Request failed (${response.status})`);
  return result;
}

/** Wait for a short polling interval while allowing navigation to cancel it. */
function pause(signal) {
  return new Promise((resolve, reject) => {
    const timer = setTimeout(() => { signal?.removeEventListener("abort", abort); resolve(); }, 450);
    // End polling immediately when the user navigates to another scene.
    function abort() {
      clearTimeout(timer);
      reject(new DOMException("Navigation changed", "AbortError"));
    }
    if (signal?.aborted) abort();
    else signal?.addEventListener("abort", abort, { once: true });
  });
}

/** Queue a scene and wait for the native renderer without blocking the page. */
async function requestScene(selection, signal, onPreviews = null) {
  const response = await api("/api/scene", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(selection), signal });
  if (response.scene) return response.scene;
  if (response.previews && onPreviews) onPreviews(response.previews);
  for (;;) {
    const result = await api(`/api/jobs/${response.job}`, { signal });
    if (result.state === "ready") return result.scene;
    if (result.state === "error") throw new Error(result.error);
    await pause(signal);
  }
}

/** Apply responsive sidebar visibility and persist the desktop preference. */
function setSidebar(open) {
  const mobile = matchMedia("(max-width: 700px)").matches;
  document.body.classList.toggle("mobile-sidebar-open", mobile && open);
  if (!mobile) {
    document.body.classList.toggle("sidebar-hidden", !open);
    try { localStorage.setItem("catalogue-sidebar", open ? "open" : "closed"); } catch (_) { /* Storage can be unavailable in private browsing. */ }
  }
  document.querySelector("#sidebar-toggle").setAttribute("aria-expanded", String(open));
  document.querySelector("#sidebar-scrim").hidden = !(mobile && open);
  document.querySelector("#sidebar").inert = !open;
}

/** Build the sidebar from the same discovered workspace list as the home cards. */
function renderNavigation() {
  const entries = state.catalogue.workspaces;
  document.querySelector("#workspace-count").textContent = entries.length;
  document.querySelector("#workspace-nav").innerHTML = entries.map(entry => `<a class="nav-item" data-workspace="${escapeHTML(entry.id)}" href="${routeFor({ workspace: entry.id })}"><span class="nav-number">${escapeHTML(entry.number)}</span><span class="catalogue-name">${escapeHTML(entry.title)}</span><span class="nav-chevron" aria-hidden="true">›</span></a>`).join("");
}

/** Mark the currently selected workspace and update the breadcrumb. */
function updateNavigation(entry, robots = false) {
  document.querySelector(".overview-link").classList.toggle("active", !entry);
  document.querySelectorAll(".nav-item").forEach(link => {
    const active = link.dataset.workspace === entry?.id;
    link.classList.toggle("active", active);
    if (active) link.setAttribute("aria-current", "page");
    else link.removeAttribute("aria-current");
  });
  document.querySelector("#breadcrumbs").innerHTML = entry
    ? `<a href="#">Workspaces</a><span>/</span>${robots
      ? `<a class="catalogue-name" href="${routeFor({ workspace: entry.id })}">${escapeHTML(entry.title)}</a><span>/</span><strong>Robots</strong>`
      : `<strong class="catalogue-name">${escapeHTML(entry.title)}</strong>`}`
    : 'Library <span>/</span> <strong>Workspaces</strong>';
  document.title = `${entry ? entry.title : "Workspace catalogue"}${robots ? " Robots" : ""} · BYORobotSim`;
}

/** Display a clear image placeholder and lazily render missing home previews. */
function bindCardPreviews(entries) {
  document.querySelectorAll(".card-preview img").forEach(image => {
    image.addEventListener("error", async () => {
      const container = image.parentElement;
      const entry = entries.find(item => item.id === image.dataset.workspace);
      container.insertAdjacentHTML("afterbegin", '<div class="preview-missing"><span aria-hidden="true">◈</span><span>Preparing camera preview…</span></div>');
      image.hidden = true;
      try {
        const scene = await requestScene({ workspace: entry.id, layout: entry.default_layout, style: entry.default_style, preview_only: true }, state.controller.signal);
        if (!container.isConnected) return;
        const camera = scene.cameras.find(camera => camera.main) || scene.cameras[0];
        if (!camera) throw new Error("No authored cameras");
        image.src = camera.url;
        image.hidden = false;
        container.querySelector(".preview-missing")?.remove();
      } catch (error) {
        if (error.name !== "AbortError" && container.isConnected) {
          container.querySelector(".preview-missing").lastElementChild.textContent = "Preview unavailable";
          container.title = error.message;
        }
      }
    }, { once: true });
    // Assign after binding so even an immediate cached 404 is handled.
    image.src = image.dataset.src;
  });
}

/** Render workspace cards with real MuJoCo images and authored descriptions. */
function renderCards(query = "") {
  const normalized = query.trim().toLowerCase();
  const entries = state.catalogue.workspaces.filter(entry => `${entry.id} ${entry.title} ${entry.workspace_type.replaceAll("_", " ")} ${entry.description} ${entry.suites.map(suite => `${suite.name} ${suite.difficulty} ${suite.id}`).join(" ")} ${entry.tasks.map(task => `${task.title} ${task.id.replaceAll("_", " ")}`).join(" ")}`.toLowerCase().includes(normalized));
  document.querySelector("#visible-count").textContent = entries.length;
  document.querySelector("#workspace-grid").innerHTML = entries.map(entry => `<a class="workspace-card" href="${routeFor({ workspace: entry.id })}" aria-label="Explore ${escapeHTML(entry.title)}">
    <div class="card-preview">${entry.preview ? `<img data-src="${escapeHTML(entry.preview)}" data-workspace="${escapeHTML(entry.id)}" alt="MuJoCo camera view of ${escapeHTML(entry.title)}" loading="lazy">` : '<div class="preview-missing"><span aria-hidden="true">◈</span><span>No authored camera</span></div>'}<span class="card-index">WORKSPACE ${escapeHTML(entry.number)}</span><span class="card-3d">◇ &nbsp; EXPLORE IN 3D</span></div>
    <div class="card-body"><div class="card-title-row"><h3 class="catalogue-name">${escapeHTML(entry.title)}</h3><span class="card-arrow" aria-hidden="true">↗</span></div><p class="card-description">${escapeHTML(entry.description || "Explore this simulation workspace and its available tasks.")}</p><div class="card-meta"><span>${entry.layouts.length} ${entry.layouts.length === 1 ? "layout" : "layouts"}</span><span class="meta-dot">·</span><span>${entry.styles.length} ${entry.styles.length === 1 ? "style" : "styles"}</span><span class="meta-tasks">▤ &nbsp; ${entry.suites.length} ${entry.suites.length === 1 ? "suite" : "suites"} · ${entry.tasks.length} tasks</span></div></div>
  </a>`).join("") || '<div class="empty-state"><strong>No matching workspaces</strong>Try another workspace name or task.</div>';
  bindCardPreviews(entries);
}

/** Render the home page and searchable workspace overview. */
function renderHome() {
  const entries = state.catalogue.workspaces;
  const taskCount = entries.reduce((sum, entry) => sum + entry.tasks.length, 0);
  const suites = entries.flatMap(entry => entry.suites);
  const suiteBreakdown = ["easy", "medium", "hard"].map(level => `<li class="difficulty difficulty-${level}">${suites.filter(suite => suite.difficulty === level).length} ${level}</li>`).join("");
  const variantCount = entries.reduce((sum, entry) => sum + entry.variants, 0);
  main.innerHTML = `<section class="home-intro"><div><div class="eyebrow">THE SIMULATION COLLECTION</div><h1>Workspace catalogue<span style="color:var(--accent)">.</span></h1><p class="intro-copy">Explore the environments. Find the right task.<br>A closer look at the spaces where our robots learn to work.</p></div><div class="intro-stats"><div class="intro-stat"><strong>${String(entries.length).padStart(2, "0")}</strong><small>Workspaces</small></div><div class="intro-stat intro-stat-suites"><div><strong>${String(suites.length).padStart(2, "0")}</strong><small>Task suites</small></div><ul class="suite-breakdown" aria-label="Task suites by difficulty">${suiteBreakdown}</ul></div><div class="intro-stat"><strong>${String(taskCount).padStart(2, "0")}</strong><small>Tasks</small></div><div class="intro-stat"><strong>${String(variantCount).padStart(2, "0")}</strong><small>Scene variants</small></div></div></section>
    <div class="library-toolbar"><h2 class="section-title">All workspaces <span class="count-badge" id="visible-count">${entries.length}</span></h2><label class="search">${searchIcon}<input id="workspace-search" type="search" placeholder="Search workspaces or tasks…" aria-label="Search workspaces or tasks"></label><span class="view-label"><span aria-hidden="true">▦</span> Grid view</span></div>
    ${state.catalogue.errors.length ? `<details class="catalogue-notice"><summary>${state.catalogue.errors.length} source documents need attention</summary>${state.catalogue.errors.map(error => `<p>${escapeHTML(error)}</p>`).join("")}</details>` : ""}
    <section class="workspace-grid" id="workspace-grid" aria-label="Workspace previews"></section>`;
  document.querySelector("#workspace-search").addEventListener("input", event => renderCards(event.target.value));
  renderCards();
}

/** Render each entity's authored joint positions as a compact, accessible table. */
function renderInitialStates(initialStates) {
  return Object.entries(initialStates).map(([entity, values]) => {
    const rows = [];
    if (values.default_joint_position !== undefined) rows.push(["All movable joints (default)", values.default_joint_position]);
    if (values.primary_joint_position !== undefined) rows.push(["Primary joint", values.primary_joint_position]);
    rows.push(...Object.entries(values.joint_positions || {}));
    return `<table class="task-state-table"><caption>${escapeHTML(entity)}</caption><thead><tr><th scope="col">Joint</th><th scope="col">Position</th></tr></thead><tbody>${rows.map(([joint, value]) => {
      const display = typeof value === "number" ? String(Number(value.toPrecision(6))) : value;
      return `<tr><th scope="row">${escapeHTML(joint)}</th><td title="${escapeHTML(value)}">${escapeHTML(display)}</td></tr>`;
    }).join("")}</tbody></table>`;
  }).join("");
}

/** Render the task's YAML observation keys, array shapes, and descriptions. */
function renderObservations(observations = {}) {
  const fields = Object.entries(observations);
  if (!fields.length) return '<div class="task-label">Extended observations</div><p>No extended observations declared.</p>';
  const variableLength = fields.some(([, field]) => field.shape.includes("N"));
  return `<table class="task-observation-table"><caption>Extended observations</caption><colgroup><col class="observation-key"><col class="observation-shape"><col></colgroup><thead><tr><th scope="col">Key</th><th scope="col">Dim.</th><th scope="col">Description</th></tr></thead><tbody>${fields.map(([key, field]) => {
    const shape = `(${field.shape.join(", ")}${field.shape.length === 1 ? "," : ""})`;
    return `<tr><th scope="row"><code>${escapeHTML(key).replaceAll("_", "_<wbr>")}</code></th><td class="observation-dimension">${escapeHTML(shape)}</td><td>${escapeHTML(field.description)}</td></tr>`;
  }).join("")}</tbody></table><div class="task-state-note">Optional <code>obs["privileged_obs"]</code> fields; enable <code>allow_privileged_obs=True</code>. All values are float32.${variableLength ? " N is the number of remaining targets and can be zero." : ""}</div>`;
}

/** Render a task accordion, preserving the selection when filtering its list. */
function renderTasks() {
  const query = state.taskQuery.toLowerCase();
  const tasks = state.entry.tasks.filter(task => `${task.suite_name} ${task.difficulty} ${task.suite} ${task.title} ${task.id.replaceAll("_", " ")} ${task.language.canonical || ""} ${(task.metadata.tags || []).join(" ")}`.toLowerCase().includes(query));
  /** Render one task inside its suite group with a unique accordion target. */
  function taskCard(task) {
    const index = tasks.indexOf(task);
    const key = `${task.suite}/${task.id}`;
    const active = state.selection.task === key;
    const bindings = Object.entries(task.region_bindings).map(([role, region]) => `<div><strong>${escapeHTML(role.replaceAll("_", " "))}</strong> · ${escapeHTML(region)}</div>`).join("");
    return `<article class="task-item ${active ? "active" : ""}"><h3><button class="task-toggle" data-task="${escapeHTML(key)}" aria-expanded="${active}" aria-controls="task-content-${index}"><span><span class="task-icon" aria-hidden="true">${active ? "◉" : "◇"}</span><span class="catalogue-name">${escapeHTML(task.title)}</span></span><span class="task-chevron" aria-hidden="true">${active ? "−" : "+"}</span></button></h3><div class="task-content" id="task-content-${index}" ${active ? "" : "hidden"}>
      <div class="task-label">Description</div><p>${escapeHTML(task.metadata.description || task.language.canonical || task.title)}</p>
      <div class="task-label">Instruction</div><p class="instruction">${escapeHTML(task.language.canonical || task.title)}</p>
      ${bindings ? `<div class="task-label">Task regions</div><div class="task-bindings">${bindings}</div>` : ""}
      ${Object.keys(task.initial_states).length ? `<div class="task-label">Initial state</div><div class="task-states">${renderInitialStates(task.initial_states)}</div><div class="task-state-note">Positions in rad (rotation) or m (translation).</div>` : ""}
      ${renderObservations(task.extended_observations)}
      <div class="task-tags">${(task.metadata.tags || []).map(tag => `<span class="task-tag">${escapeHTML(tag)}</span>`).join("")}</div><div class="task-source">${escapeHTML(task.suite)}/${escapeHTML(task.source)}<br>${task.object_count} task ${task.object_count === 1 ? "object" : "objects"}</div></div></article>`;
  }
  document.querySelector("#task-list").innerHTML = state.entry.suites.map(suite => {
    const members = tasks.filter(task => task.suite === suite.id);
    if (!members.length) return "";
    return `<section class="task-suite" aria-label="${escapeHTML(suite.name)}"><div class="suite-heading"><div><strong>${escapeHTML(suite.name)}</strong><small>${escapeHTML(suite.id)} · ${members.length} of ${suite.task_count} tasks</small></div><span class="difficulty difficulty-${escapeHTML(suite.difficulty)}">${escapeHTML(suite.difficulty)}</span></div>${members.map(taskCard).join("")}</section>`;
  }).join("") || `<div class="task-empty">${state.entry.tasks.length ? "No matching tasks. Try another search." : "No tasks authored for this workspace yet."}</div>`;
  document.querySelector("#workspace-only").classList.toggle("active", !state.selection.task);
  document.querySelector("#workspace-only").setAttribute("aria-pressed", String(!state.selection.task));
}

/** Populate all camera tiles for the currently loaded workspace or task scene. */
function renderCameras(scene) {
  document.querySelector("#camera-count").textContent = scene.cameras.length;
  document.querySelector("#camera-grid").innerHTML = scene.cameras.map((camera, index) => `<article class="camera-card"><button class="camera-image" data-camera="${index}" aria-label="Enlarge ${escapeHTML(camera.id)} camera preview"><img src="${escapeHTML(camera.url)}" alt="${escapeHTML(camera.id)} camera · ${escapeHTML(state.selection.task ? state.entry.tasks.find(task => `${task.suite}/${task.id}` === state.selection.task)?.title : state.entry.title)}"></button><div class="camera-card-meta"><strong>${escapeHTML(camera.id)}${camera.main ? '<span class="camera-primary">MAIN</span>' : ""}</strong><small>${camera.resolution[0]} × ${camera.resolution[1]}</small></div></article>`).join("") || '<div class="camera-placeholder">This layout has no authored cameras.</div>';
}

/** Describe workspace frames and each robot's yaw-adjusted mount binding. */
function renderAnnotations(scene) {
  const robotMounts = scene.robot_mounts || [];
  const bindings = robotMounts.map(binding => {
    const yaw = binding.robot_frame == null ? "" : ` · yaw ${Number(binding.mount_yaw.toFixed(4))} rad`;
    const title = `${binding.role}; ${binding.robot_frame || binding.robot_face}; position [${binding.position.map(value => value.toFixed(3)).join(", ")}] m; WXYZ [${binding.wxyz.join(", ")}]`;
    return `<span class="annotation-chip mount" title="${escapeHTML(title)}">${escapeHTML(`${binding.robot}/${binding.id} → ${binding.mount}${yaw}`)}</span>`;
  }).join("");
  document.querySelector("#annotations").innerHTML = `<details class="annotation-details"><summary>Scene annotations · ${scene.regions.length} regions · ${scene.mounts.length} workspace mounts${robotMounts.length ? ` · ${robotMounts.length} robot mounts` : ""}</summary><div class="annotation-group">${scene.regions.map(region => `<span class="annotation-chip" title="${escapeHTML(`${region.kind}; position [${region.position.map(value => value.toFixed(3)).join(", ")}] m; size [${region.size.join(", ")}] m; WXYZ [${region.wxyz.join(", ")}]; ${region.allows.join(", ")}`)}">${escapeHTML(region.id)}</span>`).join("")}${scene.mounts.map(mount => `<span class="annotation-chip mount" title="${escapeHTML(`Workspace frame; position [${mount.position.map(value => value.toFixed(3)).join(", ")}] m; WXYZ [${mount.wxyz.join(", ")}]`)}">${escapeHTML(mount.id)}</span>`).join("")}${bindings}</div></details>`;
}

/** Load the Viser embed and any workspace or task camera previews. */
async function loadScene() {
  const selection = { ...state.selection };
  const controller = state.controller;
  const frame = document.querySelector("#scene-frame");
  try {
    const scene = await requestScene(selection, controller.signal, selection.sample ? null : previews => {
      if (!controller.signal.aborted) {
        state.scene = { ...previews, viewer: null };
        renderCameras(state.scene);
        renderAnnotations(state.scene);
      }
    });
    if (controller.signal.aborted) return;
    state.scene = scene;
    if (!selection.sample) renderCameras(scene);
    renderAnnotations(scene);
    // The initial about:blank load must not dismiss the overlay before the scene arrives.
    frame.onload = () => {
      if (!controller.signal.aborted && frame.contentDocument?.readyState === "complete"
          && frame.contentWindow.location.pathname.startsWith("/scenes/")) {
        document.querySelector("#scene-loading").hidden = true;
      }
    };
    frame.src = scene.viewer;
    frame.hidden = false;
    if (!selection.sample) {
      const task = state.entry.tasks.find(task => `${task.suite}/${task.id}` === selection.task);
      document.querySelector("#scene-context").innerHTML = `<span class="context-pill">${task ? "Task scene" : "Workspace scene"}</span><span>${escapeHTML(task?.language.canonical || "Explore the workspace, regions, and robot mounting frames.")}</span>`;
    }
  } catch (error) {
    if (error.name === "AbortError") return;
    document.querySelector("#scene-loading").hidden = true;
    document.querySelector("#scene-error").hidden = false;
    document.querySelector("#scene-error-message").textContent = error.message;
    const cameraGrid = document.querySelector("#camera-grid");
    if (cameraGrid && !state.scene) cameraGrid.innerHTML = '<div class="camera-placeholder">Camera previews could not be loaded.</div>';
  }
}

/** Reuse the same Viser panel and keyboard-accessible controls on both detail pages. */
function viewerPanel(title, loadingMessage) {
  return `<div class="viewer-panel" id="viewer-panel"><div class="panel-heading"><span class="panel-title"><span class="status-dot"></span> INTERACTIVE SCENE <span class="viewer-badge">Viser</span></span><div class="panel-actions"><button class="icon-button" id="reset-view" title="Reset camera view" aria-label="Reset camera view">↺</button><button class="icon-button" id="fullscreen-view" title="Expand 3D viewer" aria-label="Expand 3D viewer">⛶</button></div></div>
    <div class="viewer-area"><iframe id="scene-frame" title="Interactive 3D ${escapeHTML(title)} scene" allow="fullscreen" hidden></iframe><div class="scene-loading" id="scene-loading" role="status"><span class="spinner"></span><span>Preparing your scene</span><small>${escapeHTML(loadingMessage)}</small></div><div class="scene-error" id="scene-error" role="alert" hidden><strong>Scene could not be loaded</strong><p id="scene-error-message"></p><button class="small-button" id="retry-scene">Try again</button></div></div>
    <div class="viewer-caption"><span><span><i class="legend-region"></i> Regions</span><span><i class="legend-mount">↗</i> Mount poses · XYZ</span></span><span>Drag to orbit · Scroll to zoom</span></div></div>`;
}

/** Connect the Viser controls and load the selected scene. */
function bindViewer() {
  document.querySelector("#reset-view").addEventListener("click", () => {
    if (state.scene?.viewer) document.querySelector("#scene-frame").src = state.scene.viewer;
  });
  document.querySelector("#fullscreen-view").addEventListener("click", async () => {
    try {
      if (document.fullscreenElement) await document.exitFullscreen();
      else await document.querySelector("#viewer-panel").requestFullscreen();
    } catch (_) { /* Some embedded browsers do not grant fullscreen access. */ }
  });
  document.querySelector("#retry-scene").addEventListener("click", () => {
    document.querySelector("#scene-error").hidden = true;
    document.querySelector("#scene-loading").hidden = false;
    loadScene();
  });
  loadScene();
}

/** Build a consistent layout, style, or sample selector. */
function selectField(id, label, options, selected) {
  return `<label class="select-field"><span>${label}</span><select id="${id}" aria-label="Select ${label.toLowerCase()}">${options.map(option =>
    `<option value="${escapeHTML(option.id)}" ${option.id === selected ? "selected" : ""} ${option.disabled ? "disabled" : ""}>${escapeHTML(option.title)}</option>`).join("")}</select></label>`;
}

/** Build option labels for authored layout and style IDs. */
function variantOption(id) {
  return { id, title: id.replace(/^layout/, "Layout ").replace(/^style/, "Style ") };
}

/** Render layout/style controls, interactive scene, camera gallery, and task column. */
function renderWorkspace(entry, params) {
  const layout = params.get("layout") || entry.default_layout;
  const styles = entry.compatible_styles[layout];
  if (!styles?.length) throw new Error("This workspace layout is unavailable.");
  const style = styles.includes(params.get("style")) ? params.get("style") : styles[0];
  const task = params.get("task");
  if (task && !entry.tasks.some(item => `${item.suite}/${item.id}` === task)) throw new Error("This task is unavailable in the selected workspace.");
  state.entry = entry;
  state.selection = { workspace: entry.id, layout, style, task };
  const layoutDoc = entry.layouts.find(item => item.id === layout);
  const styleDoc = entry.styles.find(item => item.id === style);
  const taskSuite = entry.tasks.find(item => `${item.suite}/${item.id}` === task)?.suite;
  const robotsRoute = routeFor({ workspace: entry.id, view: "robots", layout, style, suite: taskSuite });
  const layoutOptions = entry.layouts.map(item => ({ ...variantOption(item.id), disabled: !entry.compatible_styles[item.id]?.length }));
  main.innerHTML = `<div class="detail-heading"><div><div class="eyebrow">WORKSPACE ${escapeHTML(entry.number)}</div><h1>${escapeHTML(entry.title)}</h1><p class="intro-copy">${escapeHTML(layoutDoc.description || entry.description)}</p></div><div class="detail-actions"><a class="back-link" href="#">← &nbsp; All workspaces</a><a class="back-link robots-link" href="${robotsRoute}">Show Robots <span aria-hidden="true">↗</span></a></div></div>
    <div class="detail-grid"><section class="scene-column" aria-label="Scene and camera previews"><div class="variant-toolbar">${selectField("layout-select", "Layout", layoutOptions, layout)}${selectField("style-select", "Style", styles.map(variantOption), style)}<span class="variant-count">${entry.variants} compatible ${entry.variants === 1 ? "variant" : "variants"}</span></div><p class="variant-description">${escapeHTML(styleDoc.description)}</p>
    ${viewerPanel(entry.title, "Loading geometry and rendering the camera previews…")}<div class="scene-context" id="scene-context"><span class="context-pill">${task ? "Task scene" : "Workspace scene"}</span><span>Loading selected scene…</span></div>
    <section class="camera-section"><div class="section-heading-row"><h2 class="section-title">Camera previews <span class="count-badge" id="camera-count">—</span></h2><small>MuJoCo render <span aria-hidden="true">↗</span></small></div><div class="camera-grid" id="camera-grid"><div class="camera-placeholder">Camera previews will appear with your scene.</div></div></section><div id="annotations"></div></section>
    <aside class="task-panel" aria-label="Workspace tasks"><div class="task-panel-header"><h2>Task suites <span class="count-badge">${entry.suites.length}</span></h2><p>${entry.tasks.length} tasks across ${entry.suites.length} suites. Select a task to explore its scene and instructions.</p><label class="search task-search">${searchIcon}<input id="task-search" type="search" placeholder="Find a task…" aria-label="Search tasks" value="${escapeHTML(state.taskQuery)}"></label></div><button class="workspace-only ${task ? "" : "active"}" id="workspace-only" aria-pressed="${!task}"><span>◇ &nbsp; Workspace only</span><span aria-hidden="true">${task ? "↗" : "✓"}</span></button><div class="task-list" id="task-list"></div></aside></div>`;
  renderTasks();
  document.querySelector("#layout-select").addEventListener("change", event => {
    const available = entry.compatible_styles[event.target.value];
    location.hash = routeFor({ ...state.selection, layout: event.target.value, style: available.includes(style) ? style : available[0] });
  });
  document.querySelector("#style-select").addEventListener("change", event => { location.hash = routeFor({ ...state.selection, style: event.target.value }); });
  document.querySelector("#task-search").addEventListener("input", event => { state.taskQuery = event.target.value; renderTasks(); });
  document.querySelector("#task-list").addEventListener("click", event => {
    const button = event.target.closest("[data-task]");
    if (button) location.hash = routeFor({ ...state.selection, task: button.dataset.task === state.selection.task ? null : button.dataset.task });
  });
  document.querySelector("#workspace-only").addEventListener("click", () => { location.hash = routeFor({ ...state.selection, task: null }); });
  document.querySelector("#camera-grid").addEventListener("click", event => {
    const button = event.target.closest("[data-camera]");
    if (!button || !state.scene) return;
    const camera = state.scene.cameras[Number(button.dataset.camera)];
    document.querySelector("#camera-dialog-title").textContent = `${state.entry.title} · ${camera.id}`;
    const image = document.querySelector("#camera-dialog-image");
    image.src = camera.url;
    image.alt = `${camera.id} MuJoCo camera preview`;
    document.querySelector("#camera-dialog-caption").textContent = `MuJoCo · Authored resolution ${camera.resolution.join(" × ")} · Preview ${camera.preview_resolution.join(" × ")}`;
    document.querySelector("#camera-dialog").showModal();
  });
  bindViewer();
}

/** Format a saved value while keeping the original available on hover. */
function resultValue(value, type = "text") {
  if (value == null || value === "" || /^N\/A\b/i.test(value)) return `<span class="missing-value" title="${escapeHTML(value || "Not recorded")}">N/A</span>`;
  let display = value;
  if (type === "date") {
    const date = new Date(value);
    if (!Number.isNaN(date.valueOf())) display = new Intl.DateTimeFormat(undefined, {
      dateStyle: "medium", timeStyle: "short",
    }).format(date);
  } else if (type === "metric" && Number.isFinite(Number(value))) {
    display = Number(Number(value).toPrecision(6));
  } else if (type === "tokens" && /^\d+$/.test(value)) {
    display = new Intl.NumberFormat().format(BigInt(value));
  } else if (type === "usd" && Number.isFinite(Number(value))) {
    display = new Intl.NumberFormat(undefined, {
      style: "currency", currency: "USD", minimumFractionDigits: 2, maximumFractionDigits: 4,
    }).format(Number(value));
  } else if (type === "tool") {
    display = value.replace(/\s+\([^)]*\)\s*$/, "");
  }
  return `<span title="${escapeHTML(value)}">${escapeHTML(display)}</span>`;
}

/** Present design metadata, session usage and cost, and episode metrics. */
function robotResults(design) {
  const process = design.kind === "robots" ? "Design" : "Deployment";
  const showModuleCost = !["franka", "ur5"].includes(design.kind);
  const fields = [
    ["Input type", "input_type"], ["EEF tools", "ground_truth_eef_tools", "tool"], ["Robot count", "robot_count"],
    [`${process} start`, "process_started_at", "date"], [`${process} finish`, "process_finished_at", "date"],
    [`${process} duration`, "total_design_duration"], [`${process} trials`, "trial_count"], ["Model", "model"],
  ];
  const tokenFields = [
    ["Total tokens", "total_tokens", "tokens"], ["Cost (USD)", "total_cost_usd", "usd"],
    ["Input tokens", "total_input_tokens", "tokens"],
    ["Output tokens", "total_output_tokens", "tokens"], ["Cached input (included)", "total_cached_input_tokens", "tokens"],
    ["Reasoning output (included)", "total_reasoning_output_tokens", "tokens"],
  ];
  const rows = design.tasks.map(task => {
    const success = task.success?.toLowerCase();
    const status = success === "true" ? '<span class="result-status passed">Yes</span>'
      : success === "false" ? '<span class="result-status failed">No</span>' : resultValue(task.success);
    const title = escapeHTML(task.title).replace(/([a-z0-9])([A-Z])/g, "$1<wbr>$2");
    const cost = showModuleCost ? `<td>${resultValue(task.module_cost, "metric")}</td>` : "";
    return `<tr><th scope="row" class="catalogue-name" title="${escapeHTML(task.task)}">${title}</th><td>${resultValue(task.reward, "metric")}</td><td>${resultValue(task.effort, "metric")}</td>${cost}<td>${status}</td></tr>`;
  }).join("");
  return `<aside class="results-column" aria-label="Robot design results">
    <section class="task-panel results-card"><div class="task-panel-header"><h2>${process} details</h2></div><dl class="design-metadata">${fields.map(([label, key, type]) =>
      `<div><dt>${label}</dt><dd>${resultValue(design.metadata[key], type)}</dd></div>`).join("")}</dl></section>
    <section class="task-panel results-card"><div class="task-panel-header"><h2>Session token usage</h2></div><dl class="design-metadata">${tokenFields.map(([label, key, type]) =>
      `<div><dt>${label}</dt><dd>${resultValue(design.metadata[key], type)}</dd></div>`).join("")}</dl></section>
    <section class="task-panel results-card"><div class="task-panel-header"><h2 id="task-results-heading">Task results <span class="count-badge">${design.tasks.length}</span></h2></div>
    ${rows ? `<div class="results-table-wrap"><table class="results-table" aria-labelledby="task-results-heading"><thead><tr><th scope="col">Task</th><th scope="col">Reward</th><th scope="col">Effort</th>${showModuleCost ? '<th scope="col">Module cost</th>' : ""}<th scope="col">Success</th></tr></thead><tbody>${rows}</tbody></table></div>`
      : '<p class="task-empty">No task results were recorded for this sample.</p>'}</section>
    </aside>`;
}

/** List all saved demos, including failed episodes and any unscored recordings. */
function robotDemos(design) {
  const count = design.demos.filter(demo => demo.url).length;
  const cards = design.demos.map(demo => `<article class="camera-card">
    ${demo.url
      ? `<video class="demo-video" controls playsinline preload="metadata" src="${escapeHTML(demo.url)}" aria-label="${escapeHTML(demo.title)} demo"></video>`
      : '<div class="demo-missing">No recording available</div>'}
    <div class="camera-card-meta"><strong class="catalogue-name">${escapeHTML(demo.title)}</strong></div></article>`).join("");
  return `<section class="robot-demos" aria-labelledby="task-demos-heading"><div class="section-heading-row"><h2 class="section-title" id="task-demos-heading">Task demos <span class="count-badge">${count}</span></h2></div>
    <div class="camera-grid">${cards || '<div class="camera-placeholder">No demos were recorded for this sample.</div>'}</div></section>`;
}

/** Render the numbered design that matches the selected layout and style. */
function renderRobots(entry, params) {
  state.entry = entry;
  state.selection = null;
  const designs = entry.robot_designs;
  const layouts = entry.layouts.map(item => item.id).filter(id => designs.some(design => design.layout === id));
  const layout = layouts.includes(params.get("layout")) ? params.get("layout") : layouts[0];
  const styles = entry.compatible_styles[layout]?.filter(id => designs.some(design => design.layout === layout && design.style === id)) || [];
  const style = styles.includes(params.get("style")) ? params.get("style") : styles[0];
  const workspaceRoute = routeFor({ workspace: entry.id, layout: layout || params.get("layout"), style: style || params.get("style") });
  const heading = `<div class="detail-heading"><div><div class="eyebrow">WORKSPACE ${escapeHTML(entry.number)} / ROBOT DESIGNS</div><h1>${escapeHTML(entry.title)} Robots</h1><p class="intro-copy">Explore mounted robot designs and watch their recorded task demos.</p></div><a class="back-link" href="${workspaceRoute}"><span aria-hidden="true">←</span> Workspace</a></div>`;
  if (!designs.length) {
    main.innerHTML = `${heading}<div class="empty-state"><strong>No robot designs yet</strong>This workspace has no saved robot design samples.</div>`;
    return;
  }

  const suites = entry.suites;
  const suite = suites.find(item => item.id === params.get("suite")) || suites.find(item => designs.some(design => design.layout === layout && design.style === style && design.suite === item.id)) || suites[0];
  const samples = designs.filter(design => design.layout === layout && design.style === style && design.suite === suite.id)
    .sort((a, b) => ({ robots: 0, franka: 1, "adaptive-franka": 2, ur5: 3 }[a.kind] ?? 4)
      - ({ robots: 0, franka: 1, "adaptive-franka": 2, ur5: 3 }[b.kind] ?? 4)
      || a.id.length - b.id.length || a.id.localeCompare(b.id) || a.suite.localeCompare(b.suite));
  const sampleKey = sample => sample.source || `${sample.suite}/${sample.kind}/${sample.id}`;
  const design = samples.find(item => item.id === params.get("sample")
    && (!params.get("suite") || item.suite === params.get("suite"))
    && item.kind === (params.get("kind") || "robots")
    && (!params.get("source") || item.source === params.get("source"))) || samples[0];
  const candidates = design?.candidates || [{ id: "final", title: "Final candidate" }];
  const candidate = candidates.some(item => item.id === params.get("candidate"))
    ? params.get("candidate") : "final";
  const sampleOptions = samples.map(item => ({
    id: sampleKey(item), title: `${item.id} · ${item.kind === "franka" ? "Franka" : item.kind === "adaptive-franka" ? "Adaptive Franka" : item.kind === "ur5" ? "UR5" : "Modular"} · ${item.source?.split("/").slice(0, -4).join("/") || item.suite}`,
  }));
  const candidateOptions = candidates.map(item => ({ id: item.id, title: item.title }));
  state.selection = { workspace: entry.id, view: "robots", layout, style, sample: design?.id, suite: suite.id,
    kind: design?.kind, source: design?.source, candidate };
  main.innerHTML = `${heading}<div class="detail-grid robot-grid"><section class="scene-column" aria-label="Robot scene">
    <div class="variant-toolbar">${selectField("layout-select", "Layout", layouts.map(variantOption), layout)}${selectField("style-select", "Style", styles.map(variantOption), style)}${selectField("suite-select", "Task suite", suites.map(item => ({ id: item.id, title: `${item.name} · ${item.difficulty}` })), suite.id)}${selectField("sample-select", "Sample ID", sampleOptions, design ? sampleKey(design) : "")}${design ? selectField("candidate-select", "Scene candidate", candidateOptions, candidate) : ""}</div>
    ${design ? viewerPanel(`${entry.title} robot sample ${design.id}`, "Loading the robot, mounts, and workspace…") + '<div id="annotations"></div>' : '<div class="empty-state"><strong>No samples for this task suite</strong>Choose another suite, layout, or style.</div>'}
    </section>${design ? robotResults(design) + robotDemos(design) : ""}</div>`;

  document.querySelector("#layout-select").addEventListener("change", event => {
    location.hash = routeFor({ ...state.selection, view: "robots", layout: event.target.value });
  });
  document.querySelector("#style-select").addEventListener("change", event => {
    location.hash = routeFor({ ...state.selection, view: "robots", style: event.target.value });
  });
  document.querySelector("#suite-select").addEventListener("change", event => {
    location.hash = routeFor({ ...state.selection, view: "robots", suite: event.target.value, sample: null, kind: null, source: null, candidate: null });
  });
  document.querySelector("#sample-select").disabled = !design;
  document.querySelector("#sample-select").addEventListener("change", event => {
    const sample = samples.find(item => sampleKey(item) === event.target.value);
    location.hash = routeFor({ ...state.selection, view: "robots", sample: sample.id, suite: sample.suite, kind: sample.kind, source: sample.source, candidate: "final" });
  });
  if (design) document.querySelector("#candidate-select").addEventListener("change", event => {
    location.hash = routeFor({ ...state.selection, candidate: event.target.value });
  });
  if (design) bindViewer();
}

/** Resolve hash navigation and cancel any previous scene request. */
function renderRoute() {
  const focusedTask = document.activeElement?.dataset.task;
  const focusedControl = ["layout-select", "style-select", "suite-select", "sample-select", "candidate-select", "workspace-only"].includes(document.activeElement?.id)
    ? document.activeElement.id : null;
  state.controller?.abort();
  state.controller = new AbortController();
  state.scene = null;
  const params = new URLSearchParams(location.hash.slice(1));
  const entry = state.catalogue.workspaces.find(item => item.id === params.get("workspace"));
  const robots = Boolean(entry && params.get("view") === "robots");
  if (state.entry?.id !== entry?.id) state.taskQuery = "";
  updateNavigation(entry, robots);
  try {
    if (params.has("workspace") && !entry) throw new Error("This workspace is no longer in the library.");
    if (robots) renderRobots(entry, params);
    else if (entry) renderWorkspace(entry, params);
    else { state.entry = null; state.selection = null; renderHome(); }
    if (focusedTask) [...document.querySelectorAll(".task-toggle")].find(button => button.dataset.task === focusedTask)?.focus({ preventScroll: true });
    else if (focusedControl) document.getElementById(focusedControl)?.focus({ preventScroll: true });
  } catch (error) {
    main.innerHTML = `<div class="empty-state"><strong>Scene unavailable</strong><p>${escapeHTML(error.message)}</p><br><a class="small-button" href="#">Back to all workspaces</a></div>`;
  }
  if (matchMedia("(max-width: 700px)").matches) setSidebar(false);
}

/** Initialize discovery, accessible navigation controls, and deep links. */
async function initialize() {
  let open = true;
  try { open = localStorage.getItem("catalogue-sidebar") !== "closed"; } catch (_) { /* Default to visible when storage is unavailable. */ }
  setSidebar(!matchMedia("(max-width: 700px)").matches && open);
  document.querySelector("#sidebar-toggle").addEventListener("click", () => setSidebar(document.querySelector("#sidebar-toggle").getAttribute("aria-expanded") !== "true"));
  document.querySelector("#sidebar-scrim").addEventListener("click", () => setSidebar(false));
  matchMedia("(max-width: 700px)").addEventListener("change", () => setSidebar(!matchMedia("(max-width: 700px)").matches && !document.body.classList.contains("sidebar-hidden")));
  document.addEventListener("keydown", event => { if (event.key === "Escape" && document.body.classList.contains("mobile-sidebar-open")) setSidebar(false); });
  document.querySelector("#close-camera").addEventListener("click", () => document.querySelector("#camera-dialog").close());
  document.querySelector("#camera-dialog").addEventListener("click", event => { if (event.target === event.currentTarget) event.currentTarget.close(); });
  try {
    state.catalogue = await api("/api/catalogue");
    renderNavigation();
    addEventListener("hashchange", renderRoute);
    renderRoute();
  } catch (error) {
    main.innerHTML = `<div class="empty-state"><strong>The library could not be opened</strong><p>${escapeHTML(error.message)}</p><br><button class="small-button" id="reload-library">Reload library</button></div>`;
    document.querySelector("#reload-library").addEventListener("click", () => location.reload());
  }
}

initialize();

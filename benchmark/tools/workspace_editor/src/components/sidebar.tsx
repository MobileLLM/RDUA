"use client";

import { useEffect, useMemo, useState } from "react";
import { Box, ChevronRight, Cuboid, Link2, Plus, RotateCw, Search } from "lucide-react";
import { api } from "@/lib/api";
import { deepClone, faceDirection, JOINT_PROFILE_LIMIT_NM, JOINT_PROFILE_SIZES, JOINT_PROFILE_TORQUE_NM, moduleFaceReference, moduleFaceTokens, oppositeFace, robotAssemblyItems, robotTopology, uniqueId } from "@/lib/domain";
import type { AssetSummary, DocumentSummary, JsonObject } from "@/lib/types";
import { useActiveSession, useEditorStore } from "@/store/editor-store";
import { HoverPicker } from "./hover-picker";

function WorkspaceSidebar() {
  const session = useActiveSession();
  const update = useEditorStore((state) => state.updateDocument);
  const select = useEditorStore((state) => state.select);
  const [query, setQuery] = useState("");
  const [assets, setAssets] = useState<AssetSummary[]>([]);
  const [loading, setLoading] = useState(true);
  useEffect(() => {
    let active = true;
    const timer = window.setTimeout(() => {
      setLoading(true);
      api.listAssets(query).then((response) => { if (active) setAssets(response.items); }).catch(() => { if (active) setAssets([]); }).finally(() => { if (active) setLoading(false); });
    }, 180);
    return () => { active = false; window.clearTimeout(timer); };
  }, [query]);
  if (!session) return null;
  const entities = (session.document.entities as JsonObject[] | undefined) ?? [];
  const addBox = () => update("Add box", (document) => {
    const list = document.entities as JsonObject[];
    const id = uniqueId("box", list.map((item) => String(item.id)));
    list.push({ id, type: "box", static: true, size_m: [0.5, 0.5, 0.5], pose: { position_m: [0, 0, 0.25] }, appearance: { color_rgba: [0.42, 0.55, 0.67, 1] } });
    queueMicrotask(() => select({ type: "entity", id }));
  });
  const addAsset = (asset: AssetSummary) => update(`Add ${asset.name}`, (document) => {
    const list = document.entities as JsonObject[];
    const id = uniqueId(asset.category.toLowerCase().replace(/[^a-z0-9]+/g, "_") || `asset_${asset.id}`, list.map((item) => String(item.id)));
    list.push({ id, type: "articulation", asset: { type: "urdf", path: `../../assets/objects/${asset.id}/mobility.urdf` }, pose: { position_m: [0, 0, 0] }, scale: 1, fixed_root: true });
    queueMicrotask(() => select({ type: "entity", id }));
  });
  return (
    <aside className="left-panel">
      <div className="panel-title"><span>Asset library</span><span className="count">{assets.length}</span></div>
      <label className="search-field"><Search size={15} /><input value={query} onChange={(event) => setQuery(event.target.value)} placeholder="Search assets..." aria-label="Search assets" /></label>
      <button className="primary-action" onClick={addBox}><Plus size={15} /> Box primitive</button>
      <div className="asset-list" aria-busy={loading}>
        {loading && <div className="empty-state"><RotateCw className="spin" size={18} /> Indexing local assets…</div>}
        {!loading && assets.map((asset) => (
          <button key={asset.id} className="asset-card" onDoubleClick={() => addAsset(asset)} onClick={() => addAsset(asset)}>
            <span className="asset-thumb"><Cuboid size={25} /></span>
            <span className="asset-copy"><strong>{asset.name}</strong><small>{asset.id} · {asset.meshCount} meshes</small><span className="asset-tags">{asset.articulated && <em>Articulated</em>}{asset.semantics.slice(0, 2).map((tag) => <em key={tag}>{tag}</em>)}</span></span>
            <Plus size={14} />
          </button>
        ))}
        {!loading && assets.length === 0 && <div className="empty-state">No matching assets</div>}
      </div>
      <div className="sidebar-section compact"><div className="panel-title"><span>Scene</span><span className="count">{entities.length}</span></div>{entities.slice(0, 8).map((entity) => <button className="tree-row" key={String(entity.id)} onClick={() => select({ type: "entity", id: String(entity.id) })}><ChevronRight size={13} /><Box size={14} /><span>{String(entity.id)}</span></button>)}</div>
    </aside>
  );
}

function RobotSidebar() {
  const session = useActiveSession();
  const update = useEditorStore((state) => state.updateDocument);
  const selection = useEditorStore((state) => state.selection);
  const robotPreview = useEditorStore((state) => state.robotPreview);
  const select = useEditorStore((state) => state.select);
  const setRobotPreview = useEditorStore((state) => state.setRobotPreview);
  const setRobotHighlight = useEditorStore((state) => state.setRobotHighlight);
  const [attachmentParentId, setAttachmentParentId] = useState("");
  const [attachmentFace, setAttachmentFace] = useState("");
  const [draftType, setDraftType] = useState<"arm" | "joint" | "tool" | null>(null);
  const [armSize, setArmSize] = useState([1, 1, 1]);
    const [cubeSize, setCubeSize] = useState(10);
  const [rotationFace, setRotationFace] = useState("+x");
  const [jointProfile, setJointProfile] = useState("cybergear");
  const [toolProfile, setToolProfile] = useState("parallel_gripper");
  const [toolMountTwistDeg, setToolMountTwistDeg] = useState(0);
  const topology = robotTopology(session?.document ?? {});
  const modules = (topology.modules as JsonObject[] | undefined) ?? [];
  const connections = (topology.connections as JsonObject[] | undefined) ?? [];
  const assembly = robotAssemblyItems(session?.document ?? {});
  const attachmentParent = modules.find((module) => String(module.id) === attachmentParentId);
  const occupiedFaces = new Set(connections.flatMap((connection) => [String(connection.a), String(connection.b)]));
  const availableParentFaces = attachmentParent
    ? moduleFaceTokens(attachmentParent).filter((face) => !occupiedFaces.has(moduleFaceReference(String(attachmentParent.id), face)))
    : [];
  const syncParent = (parentId: string) => {
    const parent = modules.find((module) => String(module.id) === parentId);
    const available = parent ? moduleFaceTokens(parent).filter((face) => !occupiedFaces.has(moduleFaceReference(parentId, face))) : [];
    setAttachmentParentId(parentId);
    setAttachmentFace(available[0] ?? "");
  };
  const draftModule = (): JsonObject | null => {
    if (draftType === "arm") return { id: "preview", type: "arm", size: cubeSize, size_units: armSize.map((value) => Math.max(1, Math.round(value))) };
    if (draftType === "joint") return { id: "preview", type: "joint", profile: jointProfile, rotation_face: rotationFace };
    if (draftType === "tool") return { id: "preview", type: "tool", profile: toolProfile, mount_face: attachmentFace ? oppositeFace(faceDirection(attachmentFace)) : "-x", mount_twist_deg: toolMountTwistDeg };
    return null;
  };
  const childFace = draftModule() ? moduleFaceTokens(draftModule()!).find((face) => faceDirection(face) === oppositeFace(faceDirection(attachmentFace))) : "";
  const canPreview = Boolean(draftType && (draftType !== "tool" && modules.length === 0 || (attachmentParent && attachmentParent.type !== "tool" && attachmentFace && childFace)));
  const previewId = draftType ? uniqueId(draftType, modules.map((module) => String(module.id))) : "";
  useEffect(() => {
    if (!session || !draftType || !canPreview) { setRobotPreview(null); return; }
    const document = deepClone(session.document);
    const previewTopology = robotTopology(document);
    const previewModules = previewTopology.modules as JsonObject[];
    const previewConnections = previewTopology.connections as JsonObject[];
    const previewModule = draftModule();
    if (!previewModule) return;
    previewModule.id = previewId;
    if (previewModules.length > 0) previewConnections.push({ a: moduleFaceReference(attachmentParentId, attachmentFace), b: moduleFaceReference(previewId, childFace ?? "") });
    previewModules.push(previewModule);
    setRobotPreview({ document, translucentModuleIds: [previewId] });
  }, [armSize, cubeSize, attachmentFace, attachmentParentId, canPreview, childFace, draftType, toolProfile, toolMountTwistDeg, rotationFace, jointProfile, previewId, session?.document, setRobotPreview]);
  const addModule = () => draftType && update(`Add ${draftType}`, (document) => {
    const documentTopology = robotTopology(document);
    const list = (documentTopology.modules as JsonObject[] | undefined) ?? (documentTopology.modules = [] as JsonObject[]);
    const connections = (documentTopology.connections as JsonObject[] | undefined) ?? (documentTopology.connections = [] as JsonObject[]);
    const id = uniqueId(draftType, list.map((item) => String(item.id)));
    const next = draftModule();
    if (!next) return;
    next.id = id;
    if (list.length > 0) {
      const parent = list.find((item) => String(item.id) === attachmentParentId);
      if (!parent || parent.type === "tool" || !attachmentFace) return;
      const childFace = moduleFaceTokens(next).find((face) => faceDirection(face) === oppositeFace(faceDirection(attachmentFace)));
      if (!childFace) return;
      connections.push({ a: moduleFaceReference(String(parent.id), attachmentFace), b: moduleFaceReference(id, childFace) });
    }
    list.push(next);
    queueMicrotask(() => select({ type: "module", id }));
  });
  if (!session) return null;
  return (
    <aside className="left-panel">
      <div className="panel-title"><span>Module palette</span></div>
      {draftType && <div className="attachment-picker preview-config">
        <strong>Configure {draftType === "joint" ? "revolute joint" : draftType === "tool" ? "tool" : "arm"}</strong>
        {modules.length > 0 && <>
        <HoverPicker label="Existing module" value={attachmentParentId} placeholder="Choose module…" options={modules.filter((module) => module.type !== "tool").map((module) => ({ value: String(module.id), label: `${String(module.id)} · ${String(module.type)}` }))} onChange={syncParent} onHover={(moduleId) => setRobotHighlight(moduleId ? { moduleId } : null)} />
        <HoverPicker label="Open face" disabled={!attachmentParentId || availableParentFaces.length === 0} value={attachmentFace} placeholder={availableParentFaces.length ? "Choose face…" : "No open faces"} options={availableParentFaces.map((face) => ({ value: face, label: face }))} onChange={setAttachmentFace} onHover={(face) => setRobotHighlight(face && attachmentParentId ? { moduleId: attachmentParentId, face } : null)} />
        <small>Uses the opposing module port: <code>{childFace || "—"}</code></small></>}
        {draftType === "joint" ? <><label className="field-stack"><span>Profile</span><select value={jointProfile} onChange={(event) => setJointProfile(event.target.value)}>{Object.keys(JOINT_PROFILE_SIZES).map((profile) => <option key={profile} value={profile}>{profile} · {JOINT_PROFILE_TORQUE_NM[profile]} N·m rated</option>)}</select></label><small>{JOINT_PROFILE_SIZES[jointProfile]?.join(" × ")} units · 1 cm · {JOINT_PROFILE_LIMIT_NM[jointProfile]} N·m simulation limit</small><label className="field-stack"><span>Rotating output face</span><select value={rotationFace} onChange={(event) => setRotationFace(event.target.value)}>{["+x", "-x", "+y", "-y", "+z", "-z"].map((face) => <option key={face}>{face}</option>)}</select></label></> : draftType === "tool" ? <><label className="field-stack"><span>Profile</span><select value={toolProfile} onChange={(event) => setToolProfile(event.target.value)}><option value="parallel_gripper">Parallel gripper · Piper</option><option value="polish_pad">Polishing pad · 100 mm</option></select></label><label className="field-stack"><span>Mount twist · °</span><input type="number" step="15" value={toolMountTwistDeg} onChange={(event) => setToolMountTwistDeg(Number.isFinite(Number(event.target.value)) ? Number(event.target.value) : 0)} /></label><small>The mount face is chosen automatically from the selected parent face.</small></> : <><label className="field-stack"><span>Cube size · cm</span><input type="number" min={0.1} step={0.1} value={cubeSize} onChange={(event) => setCubeSize(Math.max(0.1, Number(event.target.value)))} /></label><fieldset className="vector-field"><legend>Cube counts</legend><div>{["X", "Y", "Z"].map((axis, index) => <label className="number-field" key={axis}><span>{axis}</span><input type="number" min={1} step={1} value={armSize[index]} onChange={(event) => setArmSize((current) => current.map((value, itemIndex) => itemIndex === index ? Math.max(1, Math.round(Number(event.target.value))) : value))} /></label>)}</div></fieldset></>}
        <div className="preview-actions"><button className="primary-action" disabled={!canPreview} onClick={() => { addModule(); setDraftType(null); }}><Plus size={14} /> Add module</button><button className="secondary-action" onClick={() => setDraftType(null)}>Cancel</button></div>
        <small className="preview-help">{canPreview ? "Translucent preview is shown in the canvas. Add module commits it." : "Choose an open connection face to preview this module."}</small>
      </div>}
      <button className={`module-card ${draftType === "joint" ? "configuring" : ""}`} onClick={() => setDraftType("joint")}><span className="module-visual joint"><span /><i /><span /></span><span><strong>Revolute joint</strong><small>Set rotating face and connection</small></span><Plus size={15} /></button>
      <button className={`module-card ${draftType === "arm" ? "configuring" : ""}`} onClick={() => setDraftType("arm")}><span className="module-visual arm"><span /><span /><span /></span><span><strong>Arm</strong><small>Set size and connection before adding</small></span><Plus size={15} /></button>
      <button className={`module-card ${draftType === "tool" ? "configuring" : ""}`} onClick={() => setDraftType("tool")}><span className="module-visual tool"><span /></span><span><strong>Tool</strong><small>Parallel gripper or 100 mm polishing pad</small></span><Plus size={15} /></button>
      <div className="sidebar-section"><div className="panel-title"><span>Assembly tree</span><span className="count">{modules.length}</span></div>{assembly.map((item) => <button key={item.id} disabled={Boolean(robotPreview)} title={robotPreview ? "Finish or cancel the active preview before selecting another module" : undefined} className={`tree-row depth-${Math.min(item.depth, 3)} ${selection?.type === "module" && selection.id === item.id ? "selected" : ""}`} onClick={() => select({ type: "module", id: item.id })}><ChevronRight size={13} /><span className={`module-dot ${item.module.type}`} /><span>{item.id}</span><small>{String(item.module.type)}</small></button>)}{assembly.length === 0 && <div className="empty-state">Add an arm or joint to create the root.</div>}</div>
    </aside>
  );
}

/** Render task-level joint-pose overrides beside the task's document selection. */
function TaskJointPoseControls({ robot }: { robot: JsonObject | null }) {
  const session = useActiveSession();
  const update = useEditorStore((state) => state.updateDocument);
  if (!session || !robot) return null;
  const robotId = Object.keys((session.document.robots as JsonObject | undefined) ?? {})[0];
  const choice = robotId ? (session.document.robots as JsonObject)[robotId] as JsonObject : null;
  const joints = ((robotTopology(robot).modules as JsonObject[] | undefined) ?? []).filter((module) => module.type === "joint").map((module) => String(module.id));
  const defaults = (robot.initial_pose_rad as JsonObject | undefined) ?? {};
  const overrides = (choice?.initial_pose_rad as JsonObject | undefined) ?? {};
  if (!choice || joints.length === 0) return null;
  const clearOverrides = () => update("Clear task joint pose overrides", (document) => {
    const selected = (document.robots as JsonObject)[robotId] as JsonObject;
    delete selected.initial_pose_rad;
  });
  const setJointPose = (jointId: string, value: number) => update("Override task joint pose", (document) => {
    const selected = (document.robots as JsonObject)[robotId] as JsonObject;
    const pose = (selected.initial_pose_rad as JsonObject | undefined) ?? (selected.initial_pose_rad = {});
    pose[jointId] = value;
  });
  const resetJointPose = (jointId: string) => update("Reset task joint pose override", (document) => {
    const selected = (document.robots as JsonObject)[robotId] as JsonObject;
    const pose = selected.initial_pose_rad as JsonObject | undefined;
    if (pose) delete pose[jointId];
  });
  const hasOverrides = Object.keys(overrides).length > 0;
  return <div className="sidebar-section task-joint-poses"><div className="panel-title"><span>Initial joint pose</span></div><button className="joint-pose-reset-all" disabled={!hasOverrides} onClick={clearOverrides}>Clear task overrides</button>{joints.map((jointId) => {
    const raw = Number(overrides[jointId] ?? defaults[jointId] ?? 0);
    const value = Number.isFinite(raw) ? Math.max(-Math.PI, Math.min(Math.PI, raw)) : 0;
    const overridden = Object.prototype.hasOwnProperty.call(overrides, jointId);
    return <div className="joint-pose-row" key={jointId}><div><code>{jointId}</code><output>{value.toFixed(2)} rad</output></div><input className="range" type="range" min={-Math.PI} max={Math.PI} step={0.01} value={value} aria-label={`${jointId} task initial pose (radians)`} onChange={(event) => setJointPose(jointId, Number(event.target.value))} /><button className="joint-pose-reset" disabled={!overridden} onClick={() => resetJointPose(jointId)}>Reset</button></div>;
  })}</div>;
}

function TaskSidebar({ documents, onReferenceChange, robot }: { documents: Record<string, DocumentSummary[]>; onReferenceChange: () => void; robot: JsonObject | null }) {
  const session = useActiveSession();
  const update = useEditorStore((state) => state.updateDocument);
  if (!session) return null;
  const task = session.document;
  const robotId = Object.keys((task.robots as JsonObject | undefined) ?? {})[0] ?? "";
  const configure = (workspace: string, robot: string) => update("Configure task documents", (document) => {
    document.workspace = workspace;
    if (!robot) {
      document.robots = {};
      queueMicrotask(onReferenceChange);
      return;
    }
    const existing = (document.robots as JsonObject | undefined)?.[robot] as JsonObject | undefined;
    document.robots = { [robot]: existing ?? { root_mount: "default", mounts: { default: { robot_mount: { entity: "", surface: "" }, mount_region: { entity: "", surface: "+z", position_uv_m: [0, 0] } } } } };
    queueMicrotask(onReferenceChange);
  });
  return (
    <aside className="left-panel">
      <div className="panel-title"><span>Task configuration</span></div>
      <label className="field-stack"><span>Task ID</span><input value={String(task.id ?? "")} onChange={(event) => update("Rename task", (document) => { document.id = event.target.value; })} /></label>
      <label className="field-stack"><span>Workspace</span><select value={String(task.workspace ?? "")} onChange={(event) => configure(event.target.value, robotId)}><option value="">Choose workspace…</option>{documents.workspace_layout.map((item) => <option key={item.id}>{item.id}</option>)}</select></label>
      <label className="field-stack"><span>Robot</span><select value={robotId} onChange={(event) => configure(String(task.workspace ?? ""), event.target.value)}><option value="">Choose robot…</option>{documents.robot.map((item) => <option key={item.id}>{item.id}</option>)}</select></label>
      <div className="task-flow"><div className={task.workspace ? "done" : ""}><span>1</span><p><strong>Workspace</strong><small>{String(task.workspace || "Not selected")}</small></p></div><i /><div className={robotId ? "done" : ""}><span>2</span><p><strong>Robot</strong><small>{robotId || "Not selected"}</small></p></div><i /><div><span>3</span><p><strong>Mount</strong><small>Choose task-owned surfaces</small></p></div></div>
      <TaskJointPoseControls robot={robot} />
    </aside>
  );
}

/** Offer physical fixture slots for the reusable layout schema. */
function LayoutSidebar({ styles, selectedStyleId, onStyleChange, workspaceStyle, onStyleUpdate }: { styles: DocumentSummary[]; selectedStyleId: string; onStyleChange: (id: string) => void; workspaceStyle: JsonObject | null; onStyleUpdate: (label: string, mutator: (draft: JsonObject) => void) => void }) {
  const session = useActiveSession();
  const update = useEditorStore((state) => state.updateDocument);
  const select = useEditorStore((state) => state.select);
  if (!session) return <aside className="left-panel"><div className="empty-state">Select or create a layout to edit its fixtures.</div></aside>;
  const count = ((session.document.fixtures as JsonObject[] | undefined) ?? []).length;
  const compatibleStyles = styles.filter((style) => style.id.split(".", 1)[0] === String(session.document.workspace_type ?? ""));
  const lighting = (workspaceStyle?.lighting as JsonObject | undefined) ?? {};
  const ambient = (lighting.ambient as number[] | undefined) ?? [0.25, 0.25, 0.25];
  const directional = ((lighting.directional as JsonObject[] | undefined) ?? [])[0] ?? {};
  const cameras = (session.document.cameras as JsonObject[] | undefined) ?? [];
  const setAmbient = (index: number, value: number) => onStyleUpdate("Set ambient lighting", (style) => {
    const nextLighting = (style.lighting as JsonObject | undefined) ?? (style.lighting = {});
    const nextAmbient = [...((nextLighting.ambient as number[] | undefined) ?? [0.25, 0.25, 0.25])];
    nextAmbient[index] = value;
    nextLighting.ambient = nextAmbient;
  });
  const setDirectional = (field: "direction" | "color", index: number, value: number) => onStyleUpdate(`Set directional light ${field}`, (style) => {
    const nextLighting = (style.lighting as JsonObject | undefined) ?? (style.lighting = {});
    const lights = (nextLighting.directional as JsonObject[] | undefined) ?? (nextLighting.directional = [{ direction: [0.5, -0.5, -1], color: [1, 1, 1], shadow: true }]);
    const light = lights[0];
    const values = [...((light[field] as number[] | undefined) ?? (field === "direction" ? [0.5, -0.5, -1] : [1, 1, 1]))];
    values[index] = value;
    light[field] = values;
  });
  return <aside className="left-panel">
    <div className="panel-title"><span>Workspace</span><span className="count">{count}</span></div>
    <label className="field-stack"><span>Description</span><input value={String(session.document.description ?? "")} onChange={(event) => update("Describe workspace", (document) => { document.description = event.target.value; })} /></label>
    <label className="field-stack"><span>Workspace type</span><input value={String(session.document.workspace_type ?? "")} onChange={(event) => update("Set workspace type", (document) => { document.workspace_type = event.target.value; })} /></label>
    <label className="field-stack"><span>Visual style</span><select value={selectedStyleId} onChange={(event) => onStyleChange(event.target.value)}><option value="">No compatible style</option>{compatibleStyles.map((style) => <option key={style.id} value={style.id}>{style.id}</option>)}</select></label>
    <div className="sidebar-section"><div className="panel-title"><span>Lighting</span></div><fieldset className="vector-field"><legend>Ambient RGB</legend><div>{ambient.map((value, index) => <label className="number-field" key={index}><span>{"RGB"[index]}</span><input type="number" step="0.01" value={value} onChange={(event) => setAmbient(index, Number(event.target.value))} /></label>)}</div></fieldset><fieldset className="vector-field"><legend>Directional vector</legend><div>{((directional.direction as number[] | undefined) ?? [0.5, -0.5, -1]).map((value, index) => <label className="number-field" key={index}><span>{"XYZ"[index]}</span><input type="number" step="0.01" value={value} onChange={(event) => setDirectional("direction", index, Number(event.target.value))} /></label>)}</div></fieldset><fieldset className="vector-field"><legend>Directional RGB</legend><div>{((directional.color as number[] | undefined) ?? [1, 1, 1]).map((value, index) => <label className="number-field" key={index}><span>{"RGB"[index]}</span><input type="number" step="0.01" value={value} onChange={(event) => setDirectional("color", index, Number(event.target.value))} /></label>)}</div></fieldset></div>
    <div className="sidebar-section"><div className="panel-title"><span>Camera</span></div><label className="field-stack"><span>Active camera</span><select value={String(session.document.main_camera_id ?? "")} onChange={(event) => update("Choose active camera", (document) => { document.main_camera_id = event.target.value; })}><option value="">None</option>{cameras.map((camera) => <option key={String(camera.id)} value={String(camera.id)}>{String(camera.id)}</option>)}</select></label>{cameras.map((camera) => <button className="tree-row" key={String(camera.id)} onClick={() => select({ type: "entity", id: String(camera.id) })}><ChevronRight size={13} /><span>{String(camera.id)}</span><small>camera</small></button>)}</div>
  </aside>;
}

/** Offer semantic visual styles without mixing them into the physical layout. */
function StyleSidebar() {
  const session = useActiveSession();
  const update = useEditorStore((state) => state.updateDocument);
  if (!session) return <aside className="left-panel"><div className="empty-state">Select or create a style to edit its palette.</div></aside>;
  const addStyle = () => update("Add style key", (document) => {
    const styles = (document.styles as JsonObject | undefined) ?? (document.styles = {});
    const id = uniqueId("material", Object.keys(styles));
    styles[id] = { color_rgba: [0.45, 0.53, 0.63, 1] };
  });
  return <aside className="left-panel"><div className="panel-title"><span>Style palette</span><span className="count">{Object.keys((session.document.styles as JsonObject | undefined) ?? {}).length}</span></div><button className="primary-action" onClick={addStyle}><Plus size={15} /> Color style</button><small>Layouts refer to these entries through <code>style_key</code>.</small></aside>;
}

/** Configure the current v2.1 task manifest and its single robot instance. */
function CurrentTaskSidebar({ documents }: { documents: Record<DocumentSummary["kind"], DocumentSummary[]> }) {
  const session = useActiveSession();
  const update = useEditorStore((state) => state.updateDocument);
  if (!session) return <aside className="left-panel"><div className="empty-state">Select or create a task to configure it.</div></aside>;
  const instance = Object.entries((session.document.robot as JsonObject | undefined) ?? {})[0];
  const instanceId = instance?.[0] ?? "";
  const robotId = String((instance?.[1] as JsonObject | undefined)?.id ?? "");
  const workspaceTypes = [...new Set(documents.workspace_layout.map((item) => item.id.split(".", 1)[0]))];
  const setRobot = (id: string) => update("Choose task robot", (document) => {
    document.robot = id ? { robot_1: { id, mounts: { primary: { role: "primary", robot_face: "", mount: "" } } } } : {};
  });
  return <aside className="left-panel"><div className="panel-title"><span>Task configuration</span></div><label className="field-stack"><span>Task ID</span><input value={String(session.document.id ?? "")} onChange={(event) => update("Rename task", (document) => { document.id = event.target.value; })} /></label><label className="field-stack"><span>Workspace type</span><select value={String(session.document.workspace_type ?? "")} onChange={(event) => update("Choose workspace type", (document) => { document.workspace_type = event.target.value; })}><option value="">Choose workspace type…</option>{workspaceTypes.map((type) => <option key={type}>{type}</option>)}</select></label><label className="field-stack"><span>Robot</span><select value={robotId} onChange={(event) => setRobot(event.target.value)}><option value="">Choose robot…</option>{documents.robot.map((item) => <option key={item.id}>{item.id}</option>)}</select></label>{instanceId && <small>Instance <code>{instanceId}</code> uses workspace mount frames.</small>}</aside>;
}

export function Sidebar({ documents, workspaceStyle, selectedStyleId, onStyleChange, onStyleUpdate }: { documents: Record<DocumentSummary["kind"], DocumentSummary[]>; workspaceLayout: JsonObject | null; workspaceStyle: JsonObject | null; selectedStyleId: string; onStyleChange: (id: string) => void; onStyleUpdate: (label: string, mutator: (draft: JsonObject) => void) => void; taskRobot: JsonObject | null }) {
  const kind = useEditorStore((state) => state.activeKind);
  if (kind === "workspace_layout") return <LayoutSidebar styles={documents.workspace_style ?? []} selectedStyleId={selectedStyleId} onStyleChange={onStyleChange} workspaceStyle={workspaceStyle} onStyleUpdate={onStyleUpdate} />;
  if (kind === "workspace_style") return <StyleSidebar />;
  if (kind === "robot") return <RobotSidebar />;
  return <CurrentTaskSidebar documents={documents} />;
}

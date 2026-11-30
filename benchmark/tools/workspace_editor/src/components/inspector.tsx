"use client";

import { useEffect, useMemo, useState } from "react";
import { Box, Check, ChevronDown, ChevronRight, Copy, Eye, EyeOff, Link2, LockKeyhole, Plus, Trash2, X } from "lucide-react";
import { deepClone, faceDirection, JOINT_PROFILE_SIZES, JOINT_PROFILE_TORQUE_NM, moduleFaceReference, moduleFaceTokens, oppositeFace, remapJointConnectionEndpoints, remapResizedArmConnections, renameRobotModule, robotIncomingConnection, robotSubtreeIds, robotTopology, rootModuleId, stableEqual, uniqueId } from "@/lib/domain";
import type { JsonObject, JsonValue } from "@/lib/types";
import { useActiveSession, useEditorStore } from "@/store/editor-store";
import { CameraPreview } from "./scene-canvas";

const JOINT_POSE_LIMIT_RAD = Math.PI;
const JOINT_POSE_STEP_RAD = 0.01;

function NumberField({ label, value, onChange, step = 0.01, min, max, disabled = false }: { label: string; value: number; onChange: (value: number) => void; step?: number; min?: number; max?: number; disabled?: boolean }) {
  return <label className="number-field"><span>{label}</span><input type="number" value={Number.isFinite(value) ? value : 0} step={step} min={min} max={max} disabled={disabled} onChange={(event) => onChange(Number(event.target.value))} /></label>;
}

/** Render a full-width scalar number input with its label above the editable value. */
function ScalarNumberField({ label, value, onChange, step = 0.01, min, max, disabled = false }: { label: string; value: number; onChange: (value: number) => void; step?: number; min?: number; max?: number; disabled?: boolean }) {
  return <label className="field-stack scalar-number-field"><span>{label}</span><input type="number" value={Number.isFinite(value) ? value : 0} step={step} min={min} max={max} disabled={disabled} onChange={(event) => onChange(Number(event.target.value))} /></label>;
}

function VectorFields({ label, values, labels, onChange, step = 0.01, min }: { label: string; values: number[]; labels: string[]; onChange: (values: number[]) => void; step?: number; min?: number }) {
  return <fieldset className="vector-field"><legend>{label}</legend><div>{labels.map((axis, index) => <NumberField key={axis} label={axis} value={values[index] ?? 0} step={step} min={min} onChange={(value) => { const next = [...values]; next[index] = value; onChange(next); }} />)}</div></fieldset>;
}

/** Render the radian-valued initial-pose controls for all revolute joints. */
function JointPoseFields({ jointIds, values, onChange, onReset, overriddenValues }: { jointIds: string[]; values: JsonObject; onChange: (jointId: string, value: number) => void; onReset?: (jointId: string) => void; overriddenValues?: JsonObject }) {
  if (jointIds.length === 0) return <small className="joint-pose-empty">Add a revolute joint to set its initial pose.</small>;
  const hasNonZeroPose = jointIds.some((jointId) => Number(values[jointId] ?? 0) !== 0);
  const overriddenJointIds = jointIds.filter((jointId) => Object.prototype.hasOwnProperty.call(overriddenValues ?? values, jointId));
  const resetAll = onReset ? () => overriddenJointIds.forEach(onReset) : () => jointIds.forEach((jointId) => onChange(jointId, 0));
  const canResetAll = onReset ? overriddenJointIds.length > 0 : hasNonZeroPose;
  return <div className="joint-pose-list"><div className="joint-pose-actions"><button className="joint-pose-reset-all" disabled={!canResetAll} onClick={resetAll}>{onReset ? "Clear task overrides" : "Reset all to 0 rad"}</button></div>{jointIds.map((jointId) => {
    const rawValue = Number(values[jointId] ?? 0);
    const value = Number.isFinite(rawValue) ? Math.max(-JOINT_POSE_LIMIT_RAD, Math.min(JOINT_POSE_LIMIT_RAD, rawValue)) : 0;
    const overridden = Object.prototype.hasOwnProperty.call(overriddenValues ?? values, jointId);
    return <div className="joint-pose-row" key={jointId}><div><code>{jointId}</code><output>{value.toFixed(2)} rad</output></div><input className="range" type="range" min={-JOINT_POSE_LIMIT_RAD} max={JOINT_POSE_LIMIT_RAD} step={JOINT_POSE_STEP_RAD} value={value} aria-label={`${jointId} initial pose (radians)`} onChange={(event) => onChange(jointId, Number(event.target.value))} />{onReset && <button className="joint-pose-reset" disabled={!overridden} onClick={() => onReset(jointId)}>Reset</button>}</div>;
  })}</div>;
}

function ConfirmDelete({ label, onDelete }: { label: string; onDelete: () => void }) {
  const [confirming, setConfirming] = useState(false);
  useEffect(() => { if (!confirming) return; const timer = setTimeout(() => setConfirming(false), 5000); return () => clearTimeout(timer); }, [confirming]);
  return confirming ? <div className="confirm-row"><span>Remove {label}?</span><button onClick={onDelete}>Remove</button><button onClick={() => setConfirming(false)}>Cancel</button></div> : <button className="danger-button" onClick={() => setConfirming(true)}><Trash2 size={14} /> Remove</button>;
}

/** Extract the module-local face token from a persisted module endpoint reference. */
function localFaceToken(reference: string): string {
  return reference.split(":").slice(1).join(":");
}

/** Return whether a face is unused by every connection other than the edited incoming edge. */
function connectionFaceIsAvailable(connections: JsonObject[], ignored: JsonObject, moduleId: string, face: string): boolean {
  const endpoint = moduleFaceReference(moduleId, face);
  return connections.every((connection) => connection === ignored || (connection.a !== endpoint && connection.b !== endpoint));
}

function WorkspaceInspector() {
  const session = useActiveSession()!;
  const selection = useEditorStore((state) => state.selection);
  const select = useEditorStore((state) => state.select);
  const update = useEditorStore((state) => state.updateDocument);
  const entities = (session.document.entities as JsonObject[] | undefined) ?? [];
  const entity = selection?.type === "entity" ? entities.find((item) => item.id === selection.id) : null;
  const duplicate = () => entity && update("Duplicate entity", (document) => {
    const list = document.entities as JsonObject[];
    const id = uniqueId(`${entity.id}_copy`, list.map((item) => String(item.id)));
    const copy = structuredClone(entity); copy.id = id;
    const pose = (copy.pose as JsonObject | undefined) ?? {}; const position = ((pose.position_m as number[] | undefined) ?? [0, 0, 0]).map(Number); position[0] += 0.1; position[1] += 0.1; copy.pose = { ...pose, position_m: position };
    list.push(copy); queueMicrotask(() => select({ type: "entity", id }));
  });
  return (
    <>
      <InspectorTree items={entities.map((item) => ({ id: String(item.id), type: "entity" as const, icon: <Box size={13} /> }))} />
      {entity && <div className="inspector-fields"><Section title="Selected entity"><label className="field-stack"><span>ID</span><input value={String(entity.id)} onChange={(event) => update("Rename entity", (document) => { const target = (document.entities as JsonObject[]).find((item) => item.id === entity.id)!; target.id = event.target.value; })} /></label><div className="type-chip">{String(entity.type)}</div></Section>
        <Section title="Transform"><VectorFields label="Position · m" labels={["X", "Y", "Z"]} values={(((entity.pose as JsonObject | undefined)?.position_m as number[] | undefined) ?? [0, 0, 0])} onChange={(values) => update("Move entity", (document) => { const target = (document.entities as JsonObject[]).find((item) => item.id === entity.id)!; target.pose = { ...((target.pose as JsonObject | undefined) ?? {}), position_m: values }; })} />{entity.type === "box" && <VectorFields label="Size · m" labels={["X", "Y", "Z"]} min={0.01} values={(entity.size_m as number[]) ?? [1, 1, 1]} onChange={(values) => update("Resize box", (document) => { (document.entities as JsonObject[]).find((item) => item.id === entity.id)!.size_m = values; })} />}{entity.type === "articulation" && <NumberField label="Uniform scale" min={0.01} value={Number(entity.scale ?? 1)} onChange={(value) => update("Scale articulation", (document) => { (document.entities as JsonObject[]).find((item) => item.id === entity.id)!.scale = value; })} />}</Section>
        <Section title="Properties"><label className="check-field"><input type="checkbox" checked={Boolean(entity.type === "box" ? entity.static ?? true : entity.fixed_root ?? true)} onChange={(event) => update("Set fixed state", (document) => { const target = (document.entities as JsonObject[]).find((item) => item.id === entity.id)!; target[entity.type === "box" ? "static" : "fixed_root"] = event.target.checked; })} /><span>{entity.type === "box" ? "Static body" : "Fixed root"}</span></label></Section>
        <div className="action-row"><button onClick={duplicate}><Copy size={14} /> Duplicate</button></div><ConfirmDelete label={String(entity.id)} onDelete={() => update("Remove entity", (document) => { document.entities = (document.entities as JsonObject[]).filter((item) => item.id !== entity.id); queueMicrotask(() => select(null)); })} /></div>}
      {!entity && <EmptyInspector text="Select a workspace entity in the scene." />}
    </>
  );
}

function RobotInspector() {
  const session = useActiveSession()!;
  const selection = useEditorStore((state) => state.selection);
  const select = useEditorStore((state) => state.select);
  const update = useEditorStore((state) => state.updateDocument);
  const topology = robotTopology(session.document);
  const modules = (topology.modules as JsonObject[] | undefined) ?? [];
  const connections = (topology.connections as JsonObject[] | undefined) ?? [];
  const jointIds = modules.filter((item) => item.type === "joint").map((item) => String(item.id));
  const initialPose = (session.document.initial_pose_rad as JsonObject | undefined) ?? {};
  const module = selection?.type === "module" ? modules.find((item) => item.id === selection.id) : null;
  const incomingConnection = module ? robotIncomingConnection(session.document, String(module.id)) : null;
  const subtree = module ? robotSubtreeIds(session.document, String(module.id)) : new Set<string>();
  const currentParentId = incomingConnection ? String(incomingConnection.a).split(":", 1)[0] : "";
  const currentParent = modules.find((item) => String(item.id) === currentParentId);
  const parentFace = incomingConnection ? localFaceToken(String(incomingConnection.a)) : "";
  const childFace = incomingConnection ? localFaceToken(String(incomingConnection.b)) : "";
  const eligibleParents = modules.filter((item) => item.type !== "tool" && !subtree.has(String(item.id)));
  const availableParentFaces = currentParent && incomingConnection
    ? moduleFaceTokens(currentParent).filter((face) => connectionFaceIsAvailable(connections, incomingConnection, currentParentId, face))
    : [];
  const availableChildFaces = module && incomingConnection
    ? moduleFaceTokens(module).filter((face) => faceDirection(face) === oppositeFace(faceDirection(parentFace)) && connectionFaceIsAvailable(connections, incomingConnection, String(module.id), face))
    : [];
  const removeSubtree = () => module && update("Remove module subtree", (document) => {
    const documentTopology = robotTopology(document);
    const connections = (documentTopology.connections as JsonObject[] | undefined) ?? [];
    const removed = new Set([String(module.id)]);
    let changed = true;
    while (changed) { changed = false; connections.forEach((item) => { const parent = String(item.a).split(":", 1)[0]; const child = String(item.b).split(":", 1)[0]; if (removed.has(parent) && !removed.has(child)) { removed.add(child); changed = true; } }); }
    documentTopology.modules = ((documentTopology.modules as JsonObject[] | undefined) ?? []).filter((item) => !removed.has(String(item.id)));
    documentTopology.connections = connections.filter((item) => !removed.has(String(item.a).split(":", 1)[0]) && !removed.has(String(item.b).split(":", 1)[0]));
    const initial = document.initial_pose_rad as JsonObject | undefined;
    if (initial) removed.forEach((moduleId) => delete initial[moduleId]);
    queueMicrotask(() => select(null));
  });
  return (
    <>
      <Section title="Physical scale"><div className="locked-field"><span>Cell size</span><strong>0.1 m</strong><LockKeyhole size={13} /></div></Section>
      <Section title="Default initial joint pose"><JointPoseFields jointIds={jointIds} values={initialPose} onChange={(jointId, value) => update("Set default joint pose", (document) => { const pose = (document.initial_pose_rad as JsonObject | undefined) ?? (document.initial_pose_rad = {}); pose[jointId] = value; })} /></Section>
      {module && <div className="inspector-fields"><Section title="Selected module"><label className="field-stack"><span>ID</span><input value={String(module.id)} onChange={(event) => update("Rename module", (document) => { const documentTopology = robotTopology(document); const old = String(module.id); const next = event.target.value; (documentTopology.modules as JsonObject[]).find((item) => item.id === old)!.id = next; ((documentTopology.connections as JsonObject[] | undefined) ?? []).forEach((item) => { item.a = String(item.a).replace(`${old}:`, `${next}:`); item.b = String(item.b).replace(`${old}:`, `${next}:`); }); const pose = document.initial_pose_rad as JsonObject | undefined; if (pose && old in pose) { pose[next] = pose[old]; delete pose[old]; } })} /></label><div className="type-chip">{String(module.type)}</div></Section>
        {incomingConnection ? <Section title="Connection"><div className="connection-note"><Link2 size={14} /><span>Editing this attachment moves <strong>{String(module.id)}</strong> and its {subtree.size - 1} descendant{subtree.size === 2 ? "" : "s"} together.</span></div><label className="field-stack"><span>Parent module</span><select value={currentParentId} onChange={(event) => update("Reparent module subtree", (document) => { const documentTopology = robotTopology(document); const documentModules = (documentTopology.modules as JsonObject[] | undefined) ?? []; const documentConnections = (documentTopology.connections as JsonObject[] | undefined) ?? []; const target = documentConnections.find((connection) => String(connection.b).split(":", 1)[0] === String(module.id)); const parent = documentModules.find((item) => String(item.id) === event.target.value); if (!target || !parent) return; const openParentFaces = moduleFaceTokens(parent).filter((face) => connectionFaceIsAvailable(documentConnections, target, String(parent.id), face)); const openChildFaces = moduleFaceTokens(documentModules.find((item) => String(item.id) === String(module.id))!).filter((face) => connectionFaceIsAvailable(documentConnections, target, String(module.id), face)); const nextParentFace = openParentFaces.find((face) => openChildFaces.some((child) => faceDirection(child) === oppositeFace(faceDirection(face)))); const nextChildFace = nextParentFace ? openChildFaces.find((face) => faceDirection(face) === oppositeFace(faceDirection(nextParentFace))) : undefined; if (!nextParentFace || !nextChildFace) return; target.a = moduleFaceReference(String(parent.id), nextParentFace); target.b = moduleFaceReference(String(module.id), nextChildFace); })}>{eligibleParents.map((item) => <option key={String(item.id)} value={String(item.id)}>{String(item.id)} · {String(item.type)}</option>)}</select></label><label className="field-stack"><span>Parent face</span><select value={parentFace} onChange={(event) => update("Change parent connection face", (document) => { const documentTopology = robotTopology(document); const documentConnections = (documentTopology.connections as JsonObject[] | undefined) ?? []; const target = documentConnections.find((connection) => String(connection.b).split(":", 1)[0] === String(module.id)); if (!target) return; const openChildFaces = moduleFaceTokens((documentTopology.modules as JsonObject[]).find((item) => String(item.id) === String(module.id))!).filter((face) => connectionFaceIsAvailable(documentConnections, target, String(module.id), face)); const nextChildFace = openChildFaces.find((face) => faceDirection(face) === oppositeFace(faceDirection(event.target.value))); if (!nextChildFace) return; target.a = moduleFaceReference(currentParentId, event.target.value); target.b = moduleFaceReference(String(module.id), nextChildFace); })}>{availableParentFaces.map((face) => <option key={face} value={face}>{face}</option>)}</select></label><label className="field-stack"><span>Module port</span><select value={childFace} onChange={(event) => update("Change module connection port", (document) => { const target = (robotTopology(document).connections as JsonObject[]).find((connection) => String(connection.b).split(":", 1)[0] === String(module.id)); if (target) target.b = moduleFaceReference(String(module.id), event.target.value); })}>{availableChildFaces.map((face) => <option key={face} value={face}>{face}</option>)}</select></label><div className="connection-tokens"><code>{String(incomingConnection.a)}</code><span>→</span><code>{String(incomingConnection.b)}</code></div></Section> : <Section title="Assembly root"><div className="connection-note"><Link2 size={14} /><span>This is the root module. It has no parent connection; edit a child attachment to reposition that branch.</span></div></Section>}
        {module.type === "arm" && <Section title="Arm geometry"><label className="field-stack"><span>Cube size · cm</span><input type="number" value={10} disabled /></label><VectorFields label="Cube counts" labels={["X", "Y", "Z"]} values={module.size_units as number[]} step={1} min={1} onChange={(values) => update("Resize arm", (document) => { const documentTopology = robotTopology(document); (documentTopology.modules as JsonObject[]).find((item) => item.id === module.id)!.size_units = values.map((value) => Math.max(1, Math.round(value))); })} /></Section>}{module.type === "joint" && <Section title="Joint topology"><label className="field-stack"><span>Rotating output face</span><select value={String(module.rotation_face ?? "+x")} onChange={(event) => update("Orient joint", (document) => { const documentTopology = robotTopology(document); (documentTopology.modules as JsonObject[]).find((item) => item.id === module.id)!.rotation_face = event.target.value; })}>{["+x", "-x", "+y", "-y", "+z", "-z"].map((face) => <option key={face}>{face}</option>)}</select></label></Section>}{module.type === "tool" && <Section title="Tool topology"><label className="field-stack"><span>Profile</span><select value={String(module.profile ?? "parallel_gripper")} onChange={(event) => update("Set tool profile", (document) => { const documentTopology = robotTopology(document); (documentTopology.modules as JsonObject[]).find((item) => item.id === module.id)!.profile = event.target.value; })}><option value="parallel_gripper">Parallel gripper · Piper</option><option value="polish_pad">Polishing pad · 100 mm</option></select></label><label className="field-stack"><span>Mount face</span><select value={String(module.mount_face ?? "-x")} onChange={(event) => update("Orient tool", (document) => { const documentTopology = robotTopology(document); (documentTopology.modules as JsonObject[]).find((item) => item.id === module.id)!.mount_face = event.target.value; })}>{["+x", "-x", "+y", "-y", "+z", "-z"].map((face) => <option key={face}>{face}</option>)}</select></label><label className="field-stack"><span>Mount twist · °</span><input type="number" step="15" value={Number(module.mount_twist_deg ?? 0)} onChange={(event) => update("Twist tool mount", (document) => { const twist = Number(event.target.value); const documentTopology = robotTopology(document); (documentTopology.modules as JsonObject[]).find((item) => item.id === module.id)!.mount_twist_deg = Number.isFinite(twist) ? twist : 0; })} /></label><small>Positive is counter-clockwise when viewed from the block toward the tool.</small></Section>}<ConfirmDelete label={`${String(module.id)} subtree`} onDelete={removeSubtree} /></div>}
      {!module && <EmptyInspector text="Select a module in the assembly tree or 3D view to edit its connection." />}
    </>
  );
}

/** Render staged robot-topology controls that preview every structural edit before commit. */
function StagedRobotInspector() {
  const session = useActiveSession()!;
  const selection = useEditorStore((state) => state.selection);
  const select = useEditorStore((state) => state.select);
  const update = useEditorStore((state) => state.updateDocument);
  const setRobotPreview = useEditorStore((state) => state.setRobotPreview);
  const topology = robotTopology(session.document);
  const modules = (topology.modules as JsonObject[] | undefined) ?? [];
  const connections = (topology.connections as JsonObject[] | undefined) ?? [];
  const module = selection?.type === "module" ? modules.find((item) => String(item.id) === selection.id) : null;
  const incomingConnection = module ? robotIncomingConnection(session.document, String(module.id)) : null;
  const subtree = module ? robotSubtreeIds(session.document, String(module.id)) : new Set<string>();
  const [mode, setMode] = useState<"connection" | "size" | "hinge" | "tool" | null>(null);
  const [idDraft, setIdDraft] = useState("");
  const [connectionDraft, setConnectionDraft] = useState({ parentId: "", parentFace: "", childFace: "" });
  const [sizeDraft, setSizeDraft] = useState([1, 1, 1]);
    const cubeSizeDraft = 10;
  const [hingeDraft, setHingeDraft] = useState("+x");
  const [jointProfileDraft, setJointProfileDraft] = useState("cybergear");
  const [toolProfileDraft, setToolProfileDraft] = useState("parallel_gripper");
  const [toolMountTwistDraft, setToolMountTwistDraft] = useState(0);
  const jointIds = modules.filter((item) => item.type === "joint").map((item) => String(item.id));
  const initialPose = (session.document.initial_pose_rad as JsonObject | undefined) ?? {};

  useEffect(() => {
    const parentId = incomingConnection ? String(incomingConnection.a).split(":", 1)[0] : "";
    setConnectionDraft({ parentId, parentFace: incomingConnection ? localFaceToken(String(incomingConnection.a)) : "", childFace: incomingConnection ? localFaceToken(String(incomingConnection.b)) : "" });
    setSizeDraft(module?.type === "arm" ? ((module.size_units as number[] | undefined) ?? [1, 1, 1]).map(Number) : [1, 1, 1]);
    setHingeDraft(module?.type === "joint" ? String(module.rotation_face ?? "+x") : "+x");
    setJointProfileDraft(module?.type === "joint" ? String(module.profile ?? "cybergear") : "cybergear");
    setToolProfileDraft(module?.type === "tool" ? String(module.profile ?? "parallel_gripper") : "parallel_gripper");
    setToolMountTwistDraft(module?.type === "tool" ? Number(module.mount_twist_deg ?? 0) : 0);
    setIdDraft(module ? String(module.id) : "");
    setMode(null);
  }, [incomingConnection?.a, incomingConnection?.b, module?.id, module?.type]);

  const previewDocument = () => {
    if (!module || !mode) return null;
    const document = deepClone(session.document);
    const previewTopology = robotTopology(document);
    const previewModules = (previewTopology.modules as JsonObject[] | undefined) ?? [];
    const previewConnections = (previewTopology.connections as JsonObject[] | undefined) ?? [];
    const target = previewModules.find((item) => String(item.id) === String(module.id));
    if (!target) return null;
    if (mode === "connection") {
      if (!incomingConnection || !connectionDraft.parentId || !connectionDraft.parentFace || !connectionDraft.childFace) return null;
      const connection = previewConnections.find((item) => String(item.b).split(":", 1)[0] === String(module.id));
      if (!connection) return null;
      connection.a = moduleFaceReference(connectionDraft.parentId, connectionDraft.parentFace);
      connection.b = moduleFaceReference(String(module.id), connectionDraft.childFace);
    }
    if (mode === "size") {
      target.size = cubeSizeDraft;
      target.size_units = sizeDraft.map((value) => Math.max(1, Math.round(value)));
      remapResizedArmConnections(session.document, document);
    }
    if (mode === "hinge") {
      target.rotation_face = hingeDraft;
      target.profile = jointProfileDraft;
      remapJointConnectionEndpoints(previewConnections, target);
    }
    if (mode === "tool") {
      target.profile = toolProfileDraft;
      target.mount_twist_deg = toolMountTwistDraft;
    }
    return document;
  };

  const preview = previewDocument();
  useEffect(() => {
    if (!preview || !module) { setRobotPreview(null); return; }
    setRobotPreview({ document: preview, translucentModuleIds: [...robotSubtreeIds(preview, String(module.id))] });
  }, [module?.id, preview, setRobotPreview]);

  const parent = modules.find((item) => String(item.id) === connectionDraft.parentId);
  const eligibleParents = modules.filter((item) => item.type !== "tool" && !subtree.has(String(item.id)));
  const availableParentFaces = parent && incomingConnection
    ? moduleFaceTokens(parent).filter((face) => connectionFaceIsAvailable(connections, incomingConnection, String(parent.id), face))
    : [];
  const availableChildFaces = module && incomingConnection
    ? moduleFaceTokens(module).filter((face) => faceDirection(face) === oppositeFace(faceDirection(connectionDraft.parentFace)) && connectionFaceIsAvailable(connections, incomingConnection, String(module.id), face))
    : [];
  const connectionChanged = Boolean(incomingConnection && (connectionDraft.parentId !== String(incomingConnection.a).split(":", 1)[0] || connectionDraft.parentFace !== localFaceToken(String(incomingConnection.a)) || connectionDraft.childFace !== localFaceToken(String(incomingConnection.b))));
  const sizeChanged = module?.type === "arm" && (cubeSizeDraft !== Number(module.size ?? 10) || sizeDraft.some((value, index) => value !== Number((module.size_units as number[])[index])));
  const hingeChanged = module?.type === "joint" && (hingeDraft !== String(module.rotation_face ?? "+x") || jointProfileDraft !== String(module.profile ?? "cybergear"));
  const toolChanged = module?.type === "tool" && (toolProfileDraft !== String(module.profile ?? "parallel_gripper") || toolMountTwistDraft !== Number(module.mount_twist_deg ?? 0));
  const idChanged = Boolean(module && idDraft !== String(module.id));
  const idIsAvailable = Boolean(module && idDraft && !modules.some((item) => item !== module && String(item.id) === idDraft));
  const resetPreview = () => {
    setMode(null);
    setRobotPreview(null);
  };
  const commitConnection = () => update("Edit module connection", (document) => {
    const connection = (robotTopology(document).connections as JsonObject[]).find((item) => String(item.b).split(":", 1)[0] === String(module?.id));
    if (!connection || !module) return;
    connection.a = moduleFaceReference(connectionDraft.parentId, connectionDraft.parentFace);
    connection.b = moduleFaceReference(String(module.id), connectionDraft.childFace);
  });
  const commitSize = () => update("Resize arm", (document) => {
    const target = (robotTopology(document).modules as JsonObject[]).find((item) => String(item.id) === String(module?.id));
    if (target) {
        target.size = cubeSizeDraft;
        target.size_units = sizeDraft.map((value) => Math.max(1, Math.round(value)));
    }
  });
  const commitHinge = () => update("Edit joint topology", (document) => {
    const documentTopology = robotTopology(document);
    const target = (documentTopology.modules as JsonObject[]).find((item) => String(item.id) === String(module?.id));
    if (!target) return;
    target.rotation_face = hingeDraft;
    target.profile = jointProfileDraft;
    remapJointConnectionEndpoints((documentTopology.connections as JsonObject[]), target);
  });
  const commitTool = () => update("Edit tool topology", (document) => {
    const target = (robotTopology(document).modules as JsonObject[]).find((item) => String(item.id) === String(module?.id));
    if (!target) return;
    target.profile = toolProfileDraft;
    target.mount_twist_deg = toolMountTwistDraft;
  });
  const commitId = () => {
    if (!module || !idIsAvailable) return;
    const oldId = String(module.id);
    update("Rename module", (document) => { renameRobotModule(document, oldId, idDraft); });
    select({ type: "module", id: idDraft });
  };
  const removeSubtree = () => module && update("Remove module subtree", (document) => {
    const documentTopology = robotTopology(document);
    const documentConnections = (documentTopology.connections as JsonObject[] | undefined) ?? [];
    const removed = robotSubtreeIds(document, String(module.id));
    documentTopology.modules = ((documentTopology.modules as JsonObject[] | undefined) ?? []).filter((item) => !removed.has(String(item.id)));
    documentTopology.connections = documentConnections.filter((item) => !removed.has(String(item.a).split(":", 1)[0]) && !removed.has(String(item.b).split(":", 1)[0]));
    const pose = document.initial_pose_rad as JsonObject | undefined;
    if (pose) removed.forEach((moduleId) => delete pose[moduleId]);
    queueMicrotask(() => select(null));
  });

  const chooseParent = (parentId: string) => {
    const candidate = modules.find((item) => String(item.id) === parentId);
    const openParentFaces = candidate && incomingConnection ? moduleFaceTokens(candidate).filter((face) => connectionFaceIsAvailable(connections, incomingConnection, parentId, face)) : [];
    const openChildFaces = module && incomingConnection ? moduleFaceTokens(module).filter((face) => connectionFaceIsAvailable(connections, incomingConnection, String(module.id), face)) : [];
    const parentFace = openParentFaces.find((face) => openChildFaces.some((child) => faceDirection(child) === oppositeFace(faceDirection(face)))) ?? "";
    const childFace = parentFace ? openChildFaces.find((face) => faceDirection(face) === oppositeFace(faceDirection(parentFace))) ?? "" : "";
    setConnectionDraft({ parentId, parentFace, childFace });
    setMode("connection");
  };

  return <>
    <Section title="Physical scale"><div className="locked-field"><span>Grid unit</span><strong>0.01 m</strong><LockKeyhole size={13} /></div></Section>
    <Section title="Default initial joint pose"><JointPoseFields jointIds={jointIds} values={initialPose} onChange={(jointId, value) => update("Set default joint pose", (document) => { const pose = (document.initial_pose_rad as JsonObject | undefined) ?? (document.initial_pose_rad = {}); pose[jointId] = value; })} /></Section>
    {module && <div className="inspector-fields">
      <Section title="Selected module"><label className="field-stack"><span>ID</span><input value={idDraft} onChange={(event) => setIdDraft(event.target.value)} /></label>{idChanged && !idIsAvailable && <small className="field-error">Enter a unique, non-empty module ID.</small>}<div className="preview-actions"><button className="primary-action" disabled={!idChanged || !idIsAvailable} onClick={commitId}>Apply ID</button><button className="secondary-action" disabled={!idChanged} onClick={() => setIdDraft(String(module.id))}>Cancel</button></div><div className="type-chip">{String(module.type)}</div></Section>
      {incomingConnection ? <Section title="Connection"><div className="connection-note"><Link2 size={14} /><span>Adjust the attachment, then inspect the translucent branch before applying it.</span></div><label className="field-stack"><span>Parent module</span><select value={connectionDraft.parentId} onChange={(event) => chooseParent(event.target.value)}>{eligibleParents.map((item) => <option key={String(item.id)} value={String(item.id)}>{String(item.id)} · {String(item.type)}</option>)}</select></label><label className="field-stack"><span>Parent face</span><select value={connectionDraft.parentFace} onChange={(event) => { const face = event.target.value; const child = moduleFaceTokens(module).find((item) => faceDirection(item) === oppositeFace(faceDirection(face)) && connectionFaceIsAvailable(connections, incomingConnection, String(module.id), item)) ?? ""; setConnectionDraft((current) => ({ ...current, parentFace: face, childFace: child })); setMode("connection"); }}>{availableParentFaces.map((face) => <option key={face} value={face}>{face}</option>)}</select></label><label className="field-stack"><span>Module port</span><select value={connectionDraft.childFace} onChange={(event) => { setConnectionDraft((current) => ({ ...current, childFace: event.target.value })); setMode("connection"); }}>{availableChildFaces.map((face) => <option key={face} value={face}>{face}</option>)}</select></label><div className="connection-tokens"><code>{moduleFaceReference(connectionDraft.parentId, connectionDraft.parentFace)}</code><span>→</span><code>{moduleFaceReference(String(module.id), connectionDraft.childFace)}</code></div><div className="preview-actions"><button className="primary-action" disabled={!connectionChanged} onClick={() => { commitConnection(); resetPreview(); }}>Apply connection</button><button className="secondary-action" disabled={!connectionChanged} onClick={() => { setConnectionDraft({ parentId: String(incomingConnection.a).split(":", 1)[0], parentFace: localFaceToken(String(incomingConnection.a)), childFace: localFaceToken(String(incomingConnection.b)) }); resetPreview(); }}>Cancel</button></div></Section> : <Section title="Assembly root"><div className="connection-note"><Link2 size={14} /><span>This root has no parent connection.</span></div></Section>}
      {module.type === "arm" && <Section title="Arm geometry"><label className="field-stack"><span>Cube size · cm</span><input type="number" value={10} disabled /></label><VectorFields label="Cube counts" labels={["X", "Y", "Z"]} values={sizeDraft} step={1} min={1} onChange={(values) => { setSizeDraft(values.map((value) => Math.max(1, Math.round(value)))); setMode("size"); }} /><div className="preview-actions"><button className="primary-action" disabled={!sizeChanged} onClick={() => { commitSize(); resetPreview(); }}>Apply size</button><button className="secondary-action" disabled={!sizeChanged} onClick={() => { setSizeDraft(((module.size_units as number[]) ?? [1, 1, 1]).map(Number)); resetPreview(); }}>Cancel</button></div></Section>}
      {module.type === "joint" && <Section title="Joint topology"><label className="field-stack"><span>Profile</span><select value={jointProfileDraft} onChange={(event) => { setJointProfileDraft(event.target.value); setMode("hinge"); }}>{Object.keys(JOINT_PROFILE_SIZES).map((profile) => <option key={profile} value={profile}>{profile} · {JOINT_PROFILE_TORQUE_NM[profile]} N·m rated</option>)}</select></label><small>{JOINT_PROFILE_SIZES[jointProfileDraft]?.join(" × ")} units · 1 cm</small><label className="field-stack"><span>Rotating output face</span><select value={hingeDraft} onChange={(event) => { setHingeDraft(event.target.value); setMode("hinge"); }}>{["+x", "-x", "+y", "-y", "+z", "-z"].map((face) => <option key={face}>{face}</option>)}</select></label><div className="preview-actions"><button className="primary-action" disabled={!hingeChanged} onClick={() => { commitHinge(); resetPreview(); }}>Apply joint</button><button className="secondary-action" disabled={!hingeChanged} onClick={() => { setHingeDraft(String(module.rotation_face ?? "+x")); setJointProfileDraft(String(module.profile ?? "cybergear")); resetPreview(); }}>Cancel</button></div></Section>}
      {module.type === "tool" && <Section title="Tool topology"><label className="field-stack"><span>Profile</span><select value={toolProfileDraft} onChange={(event) => { setToolProfileDraft(event.target.value); setMode("tool"); }}><option value="parallel_gripper">Parallel gripper · Piper</option><option value="polish_pad">Polishing pad · 100 mm</option></select></label><label className="field-stack"><span>Mount twist · °</span><input type="number" step="15" value={toolMountTwistDraft} onChange={(event) => { const twist = Number(event.target.value); setToolMountTwistDraft(Number.isFinite(twist) ? twist : 0); setMode("tool"); }} /></label><small>Positive is counter-clockwise when viewed from the block toward the tool.</small><div className="preview-actions"><button className="primary-action" disabled={!toolChanged} onClick={() => { commitTool(); resetPreview(); }}>Apply tool</button><button className="secondary-action" disabled={!toolChanged} onClick={() => { setToolProfileDraft(String(module.profile ?? "parallel_gripper")); setToolMountTwistDraft(Number(module.mount_twist_deg ?? 0)); resetPreview(); }}>Cancel</button></div></Section>}
      <ConfirmDelete label={`${String(module.id)} subtree`} onDelete={removeSubtree} />
    </div>}
    {!module && <EmptyInspector text="Select a module in the assembly tree or 3D view to preview an attachment, size, or hinge edit." />}
  </>;
}

function TaskInspector({ workspace, robot, showRobot, onShowRobotChange, onTaskPreviewChange }: { workspace: JsonObject | null; robot: JsonObject | null; showRobot: boolean; onShowRobotChange: (show: boolean) => void; onTaskPreviewChange: (document: JsonObject | null) => void }) {
  const session = useActiveSession()!;
  const update = useEditorStore((state) => state.updateDocument);
  const robotId = Object.keys((session.document.robots as JsonObject | undefined) ?? {})[0];
  const choice = robotId ? (session.document.robots as JsonObject)[robotId] as JsonObject : null;
  const mounts = (choice?.mounts as JsonObject | undefined) ?? {};
  const mountIds = Object.keys(mounts);
  const [selectedMountId, setSelectedMountId] = useState("");
  const mountId = selectedMountId && mounts[selectedMountId] ? selectedMountId : String(choice?.root_mount ?? mountIds[0] ?? "");
  const binding = (mounts[mountId] as JsonObject | undefined) ?? null;
  const [draft, setDraft] = useState<JsonObject | null>(binding ? deepClone(binding) : null);
  const [draftPrimary, setDraftPrimary] = useState(false);
  const root = robot ? rootModuleId(robot) : null;
  const modules = ((robot ? robotTopology(robot).modules as JsonObject[] | undefined : []) ?? []);
  const rootModule = modules.find((item) => String(item.id) === root);
  const robotMount = draft?.robot_mount as JsonObject | undefined;
  const region = draft?.mount_region as JsonObject | undefined;
  const entities = ((workspace?.entities as JsonObject[] | undefined) ?? []).filter((item) => item.type === "box");
  const selectedEntity = entities.find((item) => String(item.id) === String(region?.entity ?? ""));
  const workspaceSurface = String(region?.surface ?? "+z");
  const regionSize = (region?.size_m as number[] | undefined) ?? [0.1, 0.1];
  const regionPosition = (region?.position_uv_m as number[] | undefined) ?? [0, 0];
  const selectedSize = (selectedEntity?.size_m as number[] | undefined) ?? [0, 0, 0];
  const surfaceSize = workspaceSurface.endsWith("z") ? [Number(selectedSize[0] ?? 0), Number(selectedSize[1] ?? 0)] : workspaceSurface.endsWith("x") ? [Number(selectedSize[2] ?? 0), Number(selectedSize[1] ?? 0)] : [Number(selectedSize[0] ?? 0), Number(selectedSize[2] ?? 0)];
  const maxOffset = surfaceSize.map((size, index) => Math.max(0, size / 2 - Number(regionSize[index] ?? 0.1) / 2));
  const frameFits = Boolean(selectedEntity) && regionSize.every((size, index) => Number.isFinite(Number(size)) && Number(size) >= 0.1 && Number(size) <= surfaceSize[index] + 1e-9 && Math.abs(Number(regionPosition[index] ?? 0)) + Number(size) / 2 <= surfaceSize[index] / 2 + 1e-9);
  const mountedModuleId = String(robotMount?.entity ?? root ?? "");
  const mountedModule = modules.find((item) => String(item.id) === mountedModuleId);
  const robotFaces = mountedModule ? moduleFaceTokens(mountedModule) : [];
  const isPrimary = draftPrimary;
  const fitFrameToSurface = (nextRegion: JsonObject, size: number[], position: number[]) => {
    const nextSize = size.map((value, index) => Math.max(0.1, Math.min(surfaceSize[index] || 0.1, Number(value) || 0.1)));
    nextRegion.size_m = nextSize;
    nextRegion.position_uv_m = position.map((value, index) => Math.max(-Math.max(0, surfaceSize[index] / 2 - nextSize[index] / 2), Math.min(Math.max(0, surfaceSize[index] / 2 - nextSize[index] / 2), Number(value) || 0)));
  };
  const bindingIsValid = (candidate: JsonObject | null, primary: boolean) => {
    if (!candidate) return false;
    const candidateRobotMount = candidate.robot_mount as JsonObject | undefined;
    const candidateRegion = candidate.mount_region as JsonObject | undefined;
    const module = modules.find((item) => String(item.id) === String(candidateRobotMount?.entity ?? ""));
    const entity = entities.find((item) => String(item.id) === String(candidateRegion?.entity ?? ""));
    const candidateSize = (candidateRegion?.size_m as number[] | undefined) ?? [0, 0];
    const candidatePosition = (candidateRegion?.position_uv_m as number[] | undefined) ?? [0, 0];
    const entitySize = (entity?.size_m as number[] | undefined) ?? [0, 0, 0];
    const surface = String(candidateRegion?.surface ?? "");
    const span = surface.endsWith("z") ? [Number(entitySize[0]), Number(entitySize[1])] : surface.endsWith("x") ? [Number(entitySize[2]), Number(entitySize[1])] : [Number(entitySize[0]), Number(entitySize[2])];
    return Boolean(module && entity && (!primary || String(module.id) === root) && moduleFaceTokens(module).includes(String(candidateRobotMount?.surface ?? "")) && ["+x", "-x", "+y", "-y", "+z", "-z"].includes(surface) && candidateSize.every((value, index) => Number(value) >= 0.1 && Number(value) <= span[index] && Math.abs(Number(candidatePosition[index] ?? 0)) + Number(value) / 2 <= span[index] / 2 + 1e-9));
  };
  const draftDirty = Boolean(binding && draft) && (!stableEqual(draft, binding) || draftPrimary !== (mountId === String(choice?.root_mount ?? "")));
  const allMountsValid = mountIds.every((id) => id === mountId ? bindingIsValid(draft, draftPrimary) : bindingIsValid(mounts[id] as JsonObject, id === String(choice?.root_mount ?? "")));
  const preview = () => {
    if (!robotId || !draft || !bindingIsValid(draft, draftPrimary)) return;
    const document = deepClone(session.document);
    const selected = (document.robots as JsonObject)[robotId] as JsonObject;
    (selected.mounts as JsonObject)[mountId] = deepClone(draft);
    if (draftPrimary) selected.root_mount = mountId;
    onTaskPreviewChange(document);
  };
  const applyDraft = () => update("Apply mount", (document) => {
    if (!robotId || !draft || !bindingIsValid(draft, draftPrimary)) return;
    const selected = (document.robots as JsonObject)[robotId] as JsonObject;
    (selected.mounts as JsonObject)[mountId] = deepClone(draft);
    if (draftPrimary) selected.root_mount = mountId;
    queueMicrotask(() => onTaskPreviewChange(null));
  });
  const cancelDraft = () => { setDraft(binding ? deepClone(binding) : null); setDraftPrimary(mountId === String(choice?.root_mount ?? "")); onTaskPreviewChange(null); };
  const addMount = () => update("Add mount", (document) => {
    if (!robotId) return;
    const selected = ((document.robots as JsonObject | undefined) ?? {})[robotId] as JsonObject | undefined;
    const nextMounts = selected?.mounts as JsonObject | undefined;
    const entity = entities.find((item) => ((item.size_m as number[] | undefined) ?? []).every((size) => Number(size) >= 0.1));
    if (!nextMounts || !entity || !root || !rootModule) return;
    const id = uniqueId("mount", Object.keys(nextMounts));
    nextMounts[id] = { robot_mount: { entity: root, surface: moduleFaceTokens(rootModule)[0] ?? "" }, mount_region: { entity: String(entity.id), surface: "+z", position_uv_m: [0, 0], size_m: [0.1, 0.1] } };
    queueMicrotask(() => setSelectedMountId(id));
  });
  const removeMount = () => update("Remove additional mount", (document) => {
    if (!robotId || isPrimary) return;
    const selected = ((document.robots as JsonObject | undefined) ?? {})[robotId] as JsonObject | undefined;
    const nextMounts = selected?.mounts as JsonObject | undefined;
    if (!selected || !nextMounts) return;
    const remaining = Object.keys(nextMounts).filter((id) => id !== mountId);
    delete nextMounts[mountId];
    queueMicrotask(() => setSelectedMountId(remaining[0] ?? ""));
  });

  useEffect(() => {
    setDraft(binding ? deepClone(binding) : null);
    setDraftPrimary(mountId === String(choice?.root_mount ?? ""));
    onTaskPreviewChange(null);
  }, [binding, choice?.root_mount, mountId, onTaskPreviewChange]);

  return <>
    <div className="mount-toolbar"><button className="mount-show-robot" onClick={() => onShowRobotChange(!showRobot)}>{showRobot ? <EyeOff size={14} /> : <Eye size={14} />} {showRobot ? "Hide robot" : "Show robot"}</button></div>
    {binding && draft ? <div className="inspector-fields"><Section title="Mount"><div className="mount-list">{mountIds.map((id) => <button key={id} disabled={draftDirty} className={id === mountId ? "selected" : ""} onClick={() => setSelectedMountId(id)}><span>{id}</span><small className={id === String(choice?.root_mount) ? "primary-mount" : ""}>{id === String(choice?.root_mount) ? "Primary" : "Additional"}</small></button>)}</div><div className="mount-action-row"><button className="primary-action" disabled={!allMountsValid || draftDirty || !root || !rootModule || !entities.some((item) => ((item.size_m as number[] | undefined) ?? []).every((size) => Number(size) >= 0.1))} onClick={addMount}><Plus size={14} /> Add mount</button><button className="danger-button" disabled={isPrimary || draftDirty} onClick={removeMount} title={isPrimary ? "The primary mount cannot be deleted" : "Remove selected additional mount"}><Trash2 size={14} /> Remove</button></div></Section><Section title="Workspace frame"><label className="field-stack"><span>Rigid workspace box</span><select value={String(region?.entity ?? "")} onChange={(event) => setDraft((current) => current ? { ...current, mount_region: { ...(current.mount_region as JsonObject), entity: event.target.value } } : current)}><option value="">Choose box…</option>{entities.map((item) => <option key={String(item.id)}>{String(item.id)}</option>)}</select></label><label className="field-stack"><span>Workspace face</span><select disabled={!selectedEntity} value={workspaceSurface} onChange={(event) => setDraft((current) => { if (!current) return current; const nextRegion = deepClone(current.mount_region as JsonObject); nextRegion.surface = event.target.value; fitFrameToSurface(nextRegion, regionSize, regionPosition); return { ...current, mount_region: nextRegion }; })}>{["+x", "-x", "+y", "-y", "+z", "-z"].map((surface) => <option key={surface}>{surface}</option>)}</select></label><div className="mount-surface-summary"><span>Surface span</span><strong>{selectedEntity ? `${surfaceSize[0].toFixed(2)} × ${surfaceSize[1].toFixed(2)} m` : "Choose a box"}</strong><small>U × V in the selected face frame</small></div><fieldset className="vector-field"><legend>Frame center · m</legend><div><NumberField label="U" value={Number(regionPosition[0] ?? 0)} min={-maxOffset[0]} max={maxOffset[0]} disabled={!selectedEntity} onChange={(value) => setDraft((current) => current ? { ...current, mount_region: { ...(current.mount_region as JsonObject), position_uv_m: [Math.max(-maxOffset[0], Math.min(maxOffset[0], value)), Number(regionPosition[1] ?? 0)] } } : current)} /><NumberField label="V" value={Number(regionPosition[1] ?? 0)} min={-maxOffset[1]} max={maxOffset[1]} disabled={!selectedEntity} onChange={(value) => setDraft((current) => current ? { ...current, mount_region: { ...(current.mount_region as JsonObject), position_uv_m: [Number(regionPosition[0] ?? 0), Math.max(-maxOffset[1], Math.min(maxOffset[1], value))] } } : current)} /></div></fieldset><fieldset className="vector-field"><legend>Frame size · m</legend><div><NumberField label="U" value={Number(regionSize[0] ?? 0.1)} min={0.1} max={surfaceSize[0] || undefined} disabled={!selectedEntity || surfaceSize[0] < 0.1} onChange={(value) => setDraft((current) => { if (!current) return current; const nextRegion = deepClone(current.mount_region as JsonObject); fitFrameToSurface(nextRegion, [value, Number(regionSize[1] ?? 0.1)], regionPosition); return { ...current, mount_region: nextRegion }; })} /><NumberField label="V" value={Number(regionSize[1] ?? 0.1)} min={0.1} max={surfaceSize[1] || undefined} disabled={!selectedEntity || surfaceSize[1] < 0.1} onChange={(value) => setDraft((current) => { if (!current) return current; const nextRegion = deepClone(current.mount_region as JsonObject); fitFrameToSurface(nextRegion, [Number(regionSize[0] ?? 0.1), value], regionPosition); return { ...current, mount_region: nextRegion }; })} /></div></fieldset><div className={frameFits ? "fit-status valid" : "fit-status invalid"}><span />{frameFits ? "Frame fits inside the selected workspace face" : "Choose a box face and a frame that fits inside it"}</div></Section><Section title="Robot frame"><div className="mount-readonly"><span>Role</span><strong>{isPrimary ? "Primary · root module required" : "Additional"}</strong></div>{!isPrimary && <button className="secondary-action" disabled={!root || !rootModule} onClick={() => { setDraftPrimary(true); setDraft((current) => current ? { ...current, robot_mount: { ...(current.robot_mount as JsonObject), entity: root, surface: moduleFaceTokens(rootModule ?? {})[0] ?? "" } } : current); }}>Make primary</button>}<label className="field-stack"><span>Robot module</span><select disabled={!robot || isPrimary} value={mountedModuleId} onChange={(event) => { const nextModule = modules.find((item) => String(item.id) === event.target.value); setDraft((current) => current ? { ...current, robot_mount: { ...(current.robot_mount as JsonObject), entity: event.target.value, surface: nextModule ? moduleFaceTokens(nextModule)[0] ?? "" : "" } } : current); }}><option value="">Choose module…</option>{(isPrimary ? modules.filter((item) => String(item.id) === root) : modules).map((item) => <option key={String(item.id)} value={String(item.id)}>{String(item.id)}</option>)}</select></label><label className="field-stack"><span>Robot port</span><select disabled={!mountedModule} value={String(robotMount?.surface ?? "")} onChange={(event) => setDraft((current) => current ? { ...current, robot_mount: { ...(current.robot_mount as JsonObject), surface: event.target.value } } : current)}><option value="">Choose port…</option>{robotFaces.map((face) => <option key={face}>{face}</option>)}</select></label><div className="connection-note"><Link2 size={14} /><span>{isPrimary ? "The primary mount is always attached to the robot root module." : "Additional mounts may connect to any robot module and local port."}</span></div></Section><div className="mount-action-row mount-preview-actions"><button className="secondary-action" disabled={!draftDirty || !bindingIsValid(draft, draftPrimary)} onClick={preview}><Eye size={14} /> Preview</button><button className="primary-action" disabled={!draftDirty || !bindingIsValid(draft, draftPrimary)} onClick={applyDraft}><Check size={14} /> Apply</button><button className="secondary-action" disabled={!draftDirty} onClick={cancelDraft}><X size={14} /> Cancel</button></div></div> : <EmptyInspector text="Choose a workspace and robot to configure mounts." />}
  </>;
}

function InspectorTree({ items }: { items: { id: string; type: "entity" | "region" | "module" | "interface"; icon: React.ReactNode }[] }) {
  const selection = useEditorStore((state) => state.selection);
  const select = useEditorStore((state) => state.select);
  return <Section title="Document hierarchy"><div className="hierarchy">{items.map((item) => <button key={`${item.type}:${item.id}`} className={selection?.type === item.type && selection.id === item.id ? "selected" : ""} onClick={() => select({ type: item.type, id: item.id })}><ChevronRight size={12} />{item.icon}<span>{item.id}</span></button>)}{items.length === 0 && <small>Nothing here yet</small>}</div></Section>;
}

function Section({ title, children }: { title: string; children: React.ReactNode }) {
  return <section className="inspector-section"><h3><ChevronDown size={14} />{title}</h3><div className="section-body">{children}</div></section>;
}

function EmptyInspector({ text }: { text: string }) { return <div className="empty-inspector"><Box size={24} /><p>{text}</p></div>; }

/** Return every physical layout entry that the scene can select. */
function layoutEntries(document: JsonObject): JsonObject[] {
  const layout = (document.layout as JsonObject | undefined) ?? {};
  return [
    ...((layout.ground ? [layout.ground as JsonObject] : [])),
    ...((layout.walls as JsonObject[] | undefined) ?? []),
    ...((document.fixtures as JsonObject[] | undefined) ?? []),
    ...((document.persistent_object_slots as JsonObject[] | undefined) ?? []),
  ];
}

/** Locate a selected entry again inside a mutable layout draft. */
function mutateLayoutEntry(document: JsonObject, id: string, mutator: (entry: JsonObject) => void): void {
  const entry = layoutEntries(document).find((item) => String(item.id) === id);
  if (entry) mutator(entry);
}

/** Stage camera changes locally until the user explicitly applies them to the workspace document. */
function CameraInspector({ camera, scene }: { camera: JsonObject; scene: NonNullable<ReturnType<typeof useActiveSession>>["scene"] }) {
  const update = useEditorStore((state) => state.updateDocument);
  const select = useEditorStore((state) => state.select);
  const [draft, setDraft] = useState<JsonObject>(() => deepClone(camera));
  useEffect(() => setDraft(deepClone(camera)), [camera]);
  const setField = (field: string, value: JsonValue) => setDraft((current) => ({ ...current, [field]: value }));
  const position = (draft.position_m as number[] | undefined) ?? [0, 0, 1];
  const lookAt = (draft.look_at_m as number[] | undefined) ?? [0, 0, 0];
  const fov = Number(draft.vertical_fov_rad ?? 0.82);
  const near = Number(draft.near_m ?? 0.05);
  const far = Number(draft.far_m ?? 30);
  const validVectors = [...position, ...lookAt].every(Number.isFinite);
  const validCamera = String(draft.id ?? "").trim().length > 0 && validVectors && Number.isFinite(fov) && fov > 0 && fov < Math.PI && Number.isFinite(near) && near >= 0.001 && Number.isFinite(far) && far > near;
  const dirty = !stableEqual(camera, draft);
  const apply = () => {
    if (!validCamera || !dirty) return;
    const oldId = String(camera.id);
    const nextId = String(draft.id).trim();
    update("Apply camera changes", (document) => {
      const target = ((document.cameras as JsonObject[] | undefined) ?? []).find((item) => String(item.id) === oldId);
      if (!target) return;
      target.id = nextId;
      target.position_m = [...position];
      target.look_at_m = [...lookAt];
      target.vertical_fov_rad = fov;
      target.near_m = near;
      target.far_m = far;
      if (document.main_camera_id === oldId) document.main_camera_id = nextId;
    });
    queueMicrotask(() => select({ type: "entity", id: nextId }));
  };
  return <div className="inspector-fields"><Section title="Selected camera"><CameraPreview camera={draft} scene={scene} /><label className="field-stack"><span>Camera ID</span><input value={String(draft.id ?? "")} onChange={(event) => setField("id", event.target.value)} /></label><VectorFields label="Position · m" labels={["X", "Y", "Z"]} values={position} onChange={(values) => setField("position_m", values)} /><VectorFields label="Look at · m" labels={["X", "Y", "Z"]} values={lookAt} onChange={(values) => setField("look_at_m", values)} /><ScalarNumberField label="Vertical FOV · rad" min={0.01} max={Math.PI - 0.01} value={fov} onChange={(value) => setField("vertical_fov_rad", value)} /><ScalarNumberField label="Near · m" min={0.001} value={near} onChange={(value) => setField("near_m", value)} /><ScalarNumberField label="Far · m" min={0.01} value={far} onChange={(value) => setField("far_m", value)} />{dirty && !validCamera && <small className="field-error">Use a non-empty ID, finite values, and a far clip greater than the near clip.</small>}<div className="camera-draft-actions"><button className="secondary-action" disabled={!dirty} onClick={() => setDraft(deepClone(camera))}>Reset</button><button className="primary-action" disabled={!dirty || !validCamera} onClick={apply}>Apply changes</button></div></Section></div>;
}

/** Edit one selected physical workspace entry and its shared semantic style. */
function LayoutInspectorV2({ workspaceStyle, onStyleUpdate }: { workspaceStyle: JsonObject | null; onStyleUpdate: (label: string, mutator: (draft: JsonObject) => void) => void }) {
  const session = useActiveSession()!;
  const selection = useEditorStore((state) => state.selection);
  const update = useEditorStore((state) => state.updateDocument);
  const entries = layoutEntries(session.document);
  const cameras = (session.document.cameras as JsonObject[] | undefined) ?? [];
  const selectedId = selection?.type === "entity" ? selection.id : "";
  const entry = entries.find((item) => String(item.id) === selectedId) ?? null;
  const camera = cameras.find((item) => String(item.id) === selectedId) ?? null;
  const styleKey = String(entry?.style_key ?? "");
  const styles = (workspaceStyle?.styles as JsonObject | undefined) ?? {};
  const style = (styles[styleKey] as JsonObject | undefined) ?? null;
  const mount = (entry?.mount as JsonObject | undefined) ?? null;
  const pose = (entry?.pose as JsonObject | undefined) ?? {};
  const updateEntry = (label: string, mutator: (target: JsonObject) => void) => entry && update(label, (document) => mutateLayoutEntry(document, String(entry.id), mutator));
  if (camera) return <CameraInspector camera={camera} scene={session.scene} />;
  if (!entry) return <EmptyInspector text="Click a fixture, wall, ground, or camera to edit it." />;
  const setMount = (field: string, value: JsonValue) => updateEntry(`Set ${field}`, (target) => { const nextMount = (target.mount as JsonObject | undefined) ?? (target.mount = {}); nextMount[field] = value; });
  const setStyle = (label: string, mutator: (target: JsonObject) => void) => onStyleUpdate(label, (document) => {
    const styleMap = (document.styles as JsonObject | undefined) ?? (document.styles = {});
    const target = (styleMap[styleKey] as JsonObject | undefined) ?? (styleMap[styleKey] = {});
    mutator(target);
  });
  const styleKeys = Object.keys(styles);
  return <div className="inspector-fields">
    <Section title="Selected fixture"><label className="field-stack"><span>ID</span><input value={String(entry.id)} onChange={(event) => updateEntry("Rename fixture", (target) => { target.id = event.target.value; })} /></label><div className="type-chip">{String(entry.type ?? "layout")}</div><label className="field-stack"><span>Style key</span><select value={styleKey} onChange={(event) => updateEntry("Set fixture style", (target) => { target.style_key = event.target.value; })}>{styleKeys.map((key) => <option key={key}>{key}</option>)}</select></label>{entry.type === "box" && <VectorFields label="Size · m" labels={["X", "Y", "Z"]} min={0.01} values={(entry.size_m as number[]) ?? [0.5, 0.5, 0.5]} onChange={(values) => updateEntry("Resize fixture", (target) => { target.size_m = values; })} />}</Section>
    {mount ? <Section title="Mount"><label className="field-stack"><span>Kind</span><select value={String(mount.kind ?? "surface")} onChange={(event) => setMount("kind", event.target.value)}><option>surface</option><option>wall</option><option>insert</option></select></label><label className="field-stack"><span>Target</span><select value={String(mount.target ?? "")} onChange={(event) => setMount("target", event.target.value)}>{entries.filter((item) => item !== entry).map((item) => <option key={String(item.id)}>{String(item.id)}</option>)}</select></label><label className="field-stack"><span>Surface</span><select value={String(mount.surface ?? "+z")} onChange={(event) => setMount("surface", event.target.value)}>{["+x", "-x", "+y", "-y", "+z", "-z"].map((face) => <option key={face}>{face}</option>)}</select></label><VectorFields label="Position U/V · m" labels={["U", "V"]} values={(mount.position_uv_m as number[]) ?? [0, 0]} onChange={(values) => setMount("position_uv_m", values)} /><VectorFields label="Face offset · m" labels={["X", "Y", "Z"]} values={(mount.offset_m as number[]) ?? [0, 0, 0]} onChange={(values) => setMount("offset_m", values)} /><NumberField label="Twist · rad" value={Number(mount.twist_rad ?? 0)} onChange={(value) => setMount("twist_rad", value)} /><label className="check-field"><input type="checkbox" checked={Boolean(mount.align_to_surface ?? true)} onChange={(event) => setMount("align_to_surface", event.target.checked)} /><span>Align to surface</span></label><label className="check-field"><input type="checkbox" checked={Boolean(mount.seat_entity ?? true)} onChange={(event) => setMount("seat_entity", event.target.checked)} /><span>Seat on support</span></label></Section> : <Section title="Transform"><VectorFields label="Position · m" labels={["X", "Y", "Z"]} values={(pose.position_m as number[]) ?? [0, 0, 0]} onChange={(values) => updateEntry("Move fixture", (target) => { const nextPose = (target.pose as JsonObject | undefined) ?? (target.pose = {}); nextPose.position_m = values; })} /><VectorFields label="Quaternion" labels={["W", "X", "Y", "Z"]} values={(pose.quaternion_wxyz as number[]) ?? [1, 0, 0, 0]} onChange={(values) => updateEntry("Rotate fixture", (target) => { const nextPose = (target.pose as JsonObject | undefined) ?? (target.pose = {}); nextPose.quaternion_wxyz = values; })} /></Section>}
    <Section title={`Style · ${styleKey || "unassigned"}`}>{!style ? <small>This style key is not available in the selected visual style.</small> : <><VectorFields label="Color RGBA" labels={["R", "G", "B", "A"]} values={(style.color_rgba as number[]) ?? [1, 1, 1, 1]} onChange={(values) => setStyle("Set style color", (target) => { target.color_rgba = values; })} />{style.texture && <><label className="field-stack"><span>Texture path</span><input value={String((style.texture as JsonObject).path ?? "")} onChange={(event) => setStyle("Set texture path", (target) => { ((target.texture as JsonObject).path) = event.target.value; })} /></label><VectorFields label="Texture repeat" labels={["U", "V"]} values={((style.texture as JsonObject).repeat as number[] | undefined) ?? [1, 1]} onChange={(values) => setStyle("Set texture repeat", (target) => { ((target.texture as JsonObject).repeat) = values; })} /></>}{style.asset && <><label className="field-stack"><span>Asset path</span><input value={String((style.asset as JsonObject).path ?? "")} onChange={(event) => setStyle("Set asset path", (target) => { ((target.asset as JsonObject).path) = event.target.value; })} /></label><NumberField label="Asset scale" min={0.001} value={Number(style.scale ?? 1)} onChange={(value) => setStyle("Set asset scale", (target) => { target.scale = value; })} /></>}</>}</Section>
  </div>;
}

function StyleInspectorV2() {
  const session = useActiveSession()!;
  const update = useEditorStore((state) => state.updateDocument);
  const styles = (session.document.styles as JsonObject | undefined) ?? {};
  return <div className="inspector-fields"><Section title="Style source"><label className="field-stack"><span>Description</span><input value={String(session.document.description ?? "")} onChange={(event) => update("Describe style", (document) => { document.description = event.target.value; })} /></label><div className="locked-field"><span>Workspace type</span><strong>{String(session.document.workspace_type ?? "")}</strong></div></Section><Section title="Semantic styles">{Object.entries(styles).map(([id, raw]) => <div key={id}><code>{id}</code><VectorFields label="RGBA" labels={["R", "G", "B", "A"]} values={((raw as JsonObject).color_rgba as number[] | undefined) ?? [0.45, 0.53, 0.63, 1]} onChange={(values) => update("Set style color", (document) => { ((document.styles as JsonObject)[id] as JsonObject).color_rgba = values; })} /></div>)}</Section></div>;
}

function TaskInspectorV21({ workspaceLayout, taskRobot }: { workspaceLayout: JsonObject | null; taskRobot: JsonObject | null }) {
  const session = useActiveSession()!;
  const update = useEditorStore((state) => state.updateDocument);
  const entry = Object.entries((session.document.robot as JsonObject | undefined) ?? {})[0];
  const instanceId = entry?.[0];
  const instance = entry?.[1] as JsonObject | undefined;
  const mountEntry = Object.entries((instance?.mounts as JsonObject | undefined) ?? {})[0];
  const mountId = mountEntry?.[0];
  const mount = mountEntry?.[1] as JsonObject | undefined;
  const mounts = (workspaceLayout?.mounts as JsonObject[] | undefined) ?? [];
  const faces = ((taskRobot?.modules as JsonObject[] | undefined) ?? []).flatMap((module) => moduleFaceTokens(module).map((face) => `${String(module.id)}:${face}`));
  if (!instanceId || !mountId || !mount) return <EmptyInspector text="Choose a robot in the task configuration to bind its mount." />;
  const setMount = (field: "robot_face" | "mount", value: string) => update(`Set task ${field}`, (document) => { ((((document.robot as JsonObject)[instanceId] as JsonObject).mounts as JsonObject)[mountId] as JsonObject)[field] = value; });
  return <div className="inspector-fields"><Section title="Primary robot mount"><label className="field-stack"><span>Robot face</span><select value={String(mount.robot_face ?? "")} onChange={(event) => setMount("robot_face", event.target.value)}><option value="">Choose face…</option>{faces.map((face) => <option key={face}>{face}</option>)}</select></label><label className="field-stack"><span>Workspace mount</span><select value={String(mount.mount ?? "")} onChange={(event) => setMount("mount", event.target.value)}><option value="">Choose mount…</option>{mounts.map((region) => <option key={String(region.id)}>{String(region.id)}</option>)}</select></label><small>Each mount defines one base contact center and orientation.</small></Section></div>;
}

export function Inspector({ workspaceLayout, workspaceStyle, onStyleUpdate, taskRobot }: { workspaceLayout: JsonObject | null; workspaceStyle: JsonObject | null; onStyleUpdate: (label: string, mutator: (draft: JsonObject) => void) => void; taskRobot: JsonObject | null }) {
  const session = useActiveSession();
  return <aside className="right-panel"><div className="panel-title"><span>Inspector</span></div>{!session ? <EmptyInspector text="Open or create a document to begin." /> : session.kind === "workspace_layout" ? <LayoutInspectorV2 workspaceStyle={workspaceStyle} onStyleUpdate={onStyleUpdate} /> : session.kind === "workspace_style" ? <StyleInspectorV2 /> : session.kind === "robot" ? <StagedRobotInspector /> : <TaskInspectorV21 workspaceLayout={workspaceLayout} taskRobot={taskRobot} />}</aside>;
}

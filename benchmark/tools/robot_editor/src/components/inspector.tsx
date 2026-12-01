"use client";

import { useEffect, useState } from "react";
import { Box, ChevronDown, Link2, LockKeyhole, Trash2, X } from "lucide-react";
import { deepClone, faceDirection, JOINT_PROFILE_SIZES, JOINT_PROFILE_TORQUE_NM, moduleFaceReference, moduleFaceTokens, oppositeFace, remapJointConnectionEndpoints, remapResizedArmConnections, renameRobotModule, robotIncomingConnection, robotSubtreeIds, robotTopology, rootModuleId, stableEqual, uniqueId } from "@/lib/domain";
import type { JsonObject } from "@/lib/types";
import { useActiveSession, useEditorStore } from "@/store/editor-store";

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
function JointPoseFields({ jointIds, values, onChange }: { jointIds: string[]; values: JsonObject; onChange: (jointId: string, value: number) => void }) {
  if (jointIds.length === 0) return <small className="joint-pose-empty">Add a revolute joint to set its initial pose.</small>;
  const hasNonZeroPose = jointIds.some((jointId) => Number(values[jointId] ?? 0) !== 0);
  const resetAll = () => jointIds.forEach((jointId) => onChange(jointId, 0));
  return <div className="joint-pose-list"><div className="joint-pose-actions"><button className="joint-pose-reset-all" disabled={!hasNonZeroPose} onClick={resetAll}>Reset all to 0 rad</button></div>{jointIds.map((jointId) => {
    const rawValue = Number(values[jointId] ?? 0);
    const value = Number.isFinite(rawValue) ? Math.max(-JOINT_POSE_LIMIT_RAD, Math.min(JOINT_POSE_LIMIT_RAD, rawValue)) : 0;
    return <div className="joint-pose-row" key={jointId}><div><code>{jointId}</code><output>{value.toFixed(2)} rad</output></div><input className="range" type="range" min={-JOINT_POSE_LIMIT_RAD} max={JOINT_POSE_LIMIT_RAD} step={JOINT_POSE_STEP_RAD} value={value} aria-label={`${jointId} initial pose (radians)`} onChange={(event) => onChange(jointId, Number(event.target.value))} /></div>;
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

function RobotInspector() {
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

function Section({ title, children }: { title: string; children: React.ReactNode }) {
  return <section className="inspector-section"><h3><ChevronDown size={14} />{title}</h3><div className="section-body">{children}</div></section>;
}

function EmptyInspector({ text }: { text: string }) { return <div className="empty-inspector"><Box size={24} /><p>{text}</p></div>; }

export function Inspector() {
  const session = useActiveSession();
  return <aside className="right-panel">
    <div className="panel-title"><span>Inspector</span></div>
    {session ? <RobotInspector /> : <EmptyInspector text="Open or create a robot to begin." />}
  </aside>;
}

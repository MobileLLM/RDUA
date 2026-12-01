"use client";

import { useEffect, useState } from "react";
import { ChevronRight, Plus } from "lucide-react";
import { deepClone, faceDirection, JOINT_PROFILE_LIMIT_NM, JOINT_PROFILE_SIZES, JOINT_PROFILE_TORQUE_NM, moduleFaceReference, moduleFaceTokens, oppositeFace, robotAssemblyItems, robotTopology, uniqueId } from "@/lib/domain";
import type { JsonObject } from "@/lib/types";
import { useActiveSession, useEditorStore } from "@/store/editor-store";
import { HoverPicker } from "./hover-picker";

export function Sidebar() {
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

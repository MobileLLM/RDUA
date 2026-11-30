"use client";

import { useCallback, useEffect, useState } from "react";
import { AlertTriangle, Check, FilePlus2, LoaderCircle, Save, Undo2, X } from "lucide-react";
import { stringify } from "yaml";
import { api } from "@/lib/api";
import { stableEqual, workspaceTypeFromSourceId } from "@/lib/domain";
import type { DocumentKind, DocumentSession, DocumentSummary, JsonObject } from "@/lib/types";
import { Inspector } from "./inspector";
import { SceneCanvas } from "./scene-canvas";
import { Sidebar } from "./sidebar";
import { sessionIsDirty, useActiveSession, useEditorStore } from "@/store/editor-store";

const DOCUMENT_KINDS: DocumentKind[] = ["workspace_layout", "robot", "task"];
const EMPTY_DOCUMENTS: Record<DocumentKind, DocumentSummary[]> = { workspace_layout: [], workspace_style: [], robot: [], task: [] };

/** Return whether an asynchronous analysis still belongs to the unchanged active draft. */
function isCurrentDraft(session: DocumentSession): boolean {
    const state = useEditorStore.getState();
    const current = state.activeKey ? state.sessions[state.activeKey] : null;
    return current?.kind === session.kind && current.id === session.id && stableEqual(current.document, session.document);
}

/** Build related split workspace sources for authoritative preview and validation. */
function referencesFor(session: DocumentSession, layout: JsonObject | null, style: JsonObject | null, robot: JsonObject | null, robotId: string): JsonObject | undefined {
    if (session.kind === "workspace_layout") return style ? { workspace_style: style } : undefined;
    if (session.kind === "workspace_style") return layout ? { workspace_layout: layout } : undefined;
    if (session.kind === "task") return { workspace_layout: layout ?? undefined, workspace_style: style ?? undefined, robot: robot ?? undefined, robotId } as JsonObject;
    return undefined;
}

export function EditorShell() {
    const session = useActiveSession();
    const activeKind = useEditorStore((state) => state.activeKind);
    const setKind = useEditorStore((state) => state.setKind);
    const openEnvelope = useEditorStore((state) => state.openEnvelope);
    const createDocument = useEditorStore((state) => state.createDocument);
    const undo = useEditorStore((state) => state.undo);
    const markSaved = useEditorStore((state) => state.markSaved);
    const markCachedSaved = useEditorStore((state) => state.markCachedSaved);
    const cacheEnvelope = useEditorStore((state) => state.cacheEnvelope);
    const updateCachedDocument = useEditorStore((state) => state.updateCachedDocument);
    const setAnalysis = useEditorStore((state) => state.setAnalysis);
    const setValidationState = useEditorStore((state) => state.setValidationState);
    const [documents, setDocuments] = useState(EMPTY_DOCUMENTS);
    const [notice, setNotice] = useState<string | null>(null);
    const [newId, setNewId] = useState("");
    const [creating, setCreating] = useState(false);
    const [workspaceLayout, setWorkspaceLayout] = useState<JsonObject | null>(null);
    const [loadedWorkspaceStyle, setLoadedWorkspaceStyle] = useState<JsonObject | null>(null);
    const [selectedStyleId, setSelectedStyleId] = useState("");
    const [taskRobot, setTaskRobot] = useState<JsonObject | null>(null);
    const taskWorkspaceType = session?.kind === "task" ? String(session.document.workspace_type ?? "") : "";
    const taskRobotId = session?.kind === "task" ? String((Object.values((session.document.robot as JsonObject | undefined) ?? {})[0] as JsonObject | undefined)?.id ?? "") : "";
    const sourceWorkspaceType = session?.kind === "workspace_layout" || session?.kind === "workspace_style" ? String(session.document.workspace_type ?? workspaceTypeFromSourceId(session.id)) : taskWorkspaceType;
    const cachedWorkspaceStyle = useEditorStore((state) => selectedStyleId ? state.sessions[`workspace_style:${selectedStyleId}`] ?? null : null);
    const workspaceStyle = cachedWorkspaceStyle?.document ?? loadedWorkspaceStyle;
    const workspaceStyleDirty = Boolean(cachedWorkspaceStyle && sessionIsDirty(cachedWorkspaceStyle));
    const refreshDocuments = useCallback(async () => {
        const libraryKinds: DocumentKind[] = ["workspace_layout", "workspace_style", "robot", "task"];
        const results = await Promise.all(libraryKinds.map((kind) => api.listDocuments(kind)));
        setDocuments(Object.fromEntries(results.map((result, index) => [libraryKinds[index], result.items])) as Record<DocumentKind, DocumentSummary[]>);
    }, []);
    const openDocument = useCallback(async (kind: DocumentKind, id: string) => {
        if (!id) return;
        try { openEnvelope(await api.getDocument(kind, id)); }
        catch (error) { setNotice((error as Error).message); }
    }, [openEnvelope]);
    useEffect(() => { void refreshDocuments().catch((error) => setNotice(error.message)); }, [refreshDocuments]);
    useEffect(() => { if (!session && documents[activeKind].length) void openDocument(activeKind, documents[activeKind][0].id); }, [activeKind, documents, openDocument, session]);
    useEffect(() => {
        const firstStyleId = (documents.workspace_style ?? []).find((item) => workspaceTypeFromSourceId(item.id) === sourceWorkspaceType)?.id ?? "";
        if (!selectedStyleId || workspaceTypeFromSourceId(selectedStyleId) !== sourceWorkspaceType) setSelectedStyleId(firstStyleId);
    }, [documents.workspace_style, selectedStyleId, sourceWorkspaceType]);
    useEffect(() => {
        let active = true;
        const matching = (kind: "workspace_layout" | "workspace_style") => documents[kind].find((item) => workspaceTypeFromSourceId(item.id) === sourceWorkspaceType);
        const layoutId = session?.kind === "workspace_layout" ? session.id : matching("workspace_layout")?.id;
        const styleId = selectedStyleId || matching("workspace_style")?.id;
        void Promise.all([
            layoutId ? (session?.kind === "workspace_layout" ? Promise.resolve({ document: session.document }) : api.getDocument("workspace_layout", layoutId).catch(() => null)) : null,
            styleId ? (session?.kind === "workspace_style" ? Promise.resolve({ document: session.document }) : api.getDocument("workspace_style", styleId).catch(() => null)) : null,
            taskRobotId ? api.getDocument("robot", taskRobotId).catch(() => null) : null,
        ]).then(([layout, style, robot]) => {
            if (!active) return;
            setWorkspaceLayout(layout?.document ?? null);
            setLoadedWorkspaceStyle(style?.document ?? null);
            if (style && "revision" in style) cacheEnvelope(style);
            setTaskRobot(robot?.document ?? null);
        });
        return () => { active = false; };
    }, [cacheEnvelope, documents, selectedStyleId, session?.document, session?.id, session?.kind, sourceWorkspaceType, taskRobotId]);
    useEffect(() => {
        if (!session) return;
        const timer = window.setTimeout(async () => {
            setValidationState("pending");
            try {
                const result = await api.validate(session.kind, session.id, session.document, referencesFor(session, workspaceLayout, workspaceStyle, taskRobot, taskRobotId), true);
                const currentStyle = selectedStyleId ? useEditorStore.getState().sessions[`workspace_style:${selectedStyleId}`]?.document ?? null : null;
                if (isCurrentDraft(session) && stableEqual(currentStyle ?? workspaceStyle, workspaceStyle)) setAnalysis(result.diagnostics, result.scene);
            } catch (error) {
                const currentStyle = selectedStyleId ? useEditorStore.getState().sessions[`workspace_style:${selectedStyleId}`]?.document ?? null : null;
                if (isCurrentDraft(session) && stableEqual(currentStyle ?? workspaceStyle, workspaceStyle)) setAnalysis([{ severity: "error", stage: "internal", code: "network_validation_error", message: (error as Error).message, jsonPointer: "" }], null, "invalid");
            }
        }, 350);
        return () => window.clearTimeout(timer);
    }, [selectedStyleId, session?.document, session?.id, session?.kind, setAnalysis, setValidationState, taskRobot, taskRobotId, workspaceLayout, workspaceStyle]);
    const saveDocument = useCallback(async () => {
        const state = useEditorStore.getState();
        const active = state.activeKey ? state.sessions[state.activeKey] : null;
        if (!active) return;
        try {
            setValidationState("pending");
            const validation = await api.validate(active.kind, active.id, active.document, referencesFor(active, workspaceLayout, workspaceStyle, taskRobot, taskRobotId), true);
            setAnalysis(validation.diagnostics, validation.scene);
            if (!validation.valid) return;
            if (active.kind === "workspace_layout" && cachedWorkspaceStyle && workspaceStyleDirty) {
                const styleValidation = await api.validate("workspace_style", cachedWorkspaceStyle.id, cachedWorkspaceStyle.document, undefined, true);
                if (!styleValidation.valid) {
                    setNotice("The selected visual style has validation errors.");
                    return;
                }
                markCachedSaved(await api.saveDocument("workspace_style", cachedWorkspaceStyle.id, cachedWorkspaceStyle.diskRevision, cachedWorkspaceStyle.document));
            }
            if (sessionIsDirty(active)) markSaved(await api.saveDocument(active.kind, active.id, active.diskRevision, active.document));
            await refreshDocuments();
            setNotice(active.kind === "workspace_layout" && workspaceStyleDirty ? `Saved ${active.id}.yaml and ${selectedStyleId}.yaml.` : `Saved ${active.id}.yaml`);
        } catch (error) { setNotice((error as Error).message); }
    }, [cachedWorkspaceStyle, markCachedSaved, markSaved, refreshDocuments, selectedStyleId, setAnalysis, setValidationState, taskRobot, taskRobotId, workspaceLayout, workspaceStyle, workspaceStyleDirty]);
    const dirty = Boolean(session && (sessionIsDirty(session) || (session.kind === "workspace_layout" && workspaceStyleDirty)));
    const errors = session?.diagnostics.filter((item) => item.severity === "error").length ?? 0;
    const checking = session?.validationState === "pending";
    const create = () => { if (newId.trim()) { createDocument(activeKind, newId.trim()); setNewId(""); setCreating(false); } };
    const title = (kind: DocumentKind) => kind === "workspace_layout" ? "Workspace" : kind[0].toUpperCase() + kind.slice(1);
    return <main className="editor-shell">
        <header className="topbar"><div className="brand"><span className="brand-mark">S</span><span><strong>SwarmAgent</strong><small>Workspace Editor</small></span></div><nav className="mode-tabs">{DOCUMENT_KINDS.map((kind) => <button key={kind} className={activeKind === kind ? "active" : ""} onClick={() => setKind(kind)}>{title(kind)}</button>)}</nav><div className="document-switcher"><span>{title(activeKind)}</span><select value={session?.kind === activeKind ? session.id : ""} onChange={(event) => void openDocument(activeKind, event.target.value)}><option value="">Select document…</option>{documents[activeKind].map((item) => <option key={item.id} value={item.id}>{item.id}</option>)}</select></div><div className="top-actions"><button className="new-button" onClick={() => setCreating(true)}><FilePlus2 size={15} /> New</button><button aria-label="Undo" disabled={!session?.undo.length} onClick={undo}><Undo2 size={16} /></button><button className={`validation-pill ${checking ? "checking" : errors ? "invalid" : "valid"}`}>{checking ? <LoaderCircle className="spin" size={14} /> : errors ? <AlertTriangle size={14} /> : <Check size={14} />}<span>{checking ? "Checking…" : `${errors} errors`}</span></button><button className="save-button" disabled={!dirty || checking || errors > 0} onClick={() => void saveDocument()}><Save size={15} /> Save</button></div></header>
        {notice && <div className="notice"><span>{notice}</span><button onClick={() => setNotice(null)}><X size={14} /></button></div>}
        <div className="editor-body"><Sidebar documents={documents} workspaceLayout={workspaceLayout} workspaceStyle={workspaceStyle} selectedStyleId={selectedStyleId} onStyleChange={setSelectedStyleId} onStyleUpdate={(label, mutator) => selectedStyleId && updateCachedDocument("workspace_style", selectedStyleId, label, mutator)} taskRobot={taskRobot} /><SceneCanvas scene={session?.scene ?? null} taskView={session?.kind === "robot" || session?.kind === "task" ? "robot" : "workspace"} /><Inspector workspaceLayout={workspaceLayout} workspaceStyle={workspaceStyle} onStyleUpdate={(label, mutator) => selectedStyleId && updateCachedDocument("workspace_style", selectedStyleId, label, mutator)} taskRobot={taskRobot} /></div>
        <footer className="bottom-drawer open"><div className="drawer-content"><div className="diagnostics-pane"><h3>Validation</h3>{session?.diagnostics.length ? session.diagnostics.map((item, index) => <p key={`${item.code}:${index}`}><strong>{item.message}</strong><code>{item.jsonPointer || "/"}</code></p>) : <div className="all-clear">No diagnostics</div>}</div><div className="json-pane"><div className="json-title"><span>YAML preview</span></div><pre>{session ? stringify(session.document, { lineWidth: 0 }) : ""}</pre></div></div></footer>
        {creating && <div className="modal-backdrop"><div className="modal"><h2>New {title(activeKind)}</h2><p>Workspace source IDs use <code>workspace_type.source_id</code>.</p><label className="field-stack"><span>Document ID</span><input autoFocus value={newId} onChange={(event) => setNewId(event.target.value)} onKeyDown={(event) => { if (event.key === "Enter") create(); }} /></label><div className="modal-actions"><button onClick={() => setCreating(false)}>Cancel</button><button className="save-button" onClick={create}>Create draft</button></div></div></div>}
    </main>;
}

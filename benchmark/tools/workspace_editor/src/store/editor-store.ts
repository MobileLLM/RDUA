"use client";

import { create } from "zustand";
import { clientValidate, deepClone, newDocument, remapResizedArmConnections, stableEqual } from "@/lib/domain";
import type { DocumentEnvelope, DocumentKind, DocumentSession, EditorScene, JsonObject, RobotHighlight, RobotPreview, Selection, ValidationDiagnostic } from "@/lib/types";

interface EditorState {
  activeKind: DocumentKind;
  activeKey: string | null;
  sessions: Record<string, DocumentSession>;
  selection: Selection;
  drawerOpen: boolean;
  transformMode: "select" | "translate" | "rotate" | "scale";
  snap: boolean;
  gridVisible: boolean;
  robotPreview: RobotPreview | null;
  robotHighlight: RobotHighlight | null;
  setKind: (kind: DocumentKind) => void;
  openEnvelope: (envelope: DocumentEnvelope) => void;
  cacheEnvelope: (envelope: DocumentEnvelope) => void;
  createDocument: (kind: DocumentKind, id: string) => void;
  updateDocument: (label: string, mutator: (draft: JsonObject) => void) => void;
  updateCachedDocument: (kind: DocumentKind, id: string, label: string, mutator: (draft: JsonObject) => void) => void;
  replaceDocument: (document: JsonObject, label?: string) => void;
  undo: () => void;
  redo: () => void;
  markSaved: (envelope: DocumentEnvelope) => void;
  markCachedSaved: (envelope: DocumentEnvelope) => void;
  setDiagnostics: (diagnostics: ValidationDiagnostic[], state?: DocumentSession["validationState"]) => void;
  setScene: (scene: EditorScene | null) => void;
  setAnalysis: (diagnostics: ValidationDiagnostic[], scene: EditorScene | null, state?: DocumentSession["validationState"]) => void;
  setValidationState: (state: DocumentSession["validationState"]) => void;
  setConflict: (conflict: boolean) => void;
  select: (selection: Selection) => void;
  toggleDrawer: () => void;
  setTransformMode: (mode: EditorState["transformMode"]) => void;
  toggleSnap: () => void;
  toggleGrid: () => void;
  setRobotPreview: (preview: RobotPreview | null) => void;
  setRobotHighlight: (highlight: RobotHighlight | null) => void;
}

const keyFor = (kind: DocumentKind, id: string) => `${kind}:${id}`;

function withCurrent(state: EditorState, callback: (session: DocumentSession) => DocumentSession): Partial<EditorState> {
  if (!state.activeKey || !state.sessions[state.activeKey]) return {};
  return { sessions: { ...state.sessions, [state.activeKey]: callback(state.sessions[state.activeKey]) } };
}

export const useEditorStore = create<EditorState>((set) => ({
  activeKind: "workspace_layout",
  activeKey: null,
  sessions: {},
  selection: null,
  drawerOpen: false,
  transformMode: "select",
  snap: false,
  gridVisible: true,
  robotPreview: null,
  robotHighlight: null,
  setKind: (activeKind) => set({ activeKind, selection: null, activeKey: null, robotPreview: null, robotHighlight: null }),
  openEnvelope: (envelope) => set((state) => {
    const key = keyFor(envelope.kind, envelope.id);
    const existing = state.sessions[key];
    return {
      activeKind: envelope.kind,
      activeKey: key,
      selection: null, robotPreview: null, robotHighlight: null,
      sessions: {
        ...state.sessions,
        [key]: existing ?? {
          kind: envelope.kind, id: envelope.id, document: deepClone(envelope.document),
          diskRevision: envelope.revision, savedSnapshot: deepClone(envelope.document), undo: [], redo: [],
          diagnostics: envelope.diagnostics ?? clientValidate(envelope.kind, envelope.document), scene: envelope.scene ?? null, validationState: "pending", conflict: false, isNew: false,
        },
      },
    };
  }),
  cacheEnvelope: (envelope) => set((state) => {
    const key = keyFor(envelope.kind, envelope.id);
    if (state.sessions[key]) return state;
    return { sessions: { ...state.sessions, [key]: {
      kind: envelope.kind, id: envelope.id, document: deepClone(envelope.document),
      diskRevision: envelope.revision, savedSnapshot: deepClone(envelope.document), undo: [], redo: [],
      diagnostics: envelope.diagnostics ?? clientValidate(envelope.kind, envelope.document), scene: envelope.scene ?? null, validationState: "valid", conflict: false, isNew: false,
    } } };
  }),
  createDocument: (kind, id) => set((state) => {
    const key = keyFor(kind, id);
    const document = newDocument(kind, id);
    return {
      activeKind: kind, activeKey: key, selection: null, robotPreview: null, robotHighlight: null,
      sessions: { ...state.sessions, [key]: {
        kind, id, document, diskRevision: null, savedSnapshot: null, undo: [], redo: [],
        diagnostics: clientValidate(kind, document), scene: null, validationState: "pending", conflict: false, isNew: true,
      } },
    };
  }),
  updateDocument: (label, mutator) => set((state) => ({ ...withCurrent(state, (session) => {
    const before = deepClone(session.document);
    const after = deepClone(session.document);
    mutator(after);
    if (session.kind === "robot") remapResizedArmConnections(before, after);
    if (stableEqual(before, after)) return session;
    return { ...session, document: after, undo: [...session.undo, { label, before, after: deepClone(after) }].slice(-100), redo: [], diagnostics: clientValidate(session.kind, after), validationState: "pending" };
  }), robotPreview: null, robotHighlight: null })),
  updateCachedDocument: (kind, id, label, mutator) => set((state) => {
    const key = keyFor(kind, id);
    const session = state.sessions[key];
    if (!session) return state;
    const before = deepClone(session.document);
    const after = deepClone(session.document);
    mutator(after);
    if (stableEqual(before, after)) return state;
    return { sessions: { ...state.sessions, [key]: {
      ...session, document: after, undo: [...session.undo, { label, before, after: deepClone(after) }].slice(-100), redo: [],
      diagnostics: clientValidate(kind, after), validationState: "pending",
    } } };
  }),
  replaceDocument: (document, label = "Recover draft") => set((state) => ({ ...withCurrent(state, (session) => ({
    ...session, document: deepClone(document), undo: [...session.undo, { label, before: deepClone(session.document), after: deepClone(document) }], redo: [], diagnostics: clientValidate(session.kind, document), validationState: "pending",
  })), robotPreview: null, robotHighlight: null })),
  undo: () => set((state) => ({ ...withCurrent(state, (session) => {
    const entry = session.undo.at(-1);
    if (!entry) return session;
    return { ...session, document: deepClone(entry.before), undo: session.undo.slice(0, -1), redo: [entry, ...session.redo], diagnostics: clientValidate(session.kind, entry.before), validationState: "pending" };
  }), robotPreview: null, robotHighlight: null })),
  redo: () => set((state) => ({ ...withCurrent(state, (session) => {
    const entry = session.redo[0];
    if (!entry) return session;
    return { ...session, document: deepClone(entry.after), undo: [...session.undo, entry], redo: session.redo.slice(1), diagnostics: clientValidate(session.kind, entry.after), validationState: "pending" };
  }), robotPreview: null, robotHighlight: null })),
  markSaved: (envelope) => set((state) => ({ ...withCurrent(state, (session) => ({
    ...session, document: deepClone(envelope.document), diskRevision: envelope.revision, savedSnapshot: deepClone(envelope.document), undo: [], redo: [], diagnostics: envelope.diagnostics ?? session.diagnostics, scene: envelope.scene ?? session.scene, conflict: false, isNew: false, validationState: "valid",
  })), robotPreview: null, robotHighlight: null })),
  markCachedSaved: (envelope) => set((state) => {
    const key = keyFor(envelope.kind, envelope.id);
    const session = state.sessions[key];
    if (!session) return state;
    return { sessions: { ...state.sessions, [key]: {
      ...session, document: deepClone(envelope.document), diskRevision: envelope.revision, savedSnapshot: deepClone(envelope.document),
      undo: [], redo: [], diagnostics: envelope.diagnostics ?? session.diagnostics, scene: envelope.scene ?? session.scene,
      conflict: false, isNew: false, validationState: "valid",
    } } };
  }),
  setDiagnostics: (diagnostics, validationState) => set((state) => withCurrent(state, (session) => ({ ...session, diagnostics, validationState: validationState ?? (diagnostics.some((item) => item.severity === "error") ? "invalid" : "valid") }))),
  setScene: (scene) => set((state) => withCurrent(state, (session) => stableEqual(session.scene, scene) ? session : { ...session, scene })),
  setAnalysis: (diagnostics, scene, validationState) => set((state) => withCurrent(state, (session) => {
    const nextState = validationState ?? (diagnostics.some((item) => item.severity === "error") ? "invalid" : "valid");
    const diagnosticsMatch = stableEqual(session.diagnostics, diagnostics);
    const sceneMatch = stableEqual(session.scene, scene);
    if (diagnosticsMatch && sceneMatch && session.validationState === nextState) return session;
    return {
      ...session,
      diagnostics: diagnosticsMatch ? session.diagnostics : diagnostics,
      scene: sceneMatch ? session.scene : scene,
      validationState: nextState,
    };
  })),
  setValidationState: (validationState) => set((state) => withCurrent(state, (session) => ({ ...session, validationState }))),
  setConflict: (conflict) => set((state) => withCurrent(state, (session) => ({ ...session, conflict }))),
  select: (selection) => set((state) => state.robotPreview ? state : { selection }),
  toggleDrawer: () => set((state) => ({ drawerOpen: !state.drawerOpen })),
  setTransformMode: (transformMode) => set({ transformMode }),
  toggleSnap: () => set((state) => ({ snap: !state.snap })),
  toggleGrid: () => set((state) => ({ gridVisible: !state.gridVisible })),
  setRobotPreview: (robotPreview) => set({ robotPreview }),
  setRobotHighlight: (robotHighlight) => set({ robotHighlight }),
}));

export function useActiveSession(): DocumentSession | null {
  return useEditorStore((state) => state.activeKey ? state.sessions[state.activeKey] ?? null : null);
}

export function sessionIsDirty(session: DocumentSession): boolean {
  return session.savedSnapshot === null || !stableEqual(session.document, session.savedSnapshot);
}

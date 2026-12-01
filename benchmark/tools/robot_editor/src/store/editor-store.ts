"use client";

import { create } from "zustand";
import { clientValidate, deepClone, newDocument, remapResizedArmConnections, stableEqual } from "@/lib/domain";
import type { DocumentEnvelope, DocumentSession, EditorScene, JsonObject, RobotHighlight, RobotPreview, Selection, ValidationDiagnostic } from "@/lib/types";

interface EditorState {
  activeKey: string | null;
  sessions: Record<string, DocumentSession>;
  selection: Selection;
  gridVisible: boolean;
  robotPreview: RobotPreview | null;
  robotHighlight: RobotHighlight | null;
  openEnvelope: (envelope: DocumentEnvelope) => void;
  createDocument: (id: string) => void;
  updateDocument: (label: string, mutator: (draft: JsonObject) => void) => void;
  undo: () => void;
  redo: () => void;
  markSaved: (envelope: DocumentEnvelope) => void;
  setAnalysis: (diagnostics: ValidationDiagnostic[], scene: EditorScene | null, state?: DocumentSession["validationState"]) => void;
  activateCached: (id: string) => boolean;
  select: (selection: Selection) => void;
  toggleGrid: () => void;
  setRobotPreview: (preview: RobotPreview | null) => void;
  setRobotHighlight: (highlight: RobotHighlight | null) => void;
}

const keyFor = (id: string) => `robot:${id}`;

function withCurrent(state: EditorState, callback: (session: DocumentSession) => DocumentSession): Partial<EditorState> {
  if (!state.activeKey || !state.sessions[state.activeKey]) return {};
  return { sessions: { ...state.sessions, [state.activeKey]: callback(state.sessions[state.activeKey]) } };
}

export const useEditorStore = create<EditorState>((set, get) => ({
  activeKey: null,
  sessions: {},
  selection: null,
  gridVisible: true,
  robotPreview: null,
  robotHighlight: null,
  activateCached: (id) => {
    const key = keyFor(id);
    if (!get().sessions[key]) return false;
    set({ activeKey: key, selection: null, robotPreview: null, robotHighlight: null });
    return true;
  },
  openEnvelope: (envelope) => set((state) => {
    const key = keyFor(envelope.id);
    const existing = state.sessions[key];
    return {
      activeKey: key,
      selection: null, robotPreview: null, robotHighlight: null,
      sessions: {
        ...state.sessions,
        [key]: existing ?? {
          id: envelope.id, document: deepClone(envelope.document),
          diskRevision: envelope.revision, savedSnapshot: deepClone(envelope.document), undo: [], redo: [],
          diagnostics: envelope.diagnostics ?? clientValidate(envelope.document), scene: envelope.scene ?? null, validationState: "pending", conflict: false, isNew: false,
        },
      },
    };
  }),
  createDocument: (id) => set((state) => {
    const key = keyFor(id);
    const document = newDocument();
    return {
      activeKey: key, selection: null, robotPreview: null, robotHighlight: null,
      sessions: { ...state.sessions, [key]: {
        id, document, diskRevision: null, savedSnapshot: null, undo: [], redo: [],
        diagnostics: clientValidate(document), scene: null, validationState: "pending", conflict: false, isNew: true,
      } },
    };
  }),
  updateDocument: (label, mutator) => set((state) => ({ ...withCurrent(state, (session) => {
    const before = deepClone(session.document);
    const after = deepClone(session.document);
    mutator(after);
    remapResizedArmConnections(before, after);
    if (stableEqual(before, after)) return session;
    return { ...session, document: after, undo: [...session.undo, { label, before, after: deepClone(after) }].slice(-100), redo: [], diagnostics: clientValidate(after), validationState: "pending" };
  }), robotPreview: null, robotHighlight: null })),
  undo: () => set((state) => ({ ...withCurrent(state, (session) => {
    const entry = session.undo.at(-1);
    if (!entry) return session;
    return { ...session, document: deepClone(entry.before), undo: session.undo.slice(0, -1), redo: [entry, ...session.redo], diagnostics: clientValidate(entry.before), validationState: "pending" };
  }), robotPreview: null, robotHighlight: null })),
  redo: () => set((state) => ({ ...withCurrent(state, (session) => {
    const entry = session.redo[0];
    if (!entry) return session;
    return { ...session, document: deepClone(entry.after), undo: [...session.undo, entry], redo: session.redo.slice(1), diagnostics: clientValidate(entry.after), validationState: "pending" };
  }), robotPreview: null, robotHighlight: null })),
  markSaved: (envelope) => set((state) => {
    const key = keyFor(envelope.id);
    const session = state.sessions[key];
    if (!session) return state;
    const snapshot = deepClone(envelope.document);
    const unchanged = stableEqual(session.document, snapshot);
    return { sessions: { ...state.sessions, [key]: {
      ...session, diskRevision: envelope.revision, savedSnapshot: snapshot, conflict: false, isNew: false,
      ...(unchanged ? { undo: [], redo: [], validationState: "valid" } : {}),
    } } };
  }),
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
  select: (selection) => set((state) => state.robotPreview ? state : { selection }),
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

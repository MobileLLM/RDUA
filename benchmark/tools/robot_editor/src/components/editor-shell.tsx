"use client";

import { useEffect, useRef, useState } from "react";
import { AlertTriangle, Check, FilePlus2, LoaderCircle, Save, Undo2, X } from "lucide-react";
import { stringify } from "yaml";
import { api } from "@/lib/api";
import type { DocumentSummary } from "@/lib/types";
import { Inspector } from "./inspector";
import { SceneCanvas } from "./scene-canvas";
import { Sidebar } from "./sidebar";
import { sessionIsDirty, useActiveSession, useEditorStore } from "@/store/editor-store";

export function EditorShell() {
  const session = useActiveSession();
  const { activateCached, openEnvelope, createDocument, undo, markSaved, setAnalysis } = useEditorStore.getState();
  const [robots, setRobots] = useState<DocumentSummary[]>([]);
  const [notice, setNotice] = useState<string | null>(null);
  const [newId, setNewId] = useState("");
  const [newRobotError, setNewRobotError] = useState("");
  const [creating, setCreating] = useState(false);
  const [saving, setSaving] = useState(false);
  const openRequest = useRef(0);
  const id = session?.id;
  const document = session?.document;
  const imported = document?.schema_version === "7.0";

  useEffect(() => {
    const request = ++openRequest.current;
    void api.listDocuments().then(async ({ items }) => {
      if (request !== openRequest.current) return;
      setRobots(items);
      if (items.length && !useEditorStore.getState().activeKey) {
        const envelope = await api.getDocument(items[0].id);
        if (request === openRequest.current) openEnvelope(envelope);
      }
    }).catch((error: Error) => {
      if (request === openRequest.current) setNotice(error.message);
    });
    return () => { openRequest.current++; };
  }, [openEnvelope]);

  useEffect(() => {
    if (!id || !document) return;
    let active = true;
    function isCurrent() {
      const { activeKey, sessions } = useEditorStore.getState();
      const current = activeKey ? sessions[activeKey] : null;
      return active && current?.id === id && current?.document === document;
    }
    const timer = window.setTimeout(async () => {
      try {
        const result = await api.validate(id, document, true);
        if (isCurrent()) setAnalysis(result.diagnostics, result.scene);
      } catch (error) {
        if (isCurrent()) {
          setAnalysis([{ severity: "error", stage: "internal", code: "network_validation_error", message: (error as Error).message, jsonPointer: "" }], null, "invalid");
        }
      }
    }, 350);
    return () => { active = false; window.clearTimeout(timer); };
  }, [id, document, setAnalysis]);

  async function openRobot(robotId: string) {
    const request = ++openRequest.current;
    if (activateCached(robotId)) return;
    try {
      const envelope = await api.getDocument(robotId);
      if (request === openRequest.current) openEnvelope(envelope);
    } catch (error) {
      if (request === openRequest.current) setNotice((error as Error).message);
    }
  }

  async function saveRobot() {
    if (!session || saving) return;
    setSaving(true);
    try {
      markSaved(await api.saveDocument(session.id, session.diskRevision, session.document));
      setNotice(`Saved ${session.id}.`);
      setRobots((await api.listDocuments()).items);
    } catch (error) {
      setNotice((error as Error).message);
    } finally {
      setSaving(false);
    }
  }

  function createRobot() {
    const robotId = newId.trim();
    if (!/^[A-Za-z0-9][A-Za-z0-9_.-]*$/.test(robotId) || robotId.includes("..")) {
      setNewRobotError("Use letters, numbers, underscores, hyphens, or single periods. Start with a letter or number.");
      return;
    }
    if (robots.some((robot) => robot.id === robotId) || Object.values(useEditorStore.getState().sessions).some((robot) => robot.id === robotId)) {
      setNewRobotError(`A robot named ${robotId} already exists.`);
      return;
    }
    openRequest.current++;
    createDocument(robotId);
    setNewId("");
    setCreating(false);
  }

  const errors = session?.diagnostics.filter((item) => item.severity === "error").length ?? 0;
  const checking = session?.validationState === "pending";
  const unsavedRobots = useEditorStore((state) => state.sessions);
  const savedIds = new Set(robots.map((robot) => robot.id));
  const robotIds = [...savedIds, ...Object.values(unsavedRobots).map((robot) => robot.id).filter((robotId) => !savedIds.has(robotId))];
  return <main className="editor-shell">
    <header className="topbar">
      <div className="brand"><span className="brand-mark">S</span><span><strong>SwarmAgent</strong><small>Robot Editor</small></span></div>
      <label className="document-switcher"><span>Robot</span>
        <select value={id ?? ""} onChange={(event) => void openRobot(event.target.value)}>
          <option value="" disabled>Select robot…</option>
          {robotIds.map((robotId) => <option key={robotId} value={robotId}>{robotId}</option>)}
        </select>
      </label>
      <div className="top-actions">
        <button className="new-button" onClick={() => { setNewRobotError(""); setCreating(true); }}><FilePlus2 size={15} /> New</button>
        <button aria-label="Undo" disabled={!session?.undo.length} onClick={undo}><Undo2 size={16} /></button>
        {session && <div className={`validation-pill ${checking ? "checking" : errors ? "invalid" : "valid"}`} role="status">
          {checking ? <LoaderCircle className="spin" size={14} /> : errors ? <AlertTriangle size={14} /> : <Check size={14} />}
          <span>{checking ? "Checking…" : `${errors} errors`}</span>
        </div>}
        <button className="save-button" disabled={!session || !sessionIsDirty(session) || checking || errors > 0 || saving || imported} onClick={() => void saveRobot()}>
          <Save size={15} /> {saving ? "Saving…" : "Save"}
        </button>
      </div>
    </header>
    {notice && <div className="notice"><span>{notice}</span><button aria-label="Dismiss message" onClick={() => setNotice(null)}><X size={14} /></button></div>}
    <div className="editor-body">{imported ? <aside className="left-panel"><div className="empty-state">This robot uses an imported embodiment.</div></aside> : <Sidebar key={`sidebar:${id}`} />}<SceneCanvas scene={session?.scene ?? null} />{imported ? <aside className="right-panel"><div className="empty-inspector">Imported embodiments are read-only in the Robot Editor.</div></aside> : <Inspector key={`inspector:${id}`} />}</div>
    <footer className="bottom-drawer open"><div className="drawer-content">
      <div className="diagnostics-pane"><h3>Validation</h3>
        {session?.diagnostics.length ? session.diagnostics.map((item, index) => <p key={`${item.code}:${index}`}><strong>{item.message}</strong><code>{item.jsonPointer || "/"}</code></p>) : <div className="all-clear">No diagnostics</div>}
      </div>
      <div className="json-pane"><div className="json-title"><span>YAML preview</span></div><pre>{document ? stringify(document, { lineWidth: 0 }) : ""}</pre></div>
    </div></footer>
    {creating && <div className="modal-backdrop"><form className="modal" onSubmit={(event) => { event.preventDefault(); createRobot(); }}>
      <h2>New robot</h2>
      <label className="field-stack"><span>Robot ID</span><input autoFocus required value={newId} onChange={(event) => { setNewRobotError(""); setNewId(event.target.value); }} /></label>
      {newRobotError && <p className="field-error" role="alert">{newRobotError}</p>}
      <div className="modal-actions"><button type="button" onClick={() => setCreating(false)}>Cancel</button><button className="save-button" type="submit">Create draft</button></div>
    </form></div>}
  </main>;
}

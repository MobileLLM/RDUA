import type { DocumentEnvelope, DocumentSummary, EditorScene, JsonObject, ValidationDiagnostic } from "./types";

async function request<T>(url: string, init?: RequestInit): Promise<T> {
  const response = await fetch(url, init);
  const body = await response.json().catch(() => ({}));
  if (!response.ok) throw Object.assign(new Error(body.message ?? `Request failed (${response.status})`), { status: response.status, body });
  return body as T;
}

export const api = {
  listDocuments: () => request<{ items: DocumentSummary[] }>("/api/documents/robot"),
  getDocument: (id: string) => request<DocumentEnvelope>(`/api/documents/robot/${encodeURIComponent(id)}`),
  saveDocument: (id: string, expectedRevision: string | null, document: JsonObject) => request<DocumentEnvelope>(`/api/documents/robot/${encodeURIComponent(id)}`, {
    method: "PUT", headers: { "content-type": "application/json" }, body: JSON.stringify({ expectedRevision, document }),
  }),
  validate: (id: string, document: JsonObject, includeCollisions = false) => request<{ valid: boolean; diagnostics: ValidationDiagnostic[]; scene: EditorScene | null }>("/api/validate/robot", {
    method: "POST", headers: { "content-type": "application/json" }, body: JSON.stringify({ id, document, includeCollisions }),
  }),
};

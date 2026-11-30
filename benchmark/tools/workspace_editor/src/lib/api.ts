import type { AssetManifest, AssetSummary, DocumentEnvelope, DocumentKind, DocumentSummary, EditorScene, JsonObject, ValidationDiagnostic } from "./types";

async function request<T>(url: string, init?: RequestInit): Promise<T> {
  const response = await fetch(url, init);
  const body = await response.json().catch(() => ({}));
  if (!response.ok) throw Object.assign(new Error(body.message ?? `Request failed (${response.status})`), { status: response.status, body });
  return body as T;
}

export const api = {
  listDocuments: (kind: DocumentKind) => request<{ items: DocumentSummary[] }>(`/api/documents/${kind}`),
  getDocument: (kind: DocumentKind, id: string) => request<DocumentEnvelope>(`/api/documents/${kind}/${encodeURIComponent(id)}`),
  saveDocument: (kind: DocumentKind, id: string, expectedRevision: string | null, document: JsonObject) => request<DocumentEnvelope>(`/api/documents/${kind}/${encodeURIComponent(id)}`, {
    method: "PUT", headers: { "content-type": "application/json" }, body: JSON.stringify({ expectedRevision, document }),
  }),
  validate: (kind: DocumentKind, id: string, document: JsonObject, references?: JsonObject, includeCollisions = false) => request<{ valid: boolean; diagnostics: ValidationDiagnostic[]; scene: EditorScene | null }>(`/api/validate/${kind}`, {
    method: "POST", headers: { "content-type": "application/json" }, body: JSON.stringify({ id, document, references, includeCollisions }),
  }),
  listAssets: (query: string, category = "", cursor = "") => request<{ items: AssetSummary[]; nextCursor: string | null }>(`/api/catalog/assets?q=${encodeURIComponent(query)}&category=${encodeURIComponent(category)}&cursor=${encodeURIComponent(cursor)}&limit=40`),
  getAsset: (id: string) => request<AssetManifest>(`/api/catalog/assets/${encodeURIComponent(id)}`),
};

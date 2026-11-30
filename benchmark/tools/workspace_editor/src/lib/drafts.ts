import type { DocumentSession } from "./types";

const DB_NAME = "swarmagent-editor";
const STORE_NAME = "drafts";

function openDatabase(): Promise<IDBDatabase> {
  return new Promise((resolve, reject) => {
    const request = indexedDB.open(DB_NAME, 1);
    request.onupgradeneeded = () => request.result.createObjectStore(STORE_NAME);
    request.onsuccess = () => resolve(request.result);
    request.onerror = () => reject(request.error);
  });
}

export async function writeDraft(session: DocumentSession): Promise<void> {
  const db = await openDatabase();
  const transaction = db.transaction(STORE_NAME, "readwrite");
  transaction.objectStore(STORE_NAME).put({ document: session.document, diskRevision: session.diskRevision, timestamp: Date.now() }, `${session.kind}:${session.id}`);
}

export async function readDraft(kind: string, id: string): Promise<{ document: DocumentSession["document"]; diskRevision: string | null; timestamp: number } | null> {
  const db = await openDatabase();
  return new Promise((resolve, reject) => {
    const request = db.transaction(STORE_NAME).objectStore(STORE_NAME).get(`${kind}:${id}`);
    request.onsuccess = () => resolve(request.result ?? null);
    request.onerror = () => reject(request.error);
  });
}

export async function deleteDraft(kind: string, id: string): Promise<void> {
  const db = await openDatabase();
  db.transaction(STORE_NAME, "readwrite").objectStore(STORE_NAME).delete(`${kind}:${id}`);
}

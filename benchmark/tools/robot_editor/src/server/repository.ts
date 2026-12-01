import { createHash, randomUUID } from "node:crypto";
import { promises as fs } from "node:fs";
import path from "node:path";
import { parse, stringify } from "yaml";
import type { DocumentEnvelope, DocumentSummary, JsonObject } from "@/lib/types";

const ID_PATTERN = /^[A-Za-z0-9][A-Za-z0-9_.-]*$/;
const DOCUMENT_EXTENSIONS = [".yaml", ".yml"] as const;

export function repositoryRoot(): string {
  return path.resolve(process.env.SWARMAGENT_ROOT ?? path.join(process.cwd(), "../.."));
}

export function assertId(value: string): void {
  if (!ID_PATTERN.test(value) || value.includes("..")) throw new ApiError(400, "invalid_document_id", "Document IDs may contain letters, numbers, underscores, hyphens, and periods only.");
}

export class ApiError extends Error {
  constructor(public status: number, public code: string, message: string, public diagnostics?: unknown[]) { super(message); }
}

function digest(bytes: Buffer | string): string {
  return createHash("sha256").update(bytes).digest("hex");
}

/** Return the canonical path used when creating a new YAML document. */
function documentPath(id: string, extension: (typeof DOCUMENT_EXTENSIONS)[number] = DOCUMENT_EXTENSIONS[0]): string {
  assertId(id);
  const root = path.resolve(repositoryRoot(), "byorobotsim/envs/robot");
  const result = path.resolve(root, `${id}${extension}`);
  if (path.dirname(result) !== root) throw new ApiError(400, "path_outside_library", "Document path is outside its library.");
  return result;
}

/** Return the supported YAML document ID encoded by a directory entry. */
function documentId(entry: { isFile(): boolean; name: string }): string | null {
  if (!entry.isFile()) return null;
  const extension = DOCUMENT_EXTENSIONS.find((item) => entry.name.endsWith(item));
  if (!extension) return null;
  const id = entry.name.slice(0, -extension.length);
  return ID_PATTERN.test(id) ? id : null;
}

/** Find an existing document while accepting both common YAML extensions. */
async function existingDocumentPath(id: string): Promise<string> {
  for (const extension of DOCUMENT_EXTENSIONS) {
    const file = documentPath(id, extension);
    try {
      await fs.access(file);
      return file;
    } catch (error) {
      if ((error as NodeJS.ErrnoException).code !== "ENOENT") throw error;
    }
  }
  throw new ApiError(404, "document_not_found", `Robot '${id}' was not found.`);
}

export async function listDocuments(): Promise<DocumentSummary[]> {
  const directory = path.resolve(repositoryRoot(), "byorobotsim/envs/robot");
  const entries = await fs.readdir(directory, { withFileTypes: true });
  const filesById = new Map<string, string>();
  for (const entry of entries) {
    const id = documentId(entry);
    if (!id || (filesById.has(id) && !entry.name.endsWith(".yaml"))) continue;
    filesById.set(id, entry.name);
  }
  const summaries = await Promise.all([...filesById].map(async ([id, name]) => {
    const file = path.join(directory, name);
    const [bytes, stats] = await Promise.all([fs.readFile(file), fs.stat(file)]);
    return { kind: "robot" as const, id, revision: digest(bytes), modifiedAt: stats.mtime.toISOString() };
  }));
  return summaries.sort((a, b) => a.id.localeCompare(b.id));
}

export async function readDocument(id: string): Promise<DocumentEnvelope> {
  const file = await existingDocumentPath(id);
  let bytes: Buffer;
  try { bytes = await fs.readFile(file); } catch (error) {
    if ((error as NodeJS.ErrnoException).code === "ENOENT") throw new ApiError(404, "document_not_found", `Robot '${id}' was not found.`);
    throw error;
  }
  let document: JsonObject;
  try {
    const parsed = parse(bytes.toString("utf8"));
    if (parsed === null || Array.isArray(parsed) || typeof parsed !== "object") throw new TypeError();
    document = parsed as JsonObject;
  } catch { throw new ApiError(422, "invalid_yaml", `Robot '${id}' does not contain a YAML object.`); }
  return { kind: "robot" as const, id, revision: digest(bytes), document };
}

export async function writeDocument(id: string, expectedRevision: string | null, document: JsonObject): Promise<DocumentEnvelope> {
  let file: string;
  try { file = await existingDocumentPath(id); } catch (error) {
    if (!(error instanceof ApiError) || error.code !== "document_not_found") throw error;
    file = documentPath(id);
  }
  let current: Buffer | null = null;
  try { current = await fs.readFile(file); } catch (error) { if ((error as NodeJS.ErrnoException).code !== "ENOENT") throw error; }
  if ((current === null && expectedRevision !== null) || (current !== null && (expectedRevision === null || digest(current) !== expectedRevision))) {
    throw new ApiError(409, "revision_conflict", "The document changed on disk. Reload it before saving.");
  }
  await fs.mkdir(path.dirname(file), { recursive: true });
  const bytes = stringify(document, { lineWidth: 0 });
  const temporary = path.join(path.dirname(file), `.${id}.${randomUUID()}.tmp`);
  const handle = await fs.open(temporary, "wx", 0o644);
  try { await handle.writeFile(bytes, "utf8"); await handle.sync(); } finally { await handle.close(); }
  try { await fs.rename(temporary, file); } catch (error) { await fs.unlink(temporary).catch(() => undefined); throw error; }
  const directory = await fs.open(path.dirname(file), "r");
  try { await directory.sync(); } finally { await directory.close(); }
  return { kind: "robot" as const, id, revision: digest(bytes), document };
}

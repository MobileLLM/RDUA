import { createHash, randomUUID } from "node:crypto";
import { promises as fs } from "node:fs";
import path from "node:path";
import { parse, stringify } from "yaml";
import type { AssetManifest, AssetSummary, DocumentEnvelope, DocumentKind, DocumentSummary, JsonObject } from "@/lib/types";

const ROOTS: Record<DocumentKind, string> = {
    workspace_layout: "byorobotsim/envs/workspace",
    workspace_style: "byorobotsim/envs/workspace",
    robot: "byorobotsim/envs/robot",
    task: "byorobotsim/envs/task",
};
const ID_PATTERN = /^[A-Za-z0-9][A-Za-z0-9_.-]*$/;
const DOCUMENT_EXTENSIONS = [".yaml", ".yml"] as const;

export function repositoryRoot(): string {
  return path.resolve(process.env.SWARMAGENT_ROOT ?? path.join(process.cwd(), "../.."));
}

export function assertKind(value: string): asserts value is DocumentKind {
  if (!(value in ROOTS)) throw new ApiError(404, "unknown_document_kind", `Unknown document kind '${value}'.`);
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
function documentPath(kind: DocumentKind, id: string, extension: (typeof DOCUMENT_EXTENSIONS)[number] = DOCUMENT_EXTENSIONS[0]): string {
  assertId(id);
  if (kind === "workspace_layout" || kind === "workspace_style") {
    const [workspaceType, sourceName] = id.split(".", 2);
    if (!workspaceType || !sourceName || sourceName.includes(".")) throw new ApiError(400, "invalid_workspace_source_id", "Workspace source IDs must use '<workspace_type>.<source_id>'.");
    const root = path.resolve(repositoryRoot(), ROOTS[kind], workspaceType, kind === "workspace_layout" ? "layouts" : "styles");
    return path.join(root, `${sourceName}${extension}`);
  }
  const root = path.resolve(repositoryRoot(), ROOTS[kind]);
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

/** Recursively collect YAML files from a document library without following links. */
async function yamlFiles(directory: string): Promise<string[]> {
  const files: string[] = [];
  for (const entry of await fs.readdir(directory, { withFileTypes: true }).catch(() => [])) {
    const candidate = path.join(directory, entry.name);
    if (entry.isDirectory()) files.push(...await yamlFiles(candidate));
    else if (documentId(entry)) files.push(candidate);
  }
  return files;
}

/** Find an existing document while accepting both common YAML extensions. */
async function existingDocumentPath(kind: DocumentKind, id: string): Promise<string> {
  if (kind === "workspace_layout" || kind === "workspace_style") {
    const [workspaceType] = id.split(".", 1);
    const directory = path.resolve(repositoryRoot(), ROOTS[kind], workspaceType, kind === "workspace_layout" ? "layouts" : "styles");
    for (const extension of DOCUMENT_EXTENSIONS) {
      for (const entry of await fs.readdir(directory, { withFileTypes: true }).catch(() => [])) {
        if (!entry.isFile() || !entry.name.endsWith(extension)) continue;
        const file = path.join(directory, entry.name);
        const parsed = parse(await fs.readFile(file, "utf8"));
        if (parsed && typeof parsed === "object" && !Array.isArray(parsed) && (parsed as JsonObject).id === id) return file;
      }
    }
    throw new ApiError(404, "document_not_found", `${kind} '${id}' was not found.`);
  }
  if (kind === "task") {
    for (const file of await yamlFiles(path.resolve(repositoryRoot(), ROOTS[kind]))) {
      const parsed = parse(await fs.readFile(file, "utf8"));
      if (parsed && typeof parsed === "object" && !Array.isArray(parsed) && (parsed as JsonObject).id === id) return file;
    }
    throw new ApiError(404, "document_not_found", `${kind} '${id}' was not found.`);
  }
  for (const extension of DOCUMENT_EXTENSIONS) {
    const file = documentPath(kind, id, extension);
    try {
      await fs.access(file);
      return file;
    } catch (error) {
      if ((error as NodeJS.ErrnoException).code !== "ENOENT") throw error;
    }
  }
  throw new ApiError(404, "document_not_found", `${kind} '${id}' was not found.`);
}

export async function listDocuments(kind: DocumentKind): Promise<DocumentSummary[]> {
  const directory = path.resolve(repositoryRoot(), ROOTS[kind]);
  if (kind === "workspace_layout" || kind === "workspace_style") {
    const folder = kind === "workspace_layout" ? "layouts" : "styles";
    const workspaceTypes = await fs.readdir(directory, { withFileTypes: true });
    const files = (await Promise.all(workspaceTypes.filter((entry) => entry.isDirectory()).map(async (entry) => {
      const sourceDirectory = path.join(directory, entry.name, folder);
      return (await fs.readdir(sourceDirectory, { withFileTypes: true }).catch(() => [])).filter((item) => documentId(item)).map((item) => path.join(sourceDirectory, item.name));
    }))).flat();
    const summaries = await Promise.all(files.map(async (file) => {
      const [bytes, stats] = await Promise.all([fs.readFile(file), fs.stat(file)]);
      const parsed = parse(bytes.toString("utf8"));
      const id = parsed && typeof parsed === "object" && !Array.isArray(parsed) ? String((parsed as JsonObject).id ?? "") : "";
      if (!ID_PATTERN.test(id)) throw new ApiError(422, "invalid_document_id", `${file} must contain a valid source id.`);
      return { kind, id, revision: digest(bytes), modifiedAt: stats.mtime.toISOString() };
    }));
    return summaries.sort((a, b) => a.id.localeCompare(b.id));
  }
  if (kind === "task") {
    const summaries = await Promise.all((await yamlFiles(directory)).map(async (file) => {
      const [bytes, stats] = await Promise.all([fs.readFile(file), fs.stat(file)]);
      const parsed = parse(bytes.toString("utf8"));
      const id = parsed && typeof parsed === "object" && !Array.isArray(parsed) ? String((parsed as JsonObject).id ?? "") : "";
      if (!ID_PATTERN.test(id)) throw new ApiError(422, "invalid_document_id", `${file} must contain a valid task id.`);
      return { kind, id, revision: digest(bytes), modifiedAt: stats.mtime.toISOString() };
    }));
    return summaries.sort((a, b) => a.id.localeCompare(b.id));
  }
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
    return { kind, id, revision: digest(bytes), modifiedAt: stats.mtime.toISOString() };
  }));
  return summaries.sort((a, b) => a.id.localeCompare(b.id));
}

export async function readDocument(kind: DocumentKind, id: string): Promise<DocumentEnvelope> {
  const file = await existingDocumentPath(kind, id);
  let bytes: Buffer;
  try { bytes = await fs.readFile(file); } catch (error) {
    if ((error as NodeJS.ErrnoException).code === "ENOENT") throw new ApiError(404, "document_not_found", `${kind} '${id}' was not found.`);
    throw error;
  }
  let document: JsonObject;
  try {
    const parsed = parse(bytes.toString("utf8"));
    if (parsed === null || Array.isArray(parsed) || typeof parsed !== "object") throw new TypeError();
    document = parsed as JsonObject;
  } catch { throw new ApiError(422, "invalid_yaml", `${kind} '${id}' does not contain a YAML object.`); }
  return { kind, id, revision: digest(bytes), document };
}

export async function writeDocument(kind: DocumentKind, id: string, expectedRevision: string | null, document: JsonObject): Promise<DocumentEnvelope> {
  let file: string;
  try { file = await existingDocumentPath(kind, id); } catch (error) {
    if (!(error instanceof ApiError) || error.code !== "document_not_found") throw error;
    file = documentPath(kind, id);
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
  return { kind, id, revision: digest(bytes), document };
}

let assetCache: Promise<AssetSummary[]> | null = null;

function semanticLabels(text: string): string[] {
  return [...new Set(text.split(/\s+/).filter(Boolean).filter((token) => !/^link_\d+$/.test(token) && !["fixed", "hinge", "slider", "free", "heavy"].includes(token)))].slice(0, 20);
}

async function loadAssetSummary(id: string): Promise<AssetSummary> {
  assertId(id);
  const directory = path.resolve(repositoryRoot(), "assets/objects", id);
  const [entries, metaText, semanticsText] = await Promise.all([
    fs.readdir(directory, { withFileTypes: true }),
    fs.readFile(path.join(directory, "meta.json"), "utf8").catch(() => "{}"),
    fs.readFile(path.join(directory, "semantics.txt"), "utf8").catch(() => ""),
  ]);
  const meta = JSON.parse(metaText) as Record<string, unknown>;
  const category = String(meta.model_cat ?? "Uncategorized");
  const urdf = entries.find((entry) => entry.isFile() && entry.name.endsWith(".urdf"))?.name ?? null;
  const movableHint = /\b(hinge|slider)\b/i.test(semanticsText);
  const revision = digest(`${metaText}\n${semanticsText}\n${entries.map((entry) => entry.name).sort().join("\n")}`);
  return { id, name: category.replace(/([a-z])([A-Z])/g, "$1 $2"), category, semantics: semanticLabels(semanticsText), hasUrdf: Boolean(urdf), articulated: movableHint, meshCount: 0, manifestRevision: revision };
}

async function loadAsset(id: string): Promise<AssetManifest> {
  assertId(id);
  const directory = path.resolve(repositoryRoot(), "assets/objects", id);
  const entries = await fs.readdir(directory, { withFileTypes: true });
  const metaText = await fs.readFile(path.join(directory, "meta.json"), "utf8").catch(() => "{}");
  const meta = JSON.parse(metaText) as Record<string, unknown>;
  const semanticsText = await fs.readFile(path.join(directory, "semantics.txt"), "utf8").catch(() => "");
  const semantics = semanticLabels(semanticsText);
  const category = String(meta.model_cat ?? "Uncategorized");
  const urdf = entries.find((entry) => entry.isFile() && entry.name.endsWith(".urdf"))?.name ?? null;
  const files = await collectModelFiles(directory);
  const movable = /\b(revolute|prismatic|continuous)\b/i.test(await fs.readFile(path.join(directory, urdf ?? ""), "utf8").catch(() => ""));
  const revision = digest(`${metaText}\n${semanticsText}\n${entries.map((entry) => entry.name).sort().join("\n")}`);
  return { id, name: category.replace(/([a-z])([A-Z])/g, "$1 $2"), category, semantics, hasUrdf: Boolean(urdf), articulated: movable, meshCount: files.length, manifestRevision: revision, urdfFile: urdf ? `/assets/objects/${id}/${urdf}?revision=${revision}` : null, modelFiles: files.map((file) => `/assets/objects/${id}/${file}?revision=${revision}`) };
}

async function collectModelFiles(directory: string): Promise<string[]> {
  const supported = new Set([".obj", ".stl", ".dae", ".glb", ".gltf"]);
  const result: string[] = [];
  const walk = async (current: string, prefix = "") => {
    for (const entry of await fs.readdir(current, { withFileTypes: true }).catch(() => [])) {
      const relative = prefix ? `${prefix}/${entry.name}` : entry.name;
      if (entry.isDirectory() && prefix.split("/").length < 2) await walk(path.join(current, entry.name), relative);
      else if (entry.isFile() && supported.has(path.extname(entry.name).toLowerCase())) result.push(relative);
    }
  };
  await walk(directory);
  return result.sort();
}

async function allAssets(): Promise<AssetSummary[]> {
  if (!assetCache) assetCache = (async () => {
    const root = path.resolve(repositoryRoot(), "assets/objects");
    const entries = await fs.readdir(root, { withFileTypes: true });
    const directories = entries.filter((item) => item.isDirectory() && ID_PATTERN.test(item.name));
    const assets: AssetSummary[] = [];
    for (let index = 0; index < directories.length; index += 64) {
      const page = await Promise.all(directories.slice(index, index + 64).map((entry) => loadAssetSummary(entry.name).catch(() => null)));
      assets.push(...page.filter((item): item is AssetSummary => item !== null));
    }
    return assets.sort((a, b) => a.name.toLowerCase().localeCompare(b.name.toLowerCase()) || a.id.localeCompare(b.id));
  })();
  return assetCache;
}

export async function listAssets(query: string, category: string, cursor: string, limit: number): Promise<{ items: AssetSummary[]; nextCursor: string | null }> {
  const normalized = query.trim().toLowerCase();
  const filtered = (await allAssets()).filter((asset) => (!category || asset.category === category) && (!normalized || [asset.id, asset.name, asset.category, ...asset.semantics].some((value) => value.toLowerCase().includes(normalized))));
  const start = cursor ? Math.max(0, filtered.findIndex((asset) => asset.id === cursor) + 1) : 0;
  const page = filtered.slice(start, start + limit);
  return { items: page, nextCursor: start + limit < filtered.length ? page.at(-1)?.id ?? null : null };
}

export async function getAsset(id: string): Promise<AssetManifest> {
  if (!(await allAssets()).some((item) => item.id === id)) throw new ApiError(404, "asset_not_found", `Asset '${id}' was not found.`);
  return loadAsset(id);
}

export async function readAssetFile(assetId: string, segments: string[]): Promise<{ bytes: Buffer; contentType: string; revisioned: boolean }> {
  assertId(assetId);
  if (segments.length === 0 || segments.some((segment) => !segment || segment === "." || segment === ".." || segment.includes("/") || segment.includes("\\"))) throw new ApiError(400, "invalid_asset_path", "Invalid asset path.");
  const root = path.resolve(repositoryRoot(), "assets/objects", assetId);
  const file = path.resolve(root, ...segments);
  if (!file.startsWith(`${root}${path.sep}`)) throw new ApiError(400, "path_outside_asset", "Asset path is outside its directory.");
  const bytes = await fs.readFile(file).catch((error) => { if ((error as NodeJS.ErrnoException).code === "ENOENT") throw new ApiError(404, "asset_file_not_found", "Asset file was not found."); throw error; });
  const types: Record<string, string> = { ".urdf": "application/xml", ".obj": "text/plain", ".mtl": "text/plain", ".stl": "model/stl", ".dae": "model/vnd.collada+xml", ".glb": "model/gltf-binary", ".gltf": "model/gltf+json", ".png": "image/png", ".jpg": "image/jpeg", ".jpeg": "image/jpeg" };
  return { bytes, contentType: types[path.extname(file).toLowerCase()] ?? "application/octet-stream", revisioned: false };
}

/** Read a texture below the shared texture root without exposing arbitrary files. */
export async function readTextureFile(segments: string[]): Promise<{ bytes: Buffer; contentType: string }> {
  if (segments.length === 0 || segments.some((segment) => !segment || segment === "." || segment === ".." || segment.includes("/") || segment.includes("\\"))) throw new ApiError(400, "invalid_texture_path", "Invalid texture path.");
  const root = path.resolve(repositoryRoot(), "assets/textures");
  const file = path.resolve(root, ...segments);
  if (!file.startsWith(`${root}${path.sep}`)) throw new ApiError(400, "path_outside_texture_library", "Texture path is outside its library.");
  const bytes = await fs.readFile(file).catch((error) => { if ((error as NodeJS.ErrnoException).code === "ENOENT") throw new ApiError(404, "texture_not_found", "Texture file was not found."); throw error; });
  const extension = path.extname(file).toLowerCase();
  const contentType = extension === ".png" ? "image/png" : extension === ".jpg" || extension === ".jpeg" ? "image/jpeg" : extension === ".webp" ? "image/webp" : "application/octet-stream";
  return { bytes, contentType };
}

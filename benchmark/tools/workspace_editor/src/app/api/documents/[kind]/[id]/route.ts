import { NextResponse } from "next/server";
import type { JsonObject } from "@/lib/types";
import { apiError } from "@/server/http";
import { ApiError, assertId, assertKind, readDocument, writeDocument } from "@/server/repository";
import { validateDocument } from "@/server/validation";

export const runtime = "nodejs";
export const dynamic = "force-dynamic";

export async function GET(_request: Request, context: { params: Promise<{ kind: string; id: string }> }) {
  try {
    const { kind, id } = await context.params;
    assertKind(kind); assertId(id);
    const envelope = await readDocument(kind, id);
    const validation = await validateDocument(kind, id, envelope.document);
    return NextResponse.json({ ...envelope, diagnostics: validation.diagnostics, scene: validation.scene });
  } catch (error) { return apiError(error); }
}

export async function PUT(request: Request, context: { params: Promise<{ kind: string; id: string }> }) {
  try {
    const { kind, id } = await context.params;
    assertKind(kind); assertId(id);
    const body = await request.json() as { expectedRevision?: string | null; document?: JsonObject };
    if (!body.document || typeof body.document !== "object" || Array.isArray(body.document)) throw new ApiError(400, "invalid_request", "A document object is required.");
    if ((kind === "task" || kind === "workspace_layout" || kind === "workspace_style") && body.document.id !== id) throw new ApiError(422, "document_id_mismatch", "The document ID must match the selected source.", [{ severity: "error", code: "document_id_mismatch", message: "Document ID and selected source differ.", jsonPointer: "/id" }]);
    const validation = await validateDocument(kind, id, body.document, undefined, true);
    if (!validation.valid) throw new ApiError(422, "validation_failed", "The document has validation errors.", validation.diagnostics);
    return NextResponse.json(await writeDocument(kind, id, body.expectedRevision ?? null, body.document));
  } catch (error) { return apiError(error); }
}

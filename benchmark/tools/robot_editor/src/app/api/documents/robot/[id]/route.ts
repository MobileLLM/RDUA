import { NextResponse } from "next/server";
import type { JsonObject } from "@/lib/types";
import { apiError } from "@/server/http";
import { ApiError, assertId, readDocument, writeDocument } from "@/server/repository";
import { validateDocument } from "@/server/validation";

export const runtime = "nodejs";
export const dynamic = "force-dynamic";

export async function GET(_request: Request, context: { params: Promise<{ id: string }> }) {
  try {
    const { id } = await context.params;
    assertId(id);
    const envelope = await readDocument(id);
    const validation = await validateDocument(id, envelope.document);
    return NextResponse.json({ ...envelope, diagnostics: validation.diagnostics, scene: validation.scene });
  } catch (error) { return apiError(error); }
}

export async function PUT(request: Request, context: { params: Promise<{ id: string }> }) {
  try {
    const { id } = await context.params;
    assertId(id);
    const body = await request.json() as { expectedRevision?: string | null; document?: JsonObject };
    if (!body.document || typeof body.document !== "object" || Array.isArray(body.document)) throw new ApiError(400, "invalid_request", "A document object is required.");
    const validation = await validateDocument(id, body.document, true);
    if (!validation.valid) throw new ApiError(422, "validation_failed", "The document has validation errors.", validation.diagnostics);
    return NextResponse.json(await writeDocument(id, body.expectedRevision ?? null, body.document));
  } catch (error) { return apiError(error); }
}

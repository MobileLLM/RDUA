import { NextResponse } from "next/server";
import type { JsonObject } from "@/lib/types";
import { apiError } from "@/server/http";
import { ApiError, assertId, assertKind } from "@/server/repository";
import { validateDocument } from "@/server/validation";

export const runtime = "nodejs";

export async function POST(request: Request, context: { params: Promise<{ kind: string }> }) {
  try {
    const { kind } = await context.params;
    assertKind(kind);
    const body = await request.json() as { id?: string; document?: JsonObject; references?: JsonObject; includeCollisions?: boolean };
    if (!body.id || !body.document) throw new ApiError(400, "invalid_request", "Document ID and content are required.");
    assertId(body.id);
    return NextResponse.json(await validateDocument(kind, body.id, body.document, body.references, body.includeCollisions === true));
  } catch (error) { return apiError(error); }
}

import { NextResponse } from "next/server";
import type { JsonObject } from "@/lib/types";
import { apiError } from "@/server/http";
import { ApiError, assertId } from "@/server/repository";
import { validateDocument } from "@/server/validation";

export const runtime = "nodejs";

export async function POST(request: Request) {
  try {
    const body = await request.json() as { id?: string; document?: JsonObject; includeCollisions?: boolean };
    if (typeof body.id !== "string" || !body.document || typeof body.document !== "object" || Array.isArray(body.document)) throw new ApiError(400, "invalid_request", "Document ID and content are required.");
    assertId(body.id);
    return NextResponse.json(await validateDocument(body.id, body.document, body.includeCollisions === true));
  } catch (error) { return apiError(error); }
}

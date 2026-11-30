import { NextResponse } from "next/server";
import { apiError } from "@/server/http";
import { assertKind, listDocuments } from "@/server/repository";

export const runtime = "nodejs";
export const dynamic = "force-dynamic";

export async function GET(_request: Request, context: { params: Promise<{ kind: string }> }) {
  try {
    const { kind } = await context.params;
    assertKind(kind);
    return NextResponse.json({ items: await listDocuments(kind) });
  } catch (error) { return apiError(error); }
}

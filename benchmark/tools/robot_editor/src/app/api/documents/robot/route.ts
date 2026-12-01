import { NextResponse } from "next/server";
import { apiError } from "@/server/http";
import { listDocuments } from "@/server/repository";

export const runtime = "nodejs";
export const dynamic = "force-dynamic";

export async function GET() {
  try {
    return NextResponse.json({ items: await listDocuments() });
  } catch (error) { return apiError(error); }
}

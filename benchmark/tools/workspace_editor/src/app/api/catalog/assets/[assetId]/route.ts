import { NextResponse } from "next/server";
import { apiError } from "@/server/http";
import { getAsset } from "@/server/repository";

export const runtime = "nodejs";
export const dynamic = "force-dynamic";

export async function GET(_request: Request, context: { params: Promise<{ assetId: string }> }) {
  try { return NextResponse.json(await getAsset((await context.params).assetId)); }
  catch (error) { return apiError(error); }
}

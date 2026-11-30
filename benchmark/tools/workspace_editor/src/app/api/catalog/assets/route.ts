import { NextResponse } from "next/server";
import { apiError } from "@/server/http";
import { ApiError, listAssets } from "@/server/repository";

export const runtime = "nodejs";
export const dynamic = "force-dynamic";

export async function GET(request: Request) {
  try {
    const url = new URL(request.url);
    const limit = Number(url.searchParams.get("limit") ?? 50);
    if (!Number.isInteger(limit) || limit < 1 || limit > 100) throw new ApiError(400, "invalid_limit", "Asset page limit must be between 1 and 100.");
    return NextResponse.json(await listAssets(url.searchParams.get("q") ?? "", url.searchParams.get("category") ?? "", url.searchParams.get("cursor") ?? "", limit));
  } catch (error) { return apiError(error); }
}

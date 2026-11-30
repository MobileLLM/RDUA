import { apiError } from "@/server/http";
import { readAssetFile } from "@/server/repository";

export const runtime = "nodejs";

export async function GET(request: Request, context: { params: Promise<{ assetId: string; path: string[] }> }) {
  try {
    const { assetId, path } = await context.params;
    const result = await readAssetFile(assetId, path);
    return new Response(new Uint8Array(result.bytes), { headers: { "content-type": result.contentType, "cache-control": new URL(request.url).searchParams.has("revision") ? "public, max-age=31536000, immutable" : "no-cache" } });
  } catch (error) { return apiError(error); }
}

import { apiError } from "@/server/http";
import { readTextureFile } from "@/server/repository";

export const runtime = "nodejs";

/** Serve a workspace material texture from the repository's texture library. */
export async function GET(_request: Request, context: { params: Promise<{ path: string[] }> }) {
  try {
    const { path } = await context.params;
    const result = await readTextureFile(path);
    return new Response(new Uint8Array(result.bytes), { headers: { "content-type": result.contentType, "cache-control": "no-cache" } });
  } catch (error) { return apiError(error); }
}

import { readFile } from "node:fs/promises";
import path from "node:path";
import { NextResponse } from "next/server";
import { repositoryRoot } from "@/server/repository";

export const runtime = "nodejs";

/** Return the browser MIME type for a supported embodiment asset. */
function contentType(file: string): string {
  if (file.endsWith(".obj")) return "text/plain";
  if (file.endsWith(".stl")) return "model/stl";
  return "application/json";
}

/** Serve one embodiment asset while keeping requests inside its profile directory. */
export async function GET(
  _request: Request,
  { params }: { params: Promise<{ embodiment: string; path: string[] }> },
) {
  const { embodiment, path: requested } = await params;
  const root = embodiment === "tools" ? path.resolve(repositoryRoot(), "byorobotsim/tool_profiles")
    : embodiment === "arms" || embodiment === "grippers"
    ? path.resolve(repositoryRoot(), "byorobotsim/embodiments", embodiment)
    : path.resolve(repositoryRoot(), "byorobotsim/embodiments/arms", embodiment);
  const file = path.resolve(root, ...requested);
  if (!file.startsWith(`${root}${path.sep}`)) {
    return new NextResponse("Invalid asset path", { status: 400 });
  }
  try {
    return new NextResponse(await readFile(file), { headers: { "Content-Type": contentType(file) } });
  } catch {
    return new NextResponse("Asset not found", { status: 404 });
  }
}

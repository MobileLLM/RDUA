import { readFile } from "node:fs/promises";
import path from "node:path";
import { NextResponse } from "next/server";
import { repositoryRoot } from "@/server/repository";

export async function GET(
  _request: Request,
  { params }: { params: Promise<{ path: string[] }> },
) {
  const requested = (await params).path;
  const root = path.resolve(repositoryRoot(), "byorobotsim/embodiments/arms/armbot");
  const file = path.resolve(root, ...requested);
  if (!file.startsWith(`${root}${path.sep}`)) {
    return new NextResponse("Invalid asset path", { status: 400 });
  }
  try {
    return new NextResponse(await readFile(file), {
      headers: { "Content-Type": file.endsWith(".obj") ? "text/plain" : "application/json" },
    });
  } catch {
    return new NextResponse("Asset not found", { status: 404 });
  }
}

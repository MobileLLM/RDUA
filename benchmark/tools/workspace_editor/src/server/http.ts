import { NextResponse } from "next/server";
import { ApiError } from "./repository";

export function apiError(error: unknown): NextResponse {
  if (error instanceof ApiError) return NextResponse.json({ code: error.code, message: error.message, diagnostics: error.diagnostics }, { status: error.status });
  console.error(error);
  return NextResponse.json({ code: "internal_error", message: "The local editor API encountered an unexpected error." }, { status: 500 });
}

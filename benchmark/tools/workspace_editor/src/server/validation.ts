import { spawn, type ChildProcessWithoutNullStreams } from "node:child_process";
import path from "node:path";
import type { DocumentKind, EditorScene, JsonObject, ValidationDiagnostic } from "@/lib/types";
import { repositoryRoot } from "./repository";

export interface AnalysisResult {
  valid: boolean;
  diagnostics: ValidationDiagnostic[];
  scene: EditorScene | null;
}

/** Create a safe editor response when the persistent analysis transport fails. */
const failedAnalysis = (code: string, message: string): AnalysisResult => ({ valid: false, diagnostics: [{ severity: "error", stage: "internal", code, message, jsonPointer: "" }], scene: null });

/** Keep one serial Python worker warm so import and mesh-load costs are not paid per draft. */
class PythonAnalysisWorker {
  private child: ChildProcessWithoutNullStreams | null = null;
  private stdout = "";
  private pending: Array<(result: AnalysisResult) => void> = [];

  constructor(private readonly collisionWorker: boolean) {}

  /** Send one analysis request to this worker and resolve its next JSON line. */
  analyze(payload: string, root: string, executable: string, script: string): Promise<AnalysisResult> {
    this.start(root, executable, script);
    return new Promise((resolve) => {
      this.pending.push(resolve);
      this.child?.stdin.write(`${payload}\n`);
    });
  }

  /** Start the worker once and attach line-oriented response handling. */
  private start(root: string, executable: string, script: string): void {
    if (this.child && !this.child.killed) return;
    const child = spawn(executable, [script, "--serve"], { cwd: root, stdio: ["pipe", "pipe", "pipe"] });
    this.child = child;
    this.stdout = "";
    child.stdout.setEncoding("utf8").on("data", (chunk) => this.read(chunk));
    child.stderr.setEncoding("utf8").on("data", (chunk) => console.error(`[workspace-editor ${this.collisionWorker ? "collision" : "analysis"}] ${chunk}`));
    const fail = (message: string) => {
      const pending = this.pending.splice(0);
      this.child = null;
      pending.forEach((resolve) => resolve(failedAnalysis("analysis_worker_error", message)));
    };
    child.on("error", (error) => fail(`Could not start Python analysis: ${error.message}`));
    child.on("close", (code) => fail(`Python analysis worker stopped unexpectedly (${code ?? "unknown"}).`));
  }

  /** Parse complete JSON-line responses in the same order requests were sent. */
  private read(chunk: string): void {
    this.stdout += chunk;
    let newline = this.stdout.indexOf("\n");
    while (newline >= 0) {
      const line = this.stdout.slice(0, newline);
      this.stdout = this.stdout.slice(newline + 1);
      const resolve = this.pending.shift();
      if (resolve && line.trim()) {
        try { resolve(JSON.parse(line) as AnalysisResult); }
        catch { resolve(failedAnalysis("invalid_analysis_response", "Python analysis returned invalid JSON.")); }
      }
      newline = this.stdout.indexOf("\n");
    }
  }
}

const fastWorker = new PythonAnalysisWorker(false);
const collisionWorker = new PythonAnalysisWorker(true);

/** Run backend-authoritative analysis through the warm fast or collision worker. */
export async function validateDocument(kind: DocumentKind, id: string, document: JsonObject, references?: JsonObject, includeCollisions = false): Promise<AnalysisResult> {
  const root = repositoryRoot();
  const executable = process.env.SWARMAGENT_PYTHON ?? path.join(root, ".venv/bin/python");
  const script = path.join(process.cwd(), "server/validate_document.py");
  const payload = JSON.stringify({ root, kind, id, document, references: references ?? {}, includeCollisions });
  return (includeCollisions ? collisionWorker : fastWorker).analyze(payload, root, executable, script);
}

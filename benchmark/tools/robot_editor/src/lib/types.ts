export type JsonPrimitive = string | number | boolean | null;
export type JsonValue = JsonPrimitive | JsonObject | JsonValue[];
export type JsonObject = { [key: string]: JsonValue };
export interface ValidationDiagnostic {
  severity: "error" | "warning";
  stage?: "schema" | "voxel" | "composite" | "pose" | "collision" | "internal";
  code: string;
  message: string;
  jsonPointer: string;
  entityId?: string;
  relatedPointers?: string[];
  details?: JsonObject;
}

export interface EditorSceneNode {
  id: string;
  kind: "box" | "mesh";
  ownerId: string;
  position_m: [number, number, number];
  quaternion_wxyz: [number, number, number, number];
  color_rgba?: [number, number, number, number];
  size_m?: [number, number, number];
  meshPath?: string | null;
  meshScale?: [number, number, number];
  fallbackSize_m?: [number, number, number];
  label: string;
  kinematicId?: string;
  kinematicLinkId?: string;
  localPosition_m?: [number, number, number];
  localQuaternion_wxyz?: [number, number, number, number];
}

export interface EditorSceneKinematicJoint {
  id: string;
  type: "revolute" | "prismatic";
  axis: [number, number, number];
}

export interface EditorSceneKinematicLink {
  id: string;
  parentLinkId?: string;
  position_m?: [number, number, number];
  quaternion_wxyz?: [number, number, number, number];
  joint?: EditorSceneKinematicJoint;
}

export interface EditorSceneKinematics {
  id: string;
  rootLinkId: string;
  rootPosition_m: [number, number, number];
  rootQuaternion_wxyz: [number, number, number, number];
  defaultJointPositionsRad: Record<string, number>;
  links: EditorSceneKinematicLink[];
}

export interface EditorScene {
  version: 1;
  nodes: EditorSceneNode[];
  kinematics?: EditorSceneKinematics[];
}

export interface DocumentSummary {
  kind: "robot";
  id: string;
  revision: string;
  modifiedAt: string;
}

export interface DocumentEnvelope {
  kind: "robot";
  id: string;
  revision: string;
  document: JsonObject;
  diagnostics?: ValidationDiagnostic[];
  scene?: EditorScene | null;
}

export interface HistoryEntry {
  label: string;
  before: JsonObject;
  after: JsonObject;
}

export interface DocumentSession {
  id: string;
  document: JsonObject;
  diskRevision: string | null;
  savedSnapshot: JsonObject | null;
  undo: HistoryEntry[];
  redo: HistoryEntry[];
  diagnostics: ValidationDiagnostic[];
  scene: EditorScene | null;
  validationState: "idle" | "pending" | "valid" | "invalid";
  conflict: boolean;
  isNew: boolean;
}

/** Describe an uncommitted robot topology draft rendered only in the editor canvas. */
export interface RobotPreview {
  document: JsonObject;
  translucentModuleIds: string[];
}

/** Identify a module or a precise local face currently being inspected from a picker. */
export interface RobotHighlight {
  moduleId: string;
  face?: string;
}

export type Selection = { type: "module"; id: string } | null;

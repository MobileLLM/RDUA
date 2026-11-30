export type JsonPrimitive = string | number | boolean | null;
export type JsonValue = JsonPrimitive | JsonObject | JsonValue[];
export type JsonObject = { [key: string]: JsonValue };
/** The editor's persisted document libraries. Workspace sources are split by role. */
export type DocumentKind = "workspace_layout" | "workspace_style" | "robot" | "task";

export interface ValidationDiagnostic {
  severity: "error" | "warning";
  stage?: "schema" | "voxel" | "composite" | "pose" | "mount" | "collision" | "task" | "internal";
  code: string;
  message: string;
  jsonPointer: string;
  entityId?: string;
  relatedPointers?: string[];
  details?: JsonObject;
}

export interface EditorSceneNode {
  id: string;
  kind: "box" | "mesh" | "urdf";
  ownerId: string;
  ownerKind: "entity" | "module";
  position_m: [number, number, number];
  quaternion_wxyz: [number, number, number, number];
  color_rgba?: [number, number, number, number];
  size_m?: [number, number, number];
  meshPath?: string | null;
  meshScale?: [number, number, number];
  assetScale?: [number, number, number];
  texturePath?: string;
  textureRepeat?: [number, number];
  fallbackSize_m?: [number, number, number];
  sourcePath?: string;
  initialJointsRad?: Record<string, number>;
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

export interface EditorSceneRegion {
  id: string;
  mountId: string;
  robotId: string;
  role: "primary" | "secondary";
  entityId: string;
  position_m: [number, number, number];
  quaternion_wxyz: [number, number, number, number];
  kind: "mount";
  mount: string;
}

export interface EditorScene {
  version: 1;
  nodes: EditorSceneNode[];
  regions: EditorSceneRegion[];
  kinematics?: EditorSceneKinematics[];
}

export interface DocumentSummary {
  kind: DocumentKind;
  id: string;
  revision: string;
  modifiedAt: string;
}

export interface DocumentEnvelope {
  kind: DocumentKind;
  id: string;
  revision: string;
  document: JsonObject;
  diagnostics?: ValidationDiagnostic[];
  scene?: EditorScene | null;
}

export interface AssetSummary {
  id: string;
  name: string;
  category: string;
  semantics: string[];
  hasUrdf: boolean;
  articulated: boolean;
  meshCount: number;
  manifestRevision: string;
}

export interface AssetManifest extends AssetSummary {
  urdfFile: string | null;
  modelFiles: string[];
}

export interface HistoryEntry {
  label: string;
  before: JsonObject;
  after: JsonObject;
}

export interface DocumentSession {
  kind: DocumentKind;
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

export type Selection = { type: "entity" | "region" | "module" | "interface" | "mount"; id: string } | null;

export interface WorkspaceEntity extends JsonObject {
  id: string;
  type: "box" | "articulation";
}

export interface RobotModule extends JsonObject {
  id: string;
  type: "arm" | "joint" | string;
}

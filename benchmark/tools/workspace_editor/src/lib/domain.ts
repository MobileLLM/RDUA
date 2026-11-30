import type { DocumentKind, JsonObject, ValidationDiagnostic } from "./types";

export const deepClone = <T>(value: T): T => structuredClone(value);
export const stableEqual = (a: unknown, b: unknown) => JSON.stringify(a) === JSON.stringify(b);
export const ROBOT_GRID_UNIT_M = 0.01;
export const JOINT_PROFILE_SIZES: Record<string, [number, number, number]> = {
  cybergear: [10, 10, 10], robstride03: [11, 11, 11],
};
export const JOINT_PROFILE_TORQUE_NM: Record<string, number> = { cybergear: 4, robstride03: 20 };
export const JOINT_PROFILE_LIMIT_NM: Record<string, number> = { cybergear: 4, robstride03: 12 };

export function uniqueId(base: string, existing: Iterable<string>): string {
  const used = new Set(existing);
  if (!used.has(base)) return base;
  let index = 2;
  while (used.has(`${base}_${index}`)) index += 1;
  return `${base}_${index}`;
}

export function armFaceTokens(size: number[]): string[] {
  return size.length === 3 && size.every((value) => Number.isInteger(value) && value > 0) ? [...faceDirections] : [];
}

/** Move an arm face token to the equivalent exterior cell for a new arm size. */
export function remapArmFaceToken(face: string, size: number[]): string {
  const direction = faceDirection(face);
  return size.length === 3 && faceDirections.includes(direction) ? direction : face;
}

/** Update every connection endpoint on a resized arm to a valid exterior face. */
export function remapArmConnectionEndpoints(connections: JsonObject[], armId: string, size: number[]): void {
  const prefix = `${armId}:`;
  for (const connection of connections) {
    for (const endpoint of ["a", "b"] as const) {
      const reference = String(connection[endpoint] ?? "");
      if (reference.startsWith(prefix)) connection[endpoint] = `${prefix}${remapArmFaceToken(reference.slice(prefix.length), size)}`;
    }
  }
}

/** Keep a reoriented joint's existing connections on matching valid face directions. */
export function remapJointConnectionEndpoints(connections: JsonObject[], joint: JsonObject): void {
  const jointId = String(joint.id);
  const prefix = `${jointId}:`;
  const available = moduleFaceTokens(joint);
  const used = new Set<string>();
  for (const connection of connections) {
    for (const endpoint of ["a", "b"] as const) {
      const reference = String(connection[endpoint] ?? "");
      if (!reference.startsWith(prefix)) continue;
      const localFace = reference.slice(prefix.length);
      const matchingFace = available.find((face) => faceDirection(face) === faceDirection(localFace) && !used.has(face));
      if (matchingFace) {
        connection[endpoint] = `${prefix}${matchingFace}`;
        used.add(matchingFace);
      }
    }
  }
}

/** Keep resized arm attachments on their equivalent valid exterior cells. */
export function remapResizedArmConnections(before: JsonObject, document: JsonObject): void {
  const previousModules = (robotTopology(before).modules as JsonObject[] | undefined) ?? [];
  const modules = (robotTopology(document).modules as JsonObject[] | undefined) ?? [];
  const connections = (robotTopology(document).connections as JsonObject[] | undefined) ?? [];
  for (const module of modules) {
    if (module.type !== "arm") continue;
    const previous = previousModules.find((item) => item.id === module.id);
    const previousSize = previous?.size_units as number[] | undefined;
    const size = module.size_units as number[] | undefined;
    if (!previousSize || !size || stableEqual(previousSize, size)) continue;
    remapArmConnectionEndpoints(connections, String(module.id), size);
  }
}

const faceDirections = ["+x", "-x", "+y", "-y", "+z", "-z"];
/** Return the canonical face direction opposite the supplied signed axis. */
export const oppositeFace = (face: string) => `${face.startsWith("+") ? "-" : "+"}${face.slice(1)}`;

export function jointFaceTokens(_rotationFace: string): string[] {
  return [...faceDirections];
}

export function moduleFaceTokens(module: JsonObject): string[] {
  return module.type === "arm" ? armFaceTokens((module.size_units as number[] | undefined) ?? [1, 1, 1]) : module.type === "joint" ? jointFaceTokens(String(module.rotation_face ?? "+x")) : module.type === "tool" && faceDirections.includes(String(module.mount_face ?? "")) ? [String(module.mount_face)] : [];
}

export function moduleIdFromFace(face: string): string {
  return face.split(":", 1)[0] ?? "";
}

/** Return the signed axis portion of a module face token or endpoint reference. */
export function faceDirection(face: string): string {
  const parts = face.split(":", 2);
  return parts[0]?.startsWith("+") || parts[0]?.startsWith("-") ? parts[0] : parts[1] ?? "";
}

/** Combine a module ID and its local face token into a persisted endpoint reference. */
export function moduleFaceReference(moduleId: string, face: string): string {
  return `${moduleId}:${face}`;
}

/** Rename a robot module and update every ID-based reference in its document. */
export function renameRobotModule(document: JsonObject, oldId: string, newId: string): boolean {
  const topology = robotTopology(document);
  const modules = (topology.modules as JsonObject[] | undefined) ?? [];
  const target = modules.find((module) => String(module.id) === oldId);
  if (!target || !newId || oldId === newId || modules.some((module) => module !== target && String(module.id) === newId)) return false;

  const remapEndpoint = (reference: unknown) => {
    const endpoint = String(reference ?? "");
    return moduleIdFromFace(endpoint) === oldId ? `${newId}:${endpoint.slice(oldId.length + 1)}` : endpoint;
  };

  target.id = newId;
  for (const connection of (topology.connections as JsonObject[] | undefined) ?? []) {
    connection.a = remapEndpoint(connection.a);
    connection.b = remapEndpoint(connection.b);
  }
  if (document.root_module === oldId) document.root_module = newId;
  const pose = document.initial_pose_rad as JsonObject | undefined;
  if (pose && Object.prototype.hasOwnProperty.call(pose, oldId)) {
    pose[newId] = pose[oldId];
    delete pose[oldId];
  }
  for (const camera of (document.cameras as JsonObject[] | undefined) ?? []) {
    const mount = camera.mount as JsonObject | undefined;
    if (mount?.module === oldId) mount.module = newId;
  }
  return true;
}

export interface RobotAssemblyItem {
  id: string;
  module: JsonObject;
  depth: number;
  parentId: string | null;
}

/** Return modules in stable parent-first assembly order derived from directed connections. */
export function robotAssemblyItems(document: JsonObject): RobotAssemblyItem[] {
  const topology = robotTopology(document);
  const modules = (topology.modules as JsonObject[] | undefined) ?? [];
  const connections = (topology.connections as JsonObject[] | undefined) ?? [];
  const modulesById = new Map(modules.map((module) => [String(module.id), module]));
  const children = new Map<string, string[]>();
  const parentById = new Map<string, string>();
  for (const connection of connections) {
    const parentId = moduleIdFromFace(String(connection.a));
    const childId = moduleIdFromFace(String(connection.b));
    if (!modulesById.has(parentId) || !modulesById.has(childId) || parentId === childId || parentById.has(childId)) continue;
    children.set(parentId, [...(children.get(parentId) ?? []), childId]);
    parentById.set(childId, parentId);
  }
  const items: RobotAssemblyItem[] = [];
  const visited = new Set<string>();
  const visit = (id: string, depth: number, parentId: string | null) => {
    if (visited.has(id)) return;
    const module = modulesById.get(id);
    if (!module) return;
    visited.add(id);
    items.push({ id, module, depth, parentId });
    for (const childId of children.get(id) ?? []) visit(childId, depth + 1, id);
  };
  for (const module of modules) {
    const id = String(module.id);
    if (!parentById.has(id)) visit(id, 0, null);
  }
  for (const module of modules) visit(String(module.id), 0, null);
  return items;
}

/** Return a module and every descendant reachable through directed assembly connections. */
export function robotSubtreeIds(document: JsonObject, moduleId: string): Set<string> {
  const topology = robotTopology(document);
  const connections = (topology.connections as JsonObject[] | undefined) ?? [];
  const subtree = new Set([moduleId]);
  let changed = true;
  while (changed) {
    changed = false;
    for (const connection of connections) {
      const parentId = moduleIdFromFace(String(connection.a));
      const childId = moduleIdFromFace(String(connection.b));
      if (subtree.has(parentId) && !subtree.has(childId)) {
        subtree.add(childId);
        changed = true;
      }
    }
  }
  return subtree;
}

/** Return the directed incoming connection for a module, when one is present. */
export function robotIncomingConnection(document: JsonObject, moduleId: string): JsonObject | null {
  const connections = (robotTopology(document).connections as JsonObject[] | undefined) ?? [];
  return connections.find((connection) => moduleIdFromFace(String(connection.b)) === moduleId) ?? null;
}

export function rootModuleId(robot: JsonObject): string | null {
  const topology = robotTopology(robot);
  const modules = (topology.modules as JsonObject[] | undefined) ?? [];
  const children = new Set(((topology.connections as JsonObject[] | undefined) ?? []).map((connection) => moduleIdFromFace(String(connection.b))));
  return String(modules.find((module) => !children.has(String(module.id)))?.id ?? modules[0]?.id ?? "") || null;
}

/** Return the top-level modular robot topology declared by the current schema. */
export function robotTopology(document: JsonObject): JsonObject {
  return document;
}

export function faceFootprintFits(regionSize: number[], offset: number[], footprint = 0.1): boolean {
  if (regionSize.length !== 2 || offset.length !== 2) return false;
  const projectedHalf = 0.5 * footprint;
  return Math.abs(offset[0]) + projectedHalf <= regionSize[0] / 2 + 1e-9 && Math.abs(offset[1]) + projectedHalf <= regionSize[1] / 2 + 1e-9;
}

export function workspaceTypeFromSourceId(id: string): string {
  return id.split(".", 1)[0] ?? "";
}

/** Return a starter document for one of the current persisted source formats. */
export function newDocument(kind: DocumentKind, id: string): JsonObject {
  const workspaceType = workspaceTypeFromSourceId(id);
  if (kind === "workspace_layout") return {
    $schema: "../../../../schemas/workspace.layout.schema.yaml", schema_version: "2.0", id,
    description: "Describe this workspace layout.", workspace_type: workspaceType,
    layout: { ground: { id: "ground", style_key: "ground", size_m: [4, 4, 0.1], pose: { position_m: [0, 0, -0.05] } } },
    fixtures: [], regions: [],
  };
  if (kind === "workspace_style") return {
    $schema: "../../../../schemas/workspace.style.schema.yaml", schema_version: "2.0", id,
    description: "Describe this workspace style.", workspace_type: workspaceType,
    styles: { ground: { color_rgba: [0.25, 0.28, 0.32, 1] } },
  };
  if (kind === "robot") return {
    $schema: "../../schemas/robot.embodiment.schema.yaml", schema_version: "6.0", grid_unit: ROBOT_GRID_UNIT_M,
    modules: [], connections: [],
  };
  return {
    $schema: "../../schemas/task.schema.yaml", schema_version: "2.1", id,
    workspace_type: "", language: { canonical: "Describe the task." },
    robot: {}, scenario: { objects: [] },
  };
}

export function clientValidate(kind: DocumentKind, document: JsonObject): ValidationDiagnostic[] {
  const diagnostics: ValidationDiagnostic[] = [];
  const error = (code: string, message: string, jsonPointer: string, entityId?: string) => diagnostics.push({ severity: "error", code, message, jsonPointer, entityId });
  if (kind === "workspace_layout") {
    const layout = (document.layout as JsonObject | undefined) ?? {};
    const entities = [layout.ground, ...((layout.floor_sections as JsonObject[] | undefined) ?? []), ...((layout.walls as JsonObject[] | undefined) ?? []), ...((layout.ceiling_sections as JsonObject[] | undefined) ?? []), ...((document.fixtures as JsonObject[] | undefined) ?? [])].filter((item): item is JsonObject => Boolean(item));
    const ids = new Set<string>();
    entities.forEach((entity, index) => {
      const id = String(entity.id ?? "");
      if (!id) error("required_id", "Entity ID is required.", `/entities/${index}/id`);
      else if (ids.has(id)) error("duplicate_id", `Duplicate entity ID '${id}'.`, `/entities/${index}/id`, id);
      ids.add(id);
      if (((entity.size_m as number[] | undefined) ?? []).some((value) => value <= 0)) error("invalid_size", "Box dimensions must be positive.", `/layout/${index}/size_m`, id);
    });
  }
  if (kind === "robot") {
    const topology = robotTopology(document);
    if (Number(document.grid_unit) !== ROBOT_GRID_UNIT_M) error("invalid_grid_unit", "Robot grid_unit must be 0.01 m.", "/grid_unit");
    const modules = (topology.modules as JsonObject[] | undefined) ?? [];
    const ids = new Set<string>();
    modules.forEach((module, index) => {
      const id = String(module.id ?? "");
      if (ids.has(id)) error("duplicate_id", `Duplicate module ID '${id}'.`, `/modules/${index}/id`, id);
      ids.add(id);
      if (module.type !== "arm" && module.type !== "joint" && module.type !== "tool") error("forbidden_module_type", `Module '${id}' uses forbidden type '${module.type}'.`, `/modules/${index}/type`, id);
      if (module.type === "arm") {
        const size = (module.size_units as number[] | undefined) ?? [];
        const cubeSize = module.size ?? 10;
        if (typeof cubeSize !== "number" || !Number.isFinite(cubeSize) || cubeSize !== 10) error("invalid_cube_size", "Cube size must be exactly 10 centimetres.", `/modules/${index}/size`, id);
        if (size.length !== 3 || size.some((value) => !Number.isInteger(value) || value <= 0)) error("invalid_arm_size", "Arm size_units must contain three positive integer cube counts.", `/modules/${index}/size_units`, id);
      }
      if (module.type === "joint") {
        if (!faceDirections.includes(String(module.rotation_face ?? ""))) error("invalid_rotation_face", `Joint '${id}' must specify a canonical rotation face.`, `/modules/${index}/rotation_face`, id);
        if (!JOINT_PROFILE_SIZES[String(module.profile ?? "")]) error("invalid_joint_profile", `Joint '${id}' must select a known profile.`, `/modules/${index}/profile`, id);
      }
      if (module.type === "tool") {
        if (!["parallel_gripper", "polish_pad"].includes(String(module.profile ?? ""))) error("invalid_tool_profile", `Tool '${id}' must specify a profile.`, `/modules/${index}/profile`, id);
        if (!faceDirections.includes(String(module.mount_face ?? ""))) error("invalid_tool_mount_face", `Tool '${id}' must specify a canonical mount face.`, `/modules/${index}/mount_face`, id);
        if (!Number.isFinite(Number(module.mount_twist_deg ?? 0))) error("invalid_tool_mount_twist", `Tool '${id}' must specify a finite mount twist.`, `/modules/${index}/mount_twist_deg`, id);
      }
      ["kp", "damping", "armature", "max_torque", "torque_kp", "torque_kd"].forEach((field) => {
        if (field in module) error("controller_override", `Joint controller field '${field}' must inherit shared CyberGear defaults.`, `/modules/${index}/${field}`, id);
      });
    });
    if (modules.length === 0) error("empty_robot", "Add an arm or revolute joint to start the robot.", "/modules");
    const connections = (topology.connections as JsonObject[] | undefined) ?? [];
    if (modules.length > 0 && connections.length !== modules.length - 1) error("disconnected_topology", "Robot modules must form one connected tree.", "/connections");
    modules.filter((module) => module.type === "tool").forEach((module, index) => {
      const id = String(module.id);
      const incomingConnections = connections.filter((connection) => moduleIdFromFace(String(connection.b)) === id);
      const incoming = incomingConnections.length;
      const outgoing = connections.filter((connection) => moduleIdFromFace(String(connection.a)) === id).length;
      if (incoming !== 1 || outgoing !== 0) error("tool_not_terminal", `Tool '${id}' must have exactly one incoming connection and no outgoing connections.`, `/modules/${index}`, id);
      if (incomingConnections.some((connection) => String(connection.b) !== `${id}:${module.mount_face}`)) error("invalid_tool_connection_face", `Tool '${id}' can connect only through '${module.mount_face}'.`, "/connections", id);
    });
  }
  if (kind === "task") {
    if (!String(document.id ?? "").trim()) error("required_id", "Task ID is required.", "/id");
    if (!String(document.workspace_type ?? "").trim()) error("required_workspace_type", "Choose a workspace type.", "/workspace_type");
    if (!document.robot || Object.keys(document.robot as JsonObject).length === 0) error("required_robot", "Choose a robot instance.", "/robot");
    Object.entries((document.robot as JsonObject | undefined) ?? {}).forEach(([robotId, rawChoice]) => {
      const choice = rawChoice as JsonObject;
      Object.entries((choice.mounts as JsonObject | undefined) ?? {}).forEach(([mountId, rawBinding]) => {
        const binding = rawBinding as JsonObject;
        if (!String(binding.robot_face ?? "")) error("required_robot_face", "Choose a robot mount face.", `/robot/${robotId}/mounts/${mountId}/robot_face`);
        if (!String(binding.mount ?? "")) error("required_mount", "Choose a workspace mount frame.", `/robot/${robotId}/mounts/${mountId}/mount`);
      });
    });
  }
  return diagnostics;
}

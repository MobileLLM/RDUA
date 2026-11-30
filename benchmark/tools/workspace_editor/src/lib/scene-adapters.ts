import type { JsonObject } from "./types";
import { JOINT_PROFILE_SIZES, ROBOT_GRID_UNIT_M } from "./domain";

export interface SceneBox {
  id: string;
  kind: "box" | "articulation" | "module";
  position: [number, number, number];
  quaternion: [number, number, number, number];
  size: [number, number, number];
  scale: [number, number, number];
  color: string;
  label: string;
  assetUrl?: string;
  initialJointsRad?: Record<string, number>;
  jointAngleRad?: number;
}

export interface SceneRegion {
  id: string;
  entityId: string;
  position: [number, number, number];
  quaternion: [number, number, number, number];
  size: [number, number];
}

const vec3 = (value: unknown, fallback: [number, number, number]): [number, number, number] => Array.isArray(value) && value.length === 3 ? [Number(value[0]), Number(value[1]), Number(value[2])] : fallback;
const quat = (value: unknown): [number, number, number, number] => Array.isArray(value) && value.length === 4 ? [Number(value[1]), Number(value[2]), Number(value[3]), Number(value[0])] : [0, 0, 0, 1];

function encodedAssetUrl(assetPath: string): string {
  const encodedPath = assetPath.split("/").filter(Boolean).map(encodeURIComponent).join("/");
  return `/assets/objects/${encodedPath}`;
}

export function articulationAssetUrl(entity: JsonObject): string | undefined {
  const asset = entity.asset as JsonObject | undefined;
  if (!asset) return undefined;
  const rawPath = typeof asset.path === "string" ? asset.path.replace(/\\/g, "/") : "";
  const match = rawPath.match(/(?:^|\/)assets\/objects\/(.+)$/);
  if (match) return encodedAssetUrl(match[1]);
  if (asset.model_id !== undefined) return encodedAssetUrl(`partnet/${String(asset.model_id)}/mobility.urdf`);
  return undefined;
}

function rgbaToColor(value: unknown): string {
  if (!Array.isArray(value) || value.length < 3) return "#8a95a5";
  return `#${value.slice(0, 3).map((channel) => Math.max(0, Math.min(255, Math.round(Number(channel) * 255))).toString(16).padStart(2, "0")).join("")}`;
}

export function workspaceToScene(document: JsonObject): { objects: SceneBox[]; regions: SceneRegion[] } {
  const objects = ((document.entities as JsonObject[] | undefined) ?? []).map((entity): SceneBox => {
    const pose = (entity.pose as JsonObject | undefined) ?? {};
    const articulation = entity.type === "articulation";
    const scale = Number(entity.scale ?? 1);
    return {
      id: String(entity.id), kind: articulation ? "articulation" : "box", position: vec3(pose.position_m, [0, 0, 0]), quaternion: quat(pose.quaternion_wxyz),
      size: articulation ? [1, 1, 1] : vec3(entity.size_m, [1, 1, 1]), scale: articulation ? [scale, scale, scale] : [1, 1, 1],
      color: articulation ? "#65758b" : rgbaToColor((entity.appearance as JsonObject | undefined)?.color_rgba), label: String(entity.id),
      assetUrl: articulation ? articulationAssetUrl(entity) : undefined,
      initialJointsRad: articulation ? Object.fromEntries(Object.entries((entity.initial_joints_rad as JsonObject | undefined) ?? {}).map(([name, value]) => [name, Number(value)])) : undefined,
    };
  });
  return { objects, regions: [] };
}

function rgbToHex(r: number, g: number, b: number): string {
  return `#${[r, g, b].map(v => Math.round(v * 255).toString(16).padStart(2, '0')).join('')}`;
}

const ARM_COLOR = rgbToHex(0.92, 0.93, 0.94); // #ebedef
const JOINT_COLOR = rgbToHex(0.44, 0.47, 0.51); // #707882
const BLOCK_UNIT = ROBOT_GRID_UNIT_M;
type Vec3 = [number, number, number];
type Quaternion = [number, number, number, number];
type SceneTransform = { position: Vec3; quaternion: Quaternion };

const IDENTITY_QUATERNION: Quaternion = [0, 0, 0, 1];
const FLIP_X_QUATERNION: Quaternion = [1, 0, 0, 0];

/** Multiply two XYZW quaternions. */
function multiplyQuat(a: Quaternion, b: Quaternion): Quaternion {
  return [
    a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
    a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
    a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
    a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
  ];
}

/** Return the inverse of a normalized XYZW quaternion. */
function invertQuat(value: Quaternion): Quaternion {
  return [-value[0], -value[1], -value[2], value[3]];
}

/** Rotate a vector by an XYZW quaternion. */
function rotateVector(value: Vec3, rotation: Quaternion): Vec3 {
  const t: Vec3 = [
    2 * (rotation[1] * value[2] - rotation[2] * value[1]),
    2 * (rotation[2] * value[0] - rotation[0] * value[2]),
    2 * (rotation[0] * value[1] - rotation[1] * value[0]),
  ];
  return [
    value[0] + rotation[3] * t[0] + rotation[1] * t[2] - rotation[2] * t[1],
    value[1] + rotation[3] * t[1] + rotation[2] * t[0] - rotation[0] * t[2],
    value[2] + rotation[3] * t[2] + rotation[0] * t[1] - rotation[1] * t[0],
  ];
}

/** Compose a child transform beneath a parent transform. */
function composeTransform(parent: SceneTransform, child: SceneTransform): SceneTransform {
  const offset = rotateVector(child.position, parent.quaternion);
  return {
    position: [parent.position[0] + offset[0], parent.position[1] + offset[1], parent.position[2] + offset[2]],
    quaternion: multiplyQuat(parent.quaternion, child.quaternion),
  };
}

/** Return the canonical quaternion whose local +Z points out of a named face. */
function faceQuaternion(face: string): Quaternion {
  if (face === "+z") return IDENTITY_QUATERNION;
  if (face === "-z") return [1, 0, 0, 0];
  if (face === "+x") return [0, Math.SQRT1_2, 0, Math.SQRT1_2];
  if (face === "-x") return [0, -Math.SQRT1_2, 0, Math.SQRT1_2];
  if (face === "+y") return [-Math.SQRT1_2, 0, 0, Math.SQRT1_2];
  return [Math.SQRT1_2, 0, 0, Math.SQRT1_2];
}

/** Return the signed local axis associated with a joint hinge or face. */
function faceNormal(face: string): Vec3 {
  if (face === "+x") return [1, 0, 0];
  if (face === "-x") return [-1, 0, 0];
  if (face === "+y") return [0, 1, 0];
  if (face === "-y") return [0, -1, 0];
  if (face === "+z") return [0, 0, 1];
  return [0, 0, -1];
}

/** Return the physical actuator axis for a positive command around a joint face. */
function jointCommandAxis(rotationFace: string): Vec3 {
  return faceNormal(rotationFace);
}

/** Orient a joint profile's canonical +Z dimensions along its rotating face. */
function jointProfileSize(module: JsonObject): Vec3 {
  const [widthX, widthY, length] = JOINT_PROFILE_SIZES[String(module.profile ?? "cybergear")] ?? JOINT_PROFILE_SIZES.cybergear;
  const axis = String(module.rotation_face ?? "+x").slice(-1);
  if (axis === "x") return [length, widthY, widthX];
  if (axis === "y") return [widthX, length, widthY];
  return [widthX, widthY, length];
}

/** Return the XYZW rotation around an axis by the requested radian angle. */
function axisAngleQuaternion(axis: Vec3, angle: number): Quaternion {
  const half = angle / 2;
  const scale = Math.sin(half);
  return [axis[0] * scale, axis[1] * scale, axis[2] * scale, Math.cos(half)];
}

interface ModuleFacePose {
  position: Vec3;
  quaternion: Quaternion;
  frame: "root" | "moving";
}

/** Return the simulator-equivalent local pose and frame for one module face. */
function moduleFacePose(faceToken: string, module: JsonObject): ModuleFacePose {
  const parts = faceToken.split(':');
  const direction = parts[1] ?? "+z";

  if (module.type === "arm") {
    const cubeSize = Number(module.size ?? 10);
    const sizeUnits = vec3(module.size_units, [1, 1, 1]).map((count) => count * cubeSize) as Vec3;
    const halfSize: Vec3 = [
      sizeUnits[0] * BLOCK_UNIT / 2,
      sizeUnits[1] * BLOCK_UNIT / 2,
      sizeUnits[2] * BLOCK_UNIT / 2,
    ];
    if (parts.length === 2) {
      const normal = faceNormal(direction);
      return {
        position: normal.map((value, index) => value ? value * halfSize[index] : -halfSize[index] + cubeSize * BLOCK_UNIT / 2) as Vec3,
        quaternion: faceQuaternion(direction), frame: "root",
      };
    }
    const xIndex = Number(parts[2] ?? 0);
    const yIndex = Number(parts[3] ?? 0);
    const zIndex = Number(parts[4] ?? 0);
    const cellCenter = (index: number, cells: number) => (-cells / 2 + index * cubeSize + cubeSize / 2) * BLOCK_UNIT;

    switch (direction) {
      case "+x": return { position: [halfSize[0], cellCenter(yIndex, sizeUnits[1]), cellCenter(zIndex, sizeUnits[2])], quaternion: faceQuaternion(direction), frame: "root" };
      case "-x": return { position: [-halfSize[0], cellCenter(yIndex, sizeUnits[1]), cellCenter(zIndex, sizeUnits[2])], quaternion: faceQuaternion(direction), frame: "root" };
      case "+y": return { position: [cellCenter(xIndex, sizeUnits[0]), halfSize[1], cellCenter(zIndex, sizeUnits[2])], quaternion: faceQuaternion(direction), frame: "root" };
      case "-y": return { position: [cellCenter(xIndex, sizeUnits[0]), -halfSize[1], cellCenter(zIndex, sizeUnits[2])], quaternion: faceQuaternion(direction), frame: "root" };
      case "+z": return { position: [cellCenter(xIndex, sizeUnits[0]), cellCenter(yIndex, sizeUnits[1]), halfSize[2]], quaternion: faceQuaternion(direction), frame: "root" };
      default: return { position: [cellCenter(xIndex, sizeUnits[0]), cellCenter(yIndex, sizeUnits[1]), -halfSize[2]], quaternion: faceQuaternion(direction), frame: "root" };
    }
  }

  if (module.type === "joint") {
    const sizeUnits = jointProfileSize(module);
    const halfSize = sizeUnits.map((value) => value * BLOCK_UNIT / 2) as Vec3;
    const normal = faceNormal(direction);
    return {
      position: [
        halfSize[0] * normal[0],
        halfSize[1] * normal[1],
        halfSize[2] * normal[2],
      ],
      quaternion: faceQuaternion(direction),
      frame: direction === String(module.rotation_face ?? "+x") ? "moving" : "root",
    };
  }

  const normal = faceNormal(direction);
  return { position: [0.05 * normal[0], 0.05 * normal[1], 0.05 * normal[2]], quaternion: faceQuaternion(direction), frame: "root" };
}

/** Merge robot defaults and optional task overrides into finite display angles. */
function resolvedJointPose(document: JsonObject, overrides?: JsonObject): Record<string, number> {
  const merged = { ...((document.initial_pose_rad as JsonObject | undefined) ?? {}), ...(overrides ?? {}) };
  return Object.fromEntries(Object.entries(merged).flatMap(([jointId, value]) => {
    const angle = Number(value);
    return Number.isFinite(angle) ? [[jointId, angle]] : [];
  }));
}

export function robotToScene(document: JsonObject, poseOverrides?: JsonObject): { objects: SceneBox[]; regions: SceneRegion[] } {
  const modules = (document.modules as JsonObject[] | undefined) ?? [];
  const connections = (document.connections as JsonObject[] | undefined) ?? [];
  const targets = resolvedJointPose(document, poseOverrides);
  const moduleById = new Map(modules.map((module) => [String(module.id), module]));
  const moduleIds = modules.map(m => String(m.id));
  const children = new Set(connections.map((connection) => String(connection.b).split(":", 1)[0]));
  const root = String(document.root_module ?? moduleIds.find((id) => !children.has(id)) ?? moduleIds[0] ?? "");
  const adjacent = new Map<string, { a: string; b: string }[]>();
  connections.forEach((connection) => {
    const edge = { a: String(connection.a), b: String(connection.b) };
    const aId = edge.a.split(":", 1)[0];
    const bId = edge.b.split(":", 1)[0];
    adjacent.set(aId, [...(adjacent.get(aId) ?? []), edge]);
    adjacent.set(bId, [...(adjacent.get(bId) ?? []), edge]);
  });

  const transforms = new Map<string, SceneTransform>();
  if (moduleById.has(root)) transforms.set(root, { position: [0, 0, 0], quaternion: IDENTITY_QUATERNION });
  const pending = root ? [root] : [];
  while (pending.length > 0) {
    const parentId = pending.shift()!;
    const parentTransform = transforms.get(parentId)!;
    const parentModule = moduleById.get(parentId)!;
    for (const edge of adjacent.get(parentId) ?? []) {
      const forward = edge.a.split(":", 1)[0] === parentId;
      const parentFaceToken = forward ? edge.a : edge.b;
      const childFaceToken = forward ? edge.b : edge.a;
      const childId = childFaceToken.split(":", 1)[0];
      const childModule = moduleById.get(childId);
      if (!childModule || transforms.has(childId)) continue;

      const parentFace = moduleFacePose(parentFaceToken, parentModule);
      const childFace = moduleFacePose(childFaceToken, childModule);
      const jointTransform: SceneTransform = parentFace.frame === "moving"
        ? { position: [0, 0, 0], quaternion: axisAngleQuaternion(jointCommandAxis(String(parentModule.rotation_face ?? "+x")), targets[parentId] ?? 0) }
        : { position: [0, 0, 0], quaternion: IDENTITY_QUATERNION };
      // Valid module ports are opposing faces in one shared voxel frame. Do
      // not apply an arbitrary 180-degree twist to the child module.
      const connectionQuaternion = IDENTITY_QUATERNION;
      const rotatedChildFace = childFace.position;
      const connectionTransform: SceneTransform = {
        position: [parentFace.position[0] - rotatedChildFace[0], parentFace.position[1] - rotatedChildFace[1], parentFace.position[2] - rotatedChildFace[2]],
        quaternion: connectionQuaternion,
      };
      // Entering a joint through its output traverses its rotation in reverse.
      const childJointTransform: SceneTransform = childFace.frame === "moving"
        ? { position: [0, 0, 0], quaternion: axisAngleQuaternion(jointCommandAxis(String(childModule.rotation_face ?? "+x")), -(targets[childId] ?? 0)) }
        : { position: [0, 0, 0], quaternion: IDENTITY_QUATERNION };
      transforms.set(childId, composeTransform(composeTransform(composeTransform(parentTransform, jointTransform), connectionTransform), childJointTransform));
      pending.push(childId);
    }
  }

  const objects: SceneBox[] = [];
  modules.forEach((module) => {
    const transform = transforms.get(String(module.id));
    if (!transform) return;

    const arm = module.type === "arm";
    const units = arm ? vec3(module.size_units, [1, 1, 1]).map((count) => count * Number(module.size ?? 10)) as Vec3 : module.type === "joint" ? jointProfileSize(module) : [10, 10, 10] as [number, number, number];
    const size: [number, number, number] = [units[0] * BLOCK_UNIT, units[1] * BLOCK_UNIT, units[2] * BLOCK_UNIT];

    if (module.type === "joint") {
      const angle = targets[String(module.id)] ?? 0;
      objects.push({
        id: String(module.id), kind: "module", position: transform.position,
        quaternion: transform.quaternion, size, scale: [1, 1, 1], color: JOINT_COLOR,
        label: `${String(module.id)} · ${String(module.profile)}`, jointAngleRad: angle,
      });
      return;
    }

    objects.push({
      id: String(module.id),
      kind: "module",
      position: transform.position,
      quaternion: transform.quaternion,
      size,
      scale: [1, 1, 1],
      color: arm ? ARM_COLOR : module.type === "tool" ? "#f26b21" : JOINT_COLOR,
      label: String(module.id),
      jointAngleRad: module.type === "joint" ? targets[String(module.id)] ?? 0 : undefined,
    });
  });

  return { objects, regions: [] };
}

export function taskToScene(task: JsonObject, workspace: JsonObject | null, robot: JsonObject | null): { objects: SceneBox[]; regions: SceneRegion[] } {
  const scene = workspace ? workspaceToScene(workspace) : { objects: [], regions: [] };
  if (!robot) return scene;
  const choice = Object.values((task.robots as JsonObject | undefined) ?? {})[0] as JsonObject | undefined;
  const robotScene = robotToScene(robot, choice?.initial_pose_rad as JsonObject | undefined);
  const mountId = String(choice?.root_mount ?? "");
  const mount = choice ? ((choice.mounts as JsonObject | undefined)?.[mountId] as JsonObject | undefined) : undefined;
  const config = mount?.mount_region as JsonObject | undefined;
  const parent = scene.objects.find((item) => item.id === String(config?.entity));
  const surface = String(config?.surface ?? "+z");
  const uv = (config?.position_uv_m as number[] | undefined) ?? [0, 0];
  const regionSize = (config?.size_m as number[] | undefined) ?? [0.1, 0.1];
  const half = parent ? parent.size.map((value) => value / 2) : [0, 0, 0];
  const localBySurface: Record<string, [number, number, number]> = {
    "+z": [Number(uv[0]), Number(uv[1]), half[2]], "-z": [Number(uv[0]), -Number(uv[1]), -half[2]],
    "+x": [half[0], Number(uv[1]), -Number(uv[0])], "-x": [-half[0], Number(uv[1]), Number(uv[0])],
    "+y": [Number(uv[0]), half[1], -Number(uv[1])], "-y": [Number(uv[0]), -half[1], Number(uv[1])],
  };
  const local = localBySurface[surface] ?? localBySurface["+z"];
  const surfaceTransform = composeTransform(
    parent ? { position: parent.position, quaternion: parent.quaternion } : { position: [0, 0, 0.2], quaternion: IDENTITY_QUATERNION },
    { position: local, quaternion: faceQuaternion(surface) },
  );
  const region: SceneRegion | null = config ? { id: mountId, entityId: String(config.entity), position: surfaceTransform.position, quaternion: surfaceTransform.quaternion, size: [Number(regionSize[0]), Number(regionSize[1])] } : null;
  const robotMount = mount?.robot_mount as JsonObject | undefined;
  const rootModule = ((robot.modules as JsonObject[] | undefined) ?? []).find((module) => module.id === robotMount?.entity);
  const rootFace = String(robotMount?.surface ?? "");
  const rootFacePose = rootModule && rootFace ? moduleFacePose(`${String(rootModule.id)}:${rootFace}`, rootModule) : null;
  const rootQuaternion = rootFacePose ? multiplyQuat(multiplyQuat(surfaceTransform.quaternion, FLIP_X_QUATERNION), invertQuat(rootFacePose.quaternion)) : surfaceTransform.quaternion;
  const rotatedFaceOffset = rootFacePose ? rotateVector(rootFacePose.position, rootQuaternion) : [0, 0, 0];
  const robotRoot: SceneTransform = {
    position: [surfaceTransform.position[0] - rotatedFaceOffset[0], surfaceTransform.position[1] - rotatedFaceOffset[1], surfaceTransform.position[2] - rotatedFaceOffset[2]],
    quaternion: rootQuaternion,
  };
  const mounted = robotScene.objects.map((object) => {
    const transform = composeTransform(robotRoot, { position: object.position, quaternion: object.quaternion });
    return { ...object, position: transform.position, quaternion: transform.quaternion };
  });
  return { objects: [...scene.objects, ...mounted], regions: region ? [region] : [] };
}

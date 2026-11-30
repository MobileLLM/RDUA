"use client";

import { Canvas, useLoader, useThree } from "@react-three/fiber";
import { Bounds, GizmoHelper, GizmoViewport, Html, Line, OrbitControls, Outlines, TransformControls } from "@react-three/drei";
import { Suspense, useEffect, useMemo, useRef, useState } from "react";
import { Box, Focus, Grid3X3, Magnet, Maximize2, MousePointer2, Move3D, Rotate3D, Scaling } from "lucide-react";
import { DoubleSide, Matrix4, Mesh, MeshStandardMaterial, Object3D, PerspectiveCamera, Quaternion, RepeatWrapping, TextureLoader, Vector3, type Group } from "three";
import { OBJLoader } from "three/examples/jsm/loaders/OBJLoader.js";
import { STLLoader } from "three/examples/jsm/loaders/STLLoader.js";
import type { EditorScene, EditorSceneNode, EditorSceneRegion, JsonObject, JsonValue, RobotHighlight } from "@/lib/types";
import { api } from "@/lib/api";
import { useActiveSession, useEditorStore } from "@/store/editor-store";
import { UrdfModel } from "./urdf-model";

const rounded = (value: number) => Math.round(value * 1_000_000) / 1_000_000;

interface CameraSettings {
  position: [number, number, number];
  target: [number, number, number];
  verticalFovRad: number;
  near: number;
  far: number;
}

/** Convert an optional JSON vector into a finite Three.js-ready position. */
function finiteVector(value: JsonValue | undefined, fallback: [number, number, number]): [number, number, number] {
  if (!Array.isArray(value)) return fallback;
  return fallback.map((item, index) => Number.isFinite(Number(value[index])) ? Number(value[index]) : item) as [number, number, number];
}

/** Read a persisted camera while keeping the browser renderer safe during incomplete edits. */
function cameraSettings(camera: JsonObject): CameraSettings {
  const position = finiteVector(camera.position_m, [0, 0, 1]);
  const target = finiteVector(camera.look_at_m, [0, 0, 0]);
  const verticalFovRad = Math.min(Math.PI - 0.01, Math.max(0.01, Number(camera.vertical_fov_rad) || 0.82));
  const near = Math.max(0.001, Number(camera.near_m) || 0.05);
  const far = Math.max(near + 0.001, Number(camera.far_m) || 30);
  return { position, target, verticalFovRad, near, far };
}

/** Convert a core scalar-first quaternion into Three.js scalar-last ordering. */
function threeQuaternion(value: [number, number, number, number]): [number, number, number, number] {
  return [value[1], value[2], value[3], value[0]];
}

/** Compose the backend's local visual transform below a document-owned entity pose. */
function composeTransform(position: [number, number, number], quaternion: [number, number, number, number], localPosition: [number, number, number], localQuaternion: [number, number, number, number]): { position: [number, number, number]; quaternion: [number, number, number, number] } {
  const parent = new Quaternion(...threeQuaternion(quaternion));
  const local = new Quaternion(...threeQuaternion(localQuaternion));
  const translated = new Vector3(...localPosition).applyQuaternion(parent).add(new Vector3(...position));
  const combined = parent.multiply(local);
  return { position: translated.toArray() as [number, number, number], quaternion: [combined.x, combined.y, combined.z, combined.w] };
}

/** Resolve a backend-emitted embodiment mesh into its protected browser route. */
function embodimentUrl(path: string | null | undefined): string | undefined {
  return path ? `/assets/embodiments/${path.split("/").map(encodeURIComponent).join("/")}` : undefined;
}

/** Resolve a backend-emitted object URDF path into its protected browser route. */
function objectUrl(path: string | undefined): string | undefined {
  const match = path?.replace(/\\/g, "/").match(/(?:^|\/)assets\/objects\/([^/]+)\/(.+)$/);
  return match ? `/assets/objects/${encodeURIComponent(match[1])}/${match[2].split("/").map(encodeURIComponent).join("/")}` : undefined;
}

/** Resolve a backend-emitted workspace texture into the protected texture route. */
function textureUrl(path: string | undefined): string | undefined {
  return path ? `/assets/textures/${path.split("/").map(encodeURIComponent).join("/")}` : undefined;
}

/** Render a styled workspace box using its texture repeat and color tint. */
function WorkspaceBox({ node, size, color, opacity }: { node: EditorSceneNode; size: [number, number, number]; color: string; opacity: number }) {
  const url = textureUrl(node.texturePath);
  const texture = useLoader(TextureLoader, url ?? "/assets/textures/.missing");
  const repeat = node.textureRepeat ?? [1, 1];
  useMemo(() => {
    texture.wrapS = RepeatWrapping;
    texture.wrapT = RepeatWrapping;
    texture.repeat.set(repeat[0], repeat[1]);
    texture.needsUpdate = true;
  }, [repeat, texture]);
  return <mesh castShadow receiveShadow><boxGeometry args={size} /><meshStandardMaterial color={color} map={url ? texture : null} roughness={0.58} metalness={0.05} transparent={opacity < 1} opacity={opacity} /></mesh>;
}

/** Render one backend-selected OBJ mesh without deciding its transform or geometry. */
function BackendObjMesh({ path, color, opacity = 1 }: { path: string; color: string; opacity?: number }) {
  const source = useLoader(OBJLoader, path);
  const object = useMemo(() => {
    const clone = source.clone(true);
    clone.traverse((child: Object3D) => {
      if (child instanceof Mesh) {
        child.material = new MeshStandardMaterial({ color, roughness: 0.42, metalness: 0.18, transparent: opacity < 1, opacity });
        child.castShadow = true;
        child.receiveShadow = true;
      }
    });
    return clone;
  }, [color, opacity, source]);
  return <primitive object={object} />;
}

/** Render one backend-selected STL mesh with the backend-declared material color. */
function BackendStlMesh({ path, color, opacity = 1 }: { path: string; color: string; opacity?: number }) {
  const geometry = useLoader(STLLoader, path);
  const material = useMemo(() => new MeshStandardMaterial({ color, roughness: 0.42, metalness: 0.18, transparent: opacity < 1, opacity }), [color, opacity]);
  return <mesh geometry={geometry} material={material} castShadow receiveShadow />;
}

/** Dispatch a backend mesh to the loader required by its source format. */
function BackendMesh({ path, color, opacity }: { path: string; color: string; opacity?: number }) {
  return path.toLowerCase().endsWith(".stl")
    ? <BackendStlMesh path={path} color={color} opacity={opacity} />
    : <BackendObjMesh path={path} color={color} opacity={opacity} />;
}

/** Render a bright plane over the requested local module face. */
function FaceHint({ face, size }: { face: string; size: [number, number, number] }) {
  const [direction] = face.split(":");
  const positions: Record<string, [number, number, number]> = {
    "+x": [size[0] / 2 + 0.003, 0, 0], "-x": [-size[0] / 2 - 0.003, 0, 0],
    "+y": [0, size[1] / 2 + 0.003, 0], "-y": [0, -size[1] / 2 - 0.003, 0],
    "+z": [0, 0, size[2] / 2 + 0.003], "-z": [0, 0, -size[2] / 2 - 0.003],
  };
  const rotations: Record<string, [number, number, number]> = { "+z": [0, 0, 0], "-z": [Math.PI, 0, 0], "+x": [0, Math.PI / 2, 0], "-x": [0, -Math.PI / 2, 0], "+y": [-Math.PI / 2, 0, 0], "-y": [Math.PI / 2, 0, 0] };
  const planeSize: [number, number] = direction.endsWith("x") ? [size[2], size[1]] : direction.endsWith("y") ? [size[0], size[2]] : [size[0], size[1]];
  return <mesh position={positions[direction] ?? positions["+z"]} rotation={rotations[direction] ?? rotations["+z"]} renderOrder={2}><planeGeometry args={planeSize} /><meshBasicMaterial color="#67f0f2" transparent opacity={0.8} depthWrite={false} /></mesh>;
}

/** Render an atomic base contact frame with red X, green Y, and blue Z axes. */
function MountFrame({ region }: { region: EditorSceneRegion }) {
  return <group position={region.position_m} quaternion={threeQuaternion(region.quaternion_wxyz)}><axesHelper args={[0.18]} /><Html center position={[0, 0, 0.23]}><div className="canvas-label">{region.mount} · {region.role}</div></Html></group>;
}

/** Render and select one scene node projected by the Python backend. */
function SceneNode({ node, editable, localTransform, preview, highlighted, highlightFace, showLabel = true }: { node: EditorSceneNode; editable: boolean; localTransform?: { position: [number, number, number]; quaternion: [number, number, number, number] }; preview?: boolean; highlighted?: boolean; highlightFace?: string; showLabel?: boolean }) {
  const session = useActiveSession();
  const group = useRef<Group>(null);
  const selection = useEditorStore((state) => state.selection);
  const select = useEditorStore((state) => state.select);
  const mode = useEditorStore((state) => state.transformMode);
  const snap = useEditorStore((state) => state.snap);
  const update = useEditorStore((state) => state.updateDocument);
  const selected = selection?.id === node.ownerId;
  const cameraSelected = session?.kind === "workspace_layout" && selection?.type === "entity" && ((session.document.cameras as JsonObject[] | undefined) ?? []).some((camera) => String(camera.id) === selection.id);
  const opacity = preview ? 0.34 : 1;
  const color = highlighted ? "#5ee5e8" : node.color_rgba ? `#${node.color_rgba.slice(0, 3).map((value) => Math.round(value * 255).toString(16).padStart(2, "0")).join("")}` : "#8a95a5";
  const position = localTransform?.position ?? node.position_m;
  const quaternion = localTransform?.quaternion ?? threeQuaternion(node.quaternion_wxyz);
  const size = node.size_m ?? node.fallbackSize_m ?? [0.1, 0.1, 0.1];
  const scale = node.assetScale ?? [1, 1, 1];
  const selectNode = (event: { stopPropagation: () => void }) => {
    event.stopPropagation();
    if (preview || cameraSelected) return;
    select({ type: node.ownerKind === "module" ? "module" : "entity", id: node.ownerId });
  };
  const commitTransform = () => {
    const transformed = group.current;
    if (!transformed || !editable) return;
    const position = transformed.position.toArray().map(rounded);
    const rotation = transformed.quaternion;
    const quaternion = [rotation.w, rotation.x, rotation.y, rotation.z].map(rounded);
    const nextScale = Math.max(0.01, (transformed.scale.x + transformed.scale.y + transformed.scale.z) / 3);
    update(mode === "translate" ? "Move entity" : mode === "rotate" ? "Rotate entity" : "Scale entity", (document) => {
      const entity = (document.entities as JsonObject[]).find((item) => item.id === node.ownerId);
      if (!entity) return;
      entity.pose = { ...((entity.pose as JsonObject | undefined) ?? {}), position_m: position, quaternion_wxyz: quaternion };
      if (mode === "scale") {
        if (entity.type === "articulation") entity.scale = rounded(nextScale);
        else entity.size_m = size.map((value, index) => rounded(value * transformed.scale.getComponent(index)));
      }
    });
  };
  const meshUrl = embodimentUrl(node.meshPath);
  const urdfUrl = objectUrl(node.sourcePath);
  return <>
    <group ref={group} position={position} quaternion={quaternion} scale={scale} onClick={selectNode}>
      {node.kind === "urdf" && urdfUrl ? <UrdfModel url={urdfUrl} initialJointsRad={node.initialJointsRad} onClick={selectNode} />
        : node.kind === "mesh" && meshUrl ? <group scale={node.meshScale ?? [1, 1, 1]}><BackendMesh path={meshUrl} color={selected ? "#45d9df" : color} opacity={opacity} /></group>
        : node.texturePath ? <WorkspaceBox node={node} size={size} color={selected ? "#45d9df" : color} opacity={opacity} />
        : <mesh castShadow receiveShadow><boxGeometry args={size} /><meshStandardMaterial color={selected ? "#45d9df" : color} roughness={node.ownerKind === "module" ? 0.42 : 0.58} metalness={node.ownerKind === "module" ? 0.18 : 0.05} transparent={preview} opacity={opacity} />{(selected || highlighted) && !preview && <Outlines thickness={2.5} color="#6cf5f5" />}</mesh>}
      {highlightFace && <FaceHint face={highlightFace} size={size} />}
      {showLabel && (selected || preview) && <Html center position={[0, 0, size[2] / 2 + 0.08]}><div className="canvas-label">{preview ? `${node.label} · preview` : node.label}</div></Html>}
    </group>
    {selected && editable && mode !== "select" && <TransformControls object={group.current ?? undefined} mode={mode} space={mode === "translate" ? "world" : "local"} translationSnap={snap ? 0.1 : null} rotationSnap={snap ? Math.PI / 12 : null} scaleSnap={snap ? 0.1 : null} size={0.82} onMouseUp={commitTransform} />}
  </>;
}

/** Draw the selected camera's forward, up, right, and field-of-view guide in the editor scene. */
function CameraGuide({ camera }: { camera: JsonObject }) {
  const settings = cameraSettings(camera);
  const position = useMemo(() => new Vector3(...settings.position), [settings.position]);
  const target = useMemo(() => new Vector3(...settings.target), [settings.target]);
  const forward = useMemo(() => {
    const direction = target.clone().sub(position);
    return direction.lengthSq() > 0.000001 ? direction.normalize() : new Vector3(0, 1, 0);
  }, [position, target]);
  const orientation = useMemo(() => new Quaternion().setFromRotationMatrix(new Matrix4().lookAt(position, position.clone().add(forward), new Vector3(0, 0, 1))), [forward, position]);
  const guideDistance = Math.min(settings.far, Math.max(settings.near * 3, Math.min(1.5, Math.max(0.5, position.distanceTo(target) * 0.45))));
  const halfHeight = guideDistance * Math.tan(settings.verticalFovRad / 2);
  const halfWidth = halfHeight * (16 / 9);
  const planeZ = -guideDistance;
  const corners: [number, number, number][] = [[-halfWidth, -halfHeight, planeZ], [halfWidth, -halfHeight, planeZ], [halfWidth, halfHeight, planeZ], [-halfWidth, halfHeight, planeZ]];
  const rays = corners.flatMap((corner) => [[0, 0, 0] as [number, number, number], corner]);
  const edges = [corners[0], corners[1], corners[1], corners[2], corners[2], corners[3], corners[3], corners[0]];
  return <group position={settings.position} quaternion={orientation.toArray()}>
    <mesh><sphereGeometry args={[0.045, 12, 12]} /><meshBasicMaterial color="#f6bd60" depthTest={false} /></mesh>
    <Line points={[[0, 0, 0], [0, 0, planeZ]]} color="#f6bd60" lineWidth={1.5} depthTest={false} />
    <Line points={rays} color="#70e4e6" lineWidth={1.4} depthTest={false} />
    <Line points={edges} color="#70e4e6" lineWidth={1.4} depthTest={false} />
    <Line points={[[0, 0, 0], [0.16, 0, 0]]} color="#ef737b" lineWidth={2.4} depthTest={false} />
    <Line points={[[0, 0, 0], [0, 0.16, 0]]} color="#76d98c" lineWidth={2.4} depthTest={false} />
    <Line points={[[0, 0, 0], [0, 0, -0.22]]} color="#6faeff" lineWidth={2.4} depthTest={false} />
    <Line points={[[-halfWidth * 0.22, halfHeight, planeZ], [0, halfHeight + Math.min(halfHeight * 0.25, 0.12), planeZ], [halfWidth * 0.22, halfHeight, planeZ]]} color="#f6bd60" lineWidth={2.4} depthTest={false} />
  </group>;
}

/** Position the preview renderer's perspective camera from the editable document values. */
function CameraPreviewPose({ settings }: { settings: CameraSettings }) {
  const activeCamera = useThree((state) => state.camera);
  useEffect(() => {
    const camera = activeCamera as PerspectiveCamera;
    camera.position.set(...settings.position);
    camera.up.set(0, 0, 1);
    camera.fov = settings.verticalFovRad * (180 / Math.PI);
    camera.near = settings.near;
    camera.far = settings.far;
    camera.lookAt(...settings.target);
    camera.updateProjectionMatrix();
  }, [activeCamera, settings]);
  return null;
}

/** Render only the scene objects so the editor and camera preview can share the same world. */
function SceneWorld({ scene, showRobot, previewModuleIds, highlight, faceNodeId, labelNodeIds, onPointerMissed }: { scene: EditorScene | null; showRobot: boolean; previewModuleIds?: Set<string>; highlight?: RobotHighlight | null; faceNodeId?: string; labelNodeIds: Set<string>; onPointerMissed?: () => void }) {
  return <group onPointerMissed={onPointerMissed}>
    {scene?.nodes.filter((node) => showRobot || node.ownerKind !== "module").map((node) => <SceneNode key={node.id} node={node} editable={false} preview={previewModuleIds?.has(node.ownerId)} highlighted={highlight?.moduleId === node.ownerId} highlightFace={node.id === faceNodeId ? highlight?.face : undefined} showLabel={labelNodeIds.has(node.id)} />)}
    {scene?.regions.map((region) => <MountFrame key={region.id} region={region} />)}
  </group>;
}

/** Render the latest backend-projected scene without duplicating simulation math. */
function SceneContent({ scene, previewModuleIds, highlight, taskView, cameraPreview = false }: { scene: EditorScene | null; previewModuleIds?: Set<string>; highlight?: RobotHighlight | null; taskView?: "workspace" | "robot"; cameraPreview?: boolean }) {
  const session = useActiveSession();
  const gridVisible = useEditorStore((state) => state.gridVisible);
  const select = useEditorStore((state) => state.select);
  const selection = useEditorStore((state) => state.selection);
  const sceneKey = `${session?.kind ?? "empty"}:${session?.id ?? "empty"}:${taskView ?? "default"}:${scene?.nodes.map((node) => node.id).join("|") ?? "empty"}:${scene?.regions.map((region) => region.id).join("|") ?? "empty"}`;
  const showRobot = taskView !== "workspace";
  const selectedCamera = session?.kind === "workspace_layout" && selection?.type === "entity"
    ? ((session.document.cameras as JsonObject[] | undefined) ?? []).find((camera) => String(camera.id) === selection.id)
    : undefined;
  const labelNodeIds = new Set<string>();
  const labeledOwners = new Set<string>();
  for (const node of scene?.nodes ?? []) {
    if (!labeledOwners.has(node.ownerId)) { labeledOwners.add(node.ownerId); labelNodeIds.add(node.id); }
  }
  const faceNodeId = highlight?.face ? (() => {
    const parts = highlight.face.split(":");
    const visualId = parts.length === 1
      ? `${highlight.moduleId}_visual`
      : parts.length === 4
        ? `${highlight.moduleId}_cell_${parts.slice(1).join("_")}`
      : parts.length === 2 && (parts[1] === "0" || parts[1] === "1")
        ? `${highlight.moduleId}_${parts[1] === "0" ? "root" : "moving"}_visual`
        : "";
    return scene?.nodes.find((node) => node.id === visualId)?.id ?? scene?.nodes.find((node) => node.ownerId === highlight.moduleId)?.id;
  })() : undefined;
  return <>
    <color attach="background" args={["#111820"]} />
    <ambientLight intensity={1.45} />
    <directionalLight position={[4, -5, 8]} intensity={2.2} castShadow />
    <hemisphereLight args={["#b7ddff", "#1e2935", 1.1]} />
    {gridVisible && <gridHelper args={[20, 100, "#405264", "#263442"]} rotation={[Math.PI / 2, 0, 0]} />}
    {cameraPreview
      ? <SceneWorld scene={scene} showRobot={showRobot} previewModuleIds={previewModuleIds} highlight={highlight} faceNodeId={faceNodeId} labelNodeIds={labelNodeIds} />
      : <Bounds key={sceneKey} fit clip margin={1.25}><SceneWorld scene={scene} showRobot={showRobot} previewModuleIds={previewModuleIds} highlight={highlight} faceNodeId={faceNodeId} labelNodeIds={labelNodeIds} onPointerMissed={selectedCamera ? undefined : () => select(null)} /></Bounds>}
    {selectedCamera && !cameraPreview && <CameraGuide camera={selectedCamera} />}
    {!cameraPreview && <><OrbitControls makeDefault enableDamping dampingFactor={0.08} screenSpacePanning mouseButtons={{ LEFT: 0, MIDDLE: 1, RIGHT: 2 }} /><GizmoHelper alignment="bottom-right" margin={[72, 72]}><GizmoViewport axisColors={["#f16c72", "#6ecf82", "#5fa8ff"]} labelColor="white" /></GizmoHelper></>}
  </>;
}

/** Render the selected document camera's current image for inspection in the sidebar. */
export function CameraPreview({ camera, scene }: { camera: JsonObject; scene: EditorScene | null }) {
  const settings = cameraSettings(camera);
  return <figure className="camera-preview"><div className="camera-preview-image"><Canvas dpr={[1, 1.5]} camera={{ position: settings.position, fov: settings.verticalFovRad * (180 / Math.PI), near: settings.near, far: settings.far, up: [0, 0, 1] }} gl={{ antialias: true }}><Suspense fallback={null}><CameraPreviewPose settings={settings} /><SceneContent scene={scene} taskView="workspace" cameraPreview /></Suspense></Canvas></div><figcaption>Live camera render</figcaption></figure>;
}

/** Provide the canvas controls and render a Python-projected scene graph. */
export function SceneCanvas({ scene, taskView, taskPreview }: { scene: EditorScene | null; taskView?: "workspace" | "robot"; taskPreview?: JsonObject | null }) {
  const session = useActiveSession();
  const robotPreview = useEditorStore((state) => state.robotPreview);
  const robotHighlight = useEditorStore((state) => state.robotHighlight);
  const mode = useEditorStore((state) => state.transformMode);
  const setMode = useEditorStore((state) => state.setTransformMode);
  const snap = useEditorStore((state) => state.snap);
  const toggleSnap = useEditorStore((state) => state.toggleSnap);
  const grid = useEditorStore((state) => state.gridVisible);
  const toggleGrid = useEditorStore((state) => state.toggleGrid);
  const select = useEditorStore((state) => state.select);
  const [previewScene, setPreviewScene] = useState<EditorScene | null>(null);
  useEffect(() => {
    let active = true;
    setPreviewScene(null);
    if (!session || (session.kind !== "robot" && session.kind !== "task")) return () => { active = false; };
    const timer = window.setTimeout(async () => {
      try {
        const result = session.kind === "robot" && robotPreview
          ? await api.validate("robot", session.id, robotPreview.document)
          : session.kind === "task" && taskPreview
            ? await api.validate("task", session.id, taskPreview)
            : null;
        if (active && result?.valid) setPreviewScene(result.scene);
      } catch { /* Keep the committed scene visible when a transient preview cannot be projected. */ }
    }, 120);
    return () => { active = false; window.clearTimeout(timer); };
  }, [robotPreview, session?.id, session?.kind, taskPreview]);
  const displayedScene = previewScene ?? scene;
  const previewModuleIds = previewScene && robotPreview ? new Set(robotPreview.translucentModuleIds) : undefined;
  useEffect(() => {
    if (session?.kind === "robot") setMode("select");
  }, [session?.kind, setMode]);
  useEffect(() => {
    const onKeyDown = (event: KeyboardEvent) => {
      if (event.metaKey || event.ctrlKey || event.altKey || event.target instanceof HTMLInputElement || event.target instanceof HTMLTextAreaElement || event.target instanceof HTMLSelectElement) return;
      if (session?.kind === "robot" || session?.kind === "task") {
        if (event.key === "Escape") select(null);
        return;
      }
      const shortcuts = { q: "select", w: "translate", e: "rotate", r: "scale" } as const;
      const next = shortcuts[event.key.toLowerCase() as keyof typeof shortcuts];
      if (next) { event.preventDefault(); setMode(next); }
      if (event.key === "Escape") select(null);
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [select, session?.kind, setMode]);
  const controls = [{ id: "select" as const, label: "Select", icon: MousePointer2 }, { id: "translate" as const, label: "Move", icon: Move3D }, { id: "rotate" as const, label: "Rotate", icon: Rotate3D }, { id: "scale" as const, label: "Scale", icon: Scaling }];
  const sceneToolsDisabled = session?.kind === "robot" || session?.kind === "task";
  const canvasHint = previewScene ? "Previewing uncommitted robot change" : session?.kind === "robot" ? "Click a module to inspect its assembly connection" : session?.kind === "task" ? "Composition preview · edit the mount and joint pose in the Inspector" : mode === "select" ? "Click an object to inspect · W to move" : `Drag the ${mode} gizmo · Q to select${snap ? " · 0.1 m snap" : ""}`;
  return <section className="canvas-panel" aria-label="3D editor canvas">
    <div className="canvas-toolbar"><div className="toolbar-group">{controls.map(({ id, label, icon: Icon }) => <button key={id} disabled={sceneToolsDisabled} className={mode === id ? "active" : ""} onClick={() => setMode(id)} title={sceneToolsDisabled ? `${label} is unavailable while composing a task` : `${label} (${id === "translate" ? "W" : id === "rotate" ? "E" : id === "scale" ? "R" : "Q"})`}><Icon size={15} /><span>{label}</span></button>)}</div><div className="toolbar-group"><button className={snap ? "active" : ""} onClick={toggleSnap}><Magnet size={15} /><span>Snap</span></button><button className={grid ? "active" : ""} onClick={toggleGrid}><Grid3X3 size={15} /><span>Grid</span></button><button title="Frame selection"><Focus size={15} /></button><button title="Fit scene"><Maximize2 size={15} /></button></div></div>
    <Canvas shadows="percentage" camera={{ position: [3.8, -5.4, 3.3], fov: 46, near: 0.01, far: 200, up: [0, 0, 1] }} gl={{ antialias: true }}><Suspense fallback={null}><SceneContent scene={displayedScene} previewModuleIds={previewModuleIds} highlight={robotHighlight} taskView={taskView} /></Suspense></Canvas>
    <div className="canvas-hint"><Box size={13} /> Z-up · meters · {canvasHint}</div>
  </section>;
}

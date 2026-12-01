"use client";

import { Canvas, useLoader } from "@react-three/fiber";
import { Bounds, GizmoHelper, GizmoViewport, Html, OrbitControls, Outlines } from "@react-three/drei";
import { Suspense, useEffect, useMemo, useState } from "react";
import { Box, Grid3X3 } from "lucide-react";
import { DoubleSide, Mesh, MeshStandardMaterial, Object3D } from "three";
import { OBJLoader } from "three/examples/jsm/loaders/OBJLoader.js";
import { STLLoader } from "three/examples/jsm/loaders/STLLoader.js";
import type { EditorScene, EditorSceneNode, RobotHighlight } from "@/lib/types";
import { api } from "@/lib/api";
import { useActiveSession, useEditorStore } from "@/store/editor-store";

/** Encode the backend-provided embodiment mesh path. */
function embodimentUrl(path: string | null | undefined): string | undefined {
  if (path) return `/assets/embodiments/${path.split("/").map(encodeURIComponent).join("/")}`;
}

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

/** Render one module visual and route selection to its assembly item. */
function SceneNode({ node, preview, highlighted, highlightFace, showLabel }: { node: EditorSceneNode; preview?: boolean; highlighted?: boolean; highlightFace?: string; showLabel: boolean }) {
  const selected = useEditorStore((state) => state.selection?.id === node.ownerId);
  const select = useEditorStore((state) => state.select);
  const opacity = preview ? 0.34 : 1;
  const color = selected ? "#45d9df" : highlighted ? "#5ee5e8" : node.color_rgba ? `#${node.color_rgba.slice(0, 3).map((value) => Math.round(value * 255).toString(16).padStart(2, "0")).join("")}` : "#8a95a5";
  const [w, x, y, z] = node.quaternion_wxyz;
  const size = node.size_m ?? node.fallbackSize_m ?? [0.1, 0.1, 0.1];
  const meshUrl = embodimentUrl(node.meshPath);
  return <group position={node.position_m} quaternion={[x, y, z, w]} onClick={(event) => {
    event.stopPropagation();
    if (!preview) select({ type: "module", id: node.ownerId });
  }}>
    {node.kind === "mesh" && meshUrl
      ? <group scale={node.meshScale ?? [1, 1, 1]}><BackendMesh path={meshUrl} color={color} opacity={opacity} /></group>
      : <mesh castShadow receiveShadow><boxGeometry args={size} /><meshStandardMaterial color={color} roughness={0.42} metalness={0.18} transparent={preview} opacity={opacity} />{(selected || highlighted) && !preview && <Outlines thickness={2.5} color="#6cf5f5" />}</mesh>}
    {highlightFace && <FaceHint face={highlightFace} size={size} />}
    {showLabel && (selected || preview) && <Html center position={[0, 0, size[2] / 2 + 0.08]}><div className="canvas-label">{preview ? `${node.label} · preview` : node.label}</div></Html>}
  </group>;
}

/** Render the latest backend-projected robot scene. */
function SceneContent({ scene, robotId, previewModuleIds, highlight }: { scene: EditorScene | null; robotId?: string; previewModuleIds?: Set<string>; highlight: RobotHighlight | null }) {
  const gridVisible = useEditorStore((state) => state.gridVisible);
  const sceneKey = `${robotId ?? "empty"}:${scene?.nodes.map((node) => node.id).join("|") ?? "empty"}`;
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
    <Bounds key={sceneKey} fit clip margin={1.25}>
      {scene?.nodes.map((node) => <SceneNode key={node.id} node={node} preview={previewModuleIds?.has(node.ownerId)} highlighted={highlight?.moduleId === node.ownerId} highlightFace={node.id === faceNodeId ? highlight?.face : undefined} showLabel={labelNodeIds.has(node.id)} />)}
    </Bounds>
    <OrbitControls makeDefault enableDamping dampingFactor={0.08} screenSpacePanning mouseButtons={{ LEFT: 0, MIDDLE: 1, RIGHT: 2 }} />
    <GizmoHelper alignment="bottom-right" margin={[72, 72]}><GizmoViewport axisColors={["#f16c72", "#6ecf82", "#5fa8ff"]} labelColor="white" /></GizmoHelper>
  </>;
}

export function SceneCanvas({ scene }: { scene: EditorScene | null }) {
  const robotId = useActiveSession()?.id;
  const robotPreview = useEditorStore((state) => state.robotPreview);
  const robotHighlight = useEditorStore((state) => state.robotHighlight);
  const grid = useEditorStore((state) => state.gridVisible);
  const toggleGrid = useEditorStore((state) => state.toggleGrid);
  const select = useEditorStore((state) => state.select);
  const [preview, setPreview] = useState<{ draft: typeof robotPreview; scene: EditorScene } | null>(null);
  useEffect(() => {
    if (!robotId || !robotPreview) return;
    let active = true;
    const timer = window.setTimeout(async () => {
      try {
        const result = await api.validate(robotId, robotPreview.document);
        if (active && result.valid && result.scene) setPreview({ draft: robotPreview, scene: result.scene });
      } catch { /* Keep the committed scene visible when a transient preview cannot be projected. */ }
    }, 120);
    return () => { active = false; window.clearTimeout(timer); };
  }, [robotId, robotPreview]);

  useEffect(() => {
    const onKeyDown = (event: KeyboardEvent) => {
      if (event.key === "Escape") select(null);
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [select]);

  const previewScene = preview && preview.draft === robotPreview ? preview.scene : null;
  const previewModuleIds = previewScene && robotPreview ? new Set(robotPreview.translucentModuleIds) : undefined;
  const canvasHint = previewScene ? "Previewing uncommitted robot change" : "Click a module to inspect its assembly connection";
  return <section className="canvas-panel" aria-label="3D robot canvas">
    <div className="canvas-toolbar"><div className="toolbar-group"><button className={grid ? "active" : ""} aria-pressed={grid} onClick={toggleGrid}><Grid3X3 size={15} /><span>Grid</span></button></div></div>
    <Canvas shadows="percentage" camera={{ position: [3.8, -5.4, 3.3], fov: 46, near: 0.01, far: 200, up: [0, 0, 1] }} gl={{ antialias: true }} onPointerMissed={() => select(null)}>
      <Suspense fallback={null}><SceneContent scene={previewScene ?? scene} robotId={robotId} previewModuleIds={previewModuleIds} highlight={robotHighlight} /></Suspense>
    </Canvas>
    <div className="canvas-hint"><Box size={13} /> Z-up · meters · {canvasHint}</div>
  </section>;
}

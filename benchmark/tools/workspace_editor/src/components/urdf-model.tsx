"use client";

import { Html } from "@react-three/drei";
import { useThree } from "@react-three/fiber";
import { useEffect, useState } from "react";
import { LoadingManager, Mesh, Object3D } from "three";
import { ColladaLoader } from "three/examples/jsm/loaders/ColladaLoader.js";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { MTLLoader } from "three/examples/jsm/loaders/MTLLoader.js";
import { OBJLoader } from "three/examples/jsm/loaders/OBJLoader.js";
import { STLLoader } from "three/examples/jsm/loaders/STLLoader.js";
import URDFLoader, { type URDFRobot } from "urdf-loader";

type MeshDone = (mesh: Object3D, error?: Error) => void;

function loadObj(path: string, manager: LoadingManager, done: MeshDone): void {
  const base = path.slice(0, path.lastIndexOf("/") + 1);
  const filename = path.slice(path.lastIndexOf("/") + 1);
  const materialUrl = `${base}${filename.replace(/\.obj(?:\?.*)?$/i, ".mtl")}`;
  const loadGeometry = (materials?: ReturnType<MTLLoader["parse"]>) => {
    const loader = new OBJLoader(manager);
    if (materials) loader.setMaterials(materials);
    loader.load(path, (object) => {
      const meshes: Mesh[] = [];
      object.traverse((child) => { if (child instanceof Mesh) meshes.push(child); });
      // URDFLoader assigns its material only when the returned object is a Mesh.
      // Normalized fixture OBJ files are one visual mesh each, so preserve that
      // mesh rather than wrapping it in OBJLoader's group.
      done(meshes.length === 1 ? meshes[0] : object);
    }, undefined, (error) => done(new Object3D(), error instanceof Error ? error : new Error(String(error))));
  };
  new MTLLoader(manager).load(materialUrl, (materials) => { materials.preload(); loadGeometry(materials); }, undefined, () => loadGeometry());
}

function loadMesh(path: string, manager: LoadingManager, done: MeshDone): void {
  const pathname = path.split(/[?#]/, 1)[0].toLowerCase();
  if (pathname.endsWith(".obj")) { loadObj(path, manager, done); return; }
  if (pathname.endsWith(".stl")) {
    new STLLoader(manager).load(path, (geometry) => done(new Mesh(geometry)), undefined, (error) => done(new Object3D(), error instanceof Error ? error : new Error(String(error))));
    return;
  }
  if (pathname.endsWith(".dae")) {
    new ColladaLoader(manager).load(path, (result) => result ? done(result.scene) : done(new Object3D(), new Error(`Empty Collada file: ${path}`)), undefined, (error) => done(new Object3D(), error instanceof Error ? error : new Error(String(error))));
    return;
  }
  if (pathname.endsWith(".glb") || pathname.endsWith(".gltf")) {
    new GLTFLoader(manager).load(path, (result) => done(result.scene), undefined, (error) => done(new Object3D(), error instanceof Error ? error : new Error(String(error))));
    return;
  }
  done(new Object3D(), new Error(`Unsupported URDF mesh format: ${path}`));
}

export function UrdfModel({ url, initialJointsRad, onClick }: { url: string; initialJointsRad?: Record<string, number>; onClick: (event: { stopPropagation: () => void }) => void }) {
  const invalidate = useThree((state) => state.invalidate);
  const [model, setModel] = useState<URDFRobot | null>(null);
  const [error, setError] = useState<string | null>(null);

  useEffect(() => {
    let active = true;
    setModel(null);
    setError(null);
    const manager = new LoadingManager(() => invalidate());
    const loader = new URDFLoader(manager);
    loader.parseCollision = false;
    loader.loadMeshCb = (path, meshManager, done) => loadMesh(path, meshManager, (object, meshError) => {
      object.traverse((child) => {
        if (child instanceof Mesh) { child.castShadow = true; child.receiveShadow = true; }
      });
      done(object, meshError);
      invalidate();
    });
    loader.load(url, (robot) => {
      if (!active) return;
      for (const [joint, angleRad] of Object.entries(initialJointsRad ?? {})) robot.setJointValue(joint, angleRad);
      setModel(robot);
      invalidate();
    }, undefined, (loadError) => {
      if (active) setError(loadError instanceof Error ? loadError.message : "Unable to load URDF");
    });
    return () => { active = false; };
  }, [initialJointsRad, invalidate, url]);

  if (error) return <Html center><div className="canvas-asset-status error" title={error}>URDF failed to load</div></Html>;
  if (!model) return <Html center><div className="canvas-asset-status">Loading URDF…</div></Html>;
  return <primitive object={model} onClick={onClick} />;
}

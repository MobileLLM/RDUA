import { describe, expect, it } from "vitest";
import { armFaceTokens, clientValidate, faceFootprintFits, jointFaceTokens, moduleFaceTokens, newDocument, rootModuleId, uniqueId } from "./domain";
import { articulationAssetUrl, workspaceToScene } from "./scene-adapters";

describe("robot face generation", () => {
  it("generates faces for integer arm cube counts", () => {
    const faces = armFaceTokens([2, 1, 1]);
    expect(faces).toHaveLength(6);
    expect(faces).toContain("+x");
    expect(faces).toContain("-z");
  });

  it("finds the root from child endpoints", () => {
    expect(rootModuleId({ modules: [{ id: "base", type: "joint" }, { id: "arm", type: "arm", size_units: [1, 1, 1] }], connections: [{ a: "base:+x", b: "arm:-x" }] })).toBe("base");
  });

  it("exposes six centered faces on a one-block joint", () => {
    expect(jointFaceTokens("+z")).toEqual(["+x", "-x", "+y", "-y", "+z", "-z"]);
  });

  it("exposes only the selected tool face", () => {
    expect(moduleFaceTokens({ id: "hand", type: "tool", profile: "parallel_gripper", mount_face: "-x" })).toEqual(["-x"]);
  });
});

describe("mount fit", () => {
  it("accepts a centered face and rejects a footprint beyond the region", () => {
    expect(faceFootprintFits([0.4, 0.3], [0, 0])).toBe(true);
    expect(faceFootprintFits([0.2, 0.2], [0.06, 0.06])).toBe(false);
  });
});

describe("editor policy", () => {
  it("accepts fractions and rejects non-positive sizes and controller overrides", () => {
    const diagnostics = clientValidate("robot", { grid_unit: 0.01, modules: [{ id: "bad", type: "axial_joint", kp: 3 }, { id: "arm", type: "arm", size_units: [1, -0.5, 1] }], connections: [] });
    expect(diagnostics.map((item) => item.code)).toEqual(expect.arrayContaining(["forbidden_module_type", "controller_override", "invalid_arm_size", "disconnected_topology"]));
  });

  it("creates stable unique IDs", () => {
    expect(uniqueId("arm", ["arm", "arm_2", "arm_3"])).toBe("arm_4");
  });

  it("creates task drafts in the current workspace-type format", () => {
    expect(newDocument("task", "new_task")).toMatchObject({ id: "new_task", schema_version: "2.1", workspace_type: "", robot: {}, scenario: { objects: [] } });
  });
});

describe("workspace scene assets", () => {
  it("maps repository URDF paths to the protected asset route", () => {
    const entity = { id: "window", type: "articulation", asset: { type: "urdf", path: "../../assets/objects/partnet/window/mobility.urdf" } };
    expect(articulationAssetUrl(entity)).toBe("/assets/objects/partnet/window/mobility.urdf");
    expect(workspaceToScene({ entities: [entity] }).objects[0]).toMatchObject({ assetUrl: "/assets/objects/partnet/window/mobility.urdf", scale: [1, 1, 1] });
  });

  it("maps PartNet model IDs and URL-encodes their file path", () => {
    expect(articulationAssetUrl({ asset: { type: "partnet", model_id: 101736 } })).toBe("/assets/objects/partnet/101736/mobility.urdf");
    expect(articulationAssetUrl({ asset: { type: "urdf", path: "../../assets/objects/my_asset/model one.urdf" } })).toBe("/assets/objects/my_asset/model%20one.urdf");
  });
});

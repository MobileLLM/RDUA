import { describe, expect, it } from "vitest";
import { armFaceTokens, clientValidate, jointFaceTokens, moduleFaceTokens, newDocument, rootModuleId, uniqueId } from "./domain";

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

describe("editor policy", () => {
  it("accepts fractions and rejects non-positive sizes and controller overrides", () => {
    const diagnostics = clientValidate({ grid_unit: 0.01, modules: [{ id: "bad", type: "axial_joint", kp: 3 }, { id: "arm", type: "arm", size_units: [1, -0.5, 1] }], connections: [] });
    expect(diagnostics.map((item) => item.code)).toEqual(expect.arrayContaining(["forbidden_module_type", "controller_override", "invalid_arm_size", "disconnected_topology"]));
  });

  it("creates stable unique IDs", () => {
    expect(uniqueId("arm", ["arm", "arm_2", "arm_3"])).toBe("arm_4");
  });

  it("creates a modular robot draft", () => {
    expect(newDocument()).toMatchObject({ schema_version: "6.0", grid_unit: 0.01, modules: [], connections: [] });
  });
});

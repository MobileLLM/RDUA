# ArmBot Module Visualization Assets

This directory contains visual mesh assets for the modular robot system used in
the workspace editor and simulation serializers.

## Module Types

### CAD Source and Export

The canonical source files are FreeCAD documents in `~/Downloads/ArmBot3D`.
Run the following from the repository root to recreate the mesh files after
changing the CAD source:

```sh
printf "exec(compile(open('tools/export_armbot_cad.py').read(), 'tools/export_armbot_cad.py', 'exec'))\n" | freecadcmd -c
```

The exporter centers every part on its module frame, converts FreeCAD
millimetres to metres, and writes OBJ.

The CAD joint is deliberately divided across the two physical links:

- `joint_0.obj` and `joint_motor.obj` belong to the stationary `root` link.
- `joint_1.obj` belongs to the rotating `moving` link.

This preserves the revolute kinematics. The 10 cm voxel lattice remains the
design and mounting grid, while simulation lays out visual and collision meshes
from the measured CAD bounds so joined ArmBot modules meet at their actual
mating faces.

The supplied motor CAD contains one disconnected terminal subassembly. The
exporter omits it because its placement is not constrained to the motor body.

`meshes/original/Gripper_Adapter.FCStd` is the canonical gripper-to-block
interface. Its exported `gripper_adapter.obj` is metre-scaled with its block
mounting plane at local z = 0 and its gripper plane at local z = 10 mm. The
`gloria_m` profile uses it as a fixed link between the terminal block and
the gripper base; the profile rotates this interface to the selected gripper
mount face.

### Arm Modules
- **Color**: RGB(0.92, 0.93, 0.94) - light gray/off-white (#EBEDEF)
- **Geometry**: Grid of FreeCAD arm cells, each within a 10cm cube with:
  - Cell size: 10cm grid unit
  - Visual envelope: approximately 84mm per side
  - Surface details and edge treatment defined by the CAD model
  - Multi-cell arms use the 84mm CAD pitch in the engine, so their faces touch
    without visual or collision gaps

### Joint Modules (Revolute/JointUnit)
- **Joint color**: RGB(0.44, 0.47, 0.51) - medium gray (#707882)
- **Shaft color**: RGB(0.22, 0.24, 0.27) - dark gray (#383D45)
- **Geometry**: `Joint-0`, CyberGear motor, and `Joint-1` CAD components.
  - The root housing is oriented with its motor cavity facing the moving half.
  - The motor interface on `Joint-1` faces the root housing.
  - CAD housing offsets use their measured faces, so the two parts meet at the
    hinge plane with no visible gap. External attachments are placed from the
    matching CAD-envelope faces rather than the 10cm lattice centers.
  - The motor is centered inside the root housing's mounting cavity and assigned
    to the root link.

### Axial Joint Modules
- **Colors**: Same as revolute joints
- **Geometry**: Two half-height blocks with Z-axis rotation
  - Lower block: 10cm × 10cm × 5cm, at z = -2.5cm
  - Upper block: 10cm × 10cm × 5cm, at z = +2.5cm
  - Shaft: Cylinder radius 9mm, length 4.8cm
  - Border radius: 8mm

### Swing Joint Modules
- **Colors**: Same as other joints
- **Geometry**: Triangular prism blocks
  - Isosceles right triangle cross-section
  - Visual scaled to 95% of collision geometry
  - Shaft: Cylinder radius 8mm, length 10cm along Y axis

## Mesh Format

All meshes use the rounded box procedural generation from `byorobotsim/sim/model/meshes.py`:
- Vertices and faces are computed deterministically
- Bevel segments: 3
- Consistent winding order for proper lighting

## Usage in Editor

The workspace editor (`tools/workspace_editor`) uses these specifications to render robot modules in the 3D preview. The actual simulation uses the same geometry definitions from `byorobotsim/sim/model/design.py`.

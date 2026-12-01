# ArmBot Mesh Assets

The OBJ meshes are grouped by purpose:

- [`meshes/real-hardware/`](meshes/real-hardware/) contains the original CAD
  exports for the arm housing, joint housings, motor, and gripper adapter.
- [`meshes/visual/`](meshes/visual/) contains the Robot Editor and simulation
  visuals, including the rounded arm cells, joint housings and output bands,
  and CAD-derived render meshes with their MTL files. The
  [`collision/`](meshes/visual/collision/) subfolder holds the simulation
  collision meshes.

[`manifest.json`](manifest.json) maps mesh IDs to paths relative to this
directory and declares their unit scales. CyberGear, passive, and RobStride 03
share `joint_housing.obj` and `joint_housing_band.obj` so the housing and band
can keep their own colors. CyberGear and passive use the 100 mm housing at 1×.
RobStride 03 scales both meshes by 1.3× for its 130 mm housing.

## Hardware CAD Exports

The hardware OBJ exports use metre coordinates in their module frames.

[`arm_housing.obj`](meshes/real-hardware/arm_housing.obj) is the detailed
FreeCAD export of the 84 mm arm cell. The manifest's `arm_cell` entry
references this mesh. The current simulator and Robot Editor render
[`arm_cell_smooth.obj`](meshes/visual/arm_cell_smooth.obj).

The CAD joint is deliberately divided across the two physical links:

- `joint_0.obj` and `joint_motor.obj` belong to the stationary `root` link.
- `joint_1.obj` belongs to the rotating `moving` link.

This preserves the revolute kinematics. The 10 cm voxel lattice remains the
design and mounting grid, while simulation lays out visual and collision meshes
from the measured CAD bounds so joined ArmBot modules meet at their actual
mating faces.

The supplied motor CAD contains one disconnected terminal subassembly. The
exporter omits it because its placement is not constrained to the motor body.

`meshes/real-hardware/gripper_adapter.obj` is the FreeCAD export of the
gripper-to-block interface. It is metre-scaled with its block
mounting plane at local z = 0 and its gripper plane at local z = 10 mm. The
`gloria_m` profile uses it as a fixed link between the terminal block and
the gripper base; the profile rotates this interface to the selected gripper
mount face.

## Module Types

### Arm Modules
- **Color**: RGB(0.92, 0.93, 0.94) - light gray/off-white (#EBEDEF)
- **Geometry**: Grid of simplified rounded arm cells sized from the CAD envelope:
  - Cell size: 10cm grid unit
  - Visual envelope: approximately 84mm per side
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

## Usage in Editor

The Robot Editor (`tools/robot_editor`) receives the same visual geometry and
mesh paths that the simulation resolves through
`byorobotsim/sim/core/robot.py`.

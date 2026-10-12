"""Validate robot mesh clearance before executing a trajectory chunk."""

from manipulation_tools.backends.mesh_collision import RobotMeshCheck as MeshCheck

from ..protocol import ToolError


class RobotCollisionError(ToolError):
    pass


class RobotMeshCheck(MeshCheck):
    def validate(self, chunk):
        for index, joints in enumerate(chunk):
            pairs = self.collisions(joints)
            if pairs:
                names = ", ".join(f"{a} / {b}" for a, b in pairs)
                raise RobotCollisionError(f"Robot mesh self-collision at trajectory waypoint {index}: {names}. "
                                "No motion executed for this chunk; choose another grasp or approach.")

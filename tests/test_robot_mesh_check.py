"""Regression for planning spheres missing a real robot mesh collision."""

from pathlib import Path
import tempfile
import unittest

from controller.tools.motion.collision import RobotMeshCheck
from controller.tools.protocol import ToolError


class RobotMeshCheckTests(unittest.TestCase):
    def checker(self, exclusions=()):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        Path(directory.name, "robot.urdf").write_text('''<robot name="test">
            <link name="base"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
            <link name="tip"><collision><geometry><box size="0.2 0.2 0.2"/></geometry></collision></link>
            <joint name="slide" type="prismatic"><parent link="base"/><child link="tip"/>
                <axis xyz="1 0 0"/><limit lower="0" upper="2" effort="10" velocity="1"/>
            </joint>
        </robot>''')
        return RobotMeshCheck({"asset_root": directory.name, "urdf": "robot.urdf",
                               "locked_joints": {}, "collision_exclusions": exclusions})

    def test_rejects_intermediate_collision_even_with_clear_endpoints(self):
        checker = self.checker()
        self.assertEqual(checker.collisions({"slide": 2}), [])
        with self.assertRaisesRegex(ToolError, "waypoint 1.*base / tip"):
            checker.validate([{"slide": 2}, {"slide": .4}, {"slide": 2}])
        checker.validate([{"slide": 1}, {"slide": 2}])

    def test_respects_declared_collision_exclusions(self):
        self.checker([["base", "tip"]]).validate([{"slide": 0}])

    def test_welded_mount_chain_ignores_contact_but_checks_moving_links(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        Path(directory.name, "robot.urdf").write_text('''<robot name="mount">
            <link name="hand_spacer"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
            <link name="hand"/>
            <link name="hand__adapter"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
            <link name="tip"><collision><geometry><box size="0.2 0.2 0.2"/></geometry></collision></link>
            <joint name="mount" type="fixed"><parent link="hand_spacer"/><child link="hand"/></joint>
            <joint name="adapter" type="fixed"><parent link="hand"/><child link="hand__adapter"/></joint>
            <joint name="slide" type="prismatic"><parent link="hand__adapter"/><child link="tip"/>
                <axis xyz="1 0 0"/><limit lower="0" upper="2" effort="10" velocity="1"/>
            </joint>
        </robot>''')
        checker = RobotMeshCheck({"asset_root": directory.name, "urdf": "robot.urdf",
                                 "locked_joints": {}, "collision_exclusions": []})
        checker.validate([{"slide": 2}, {"slide": 1}])
        with self.assertRaisesRegex(ToolError, "hand__adapter / tip"):
            checker.validate([{"slide": 0}])


if __name__ == "__main__":
    unittest.main()

import tempfile
import unittest
from pathlib import Path
import xml.etree.ElementTree as ET

import trimesh

from asset_loop import quality


class MassTests(unittest.TestCase):
    def test_union_does_not_double_count_overlap(self):
        body = trimesh.creation.box(extents=[1, 1, 1])
        handle = trimesh.creation.box(extents=[1, 1, 1])
        handle.apply_translation([0.5, 0, 0])
        with tempfile.TemporaryDirectory() as temp:
            scene = Path(temp) / "scene.xml"
            scene.write_text('<mujoco><worldbody><body name="mug">'
                             '<inertial pos="0 0 0" mass="1" fullinertia="1 1 1 0 0 0"/>'
                             '</body></worldbody></mujoco>', encoding="utf8")
            volume = quality.author_mass(scene, body, handle, 2.)
            self.assertAlmostEqual(volume, 1.5, places=6)
            inertial = ET.parse(scene).find(".//inertial")
            self.assertAlmostEqual(float(inertial.get("mass")), 3., places=6)

    def test_solid_box_is_not_an_open_vessel(self):
        box = trimesh.creation.box(extents=[1, 1, 1])
        handle = trimesh.creation.box(extents=[.1, .1, .1])
        self.assertFalse(quality.vessel(box, handle)["pass_"])


if __name__ == "__main__":
    unittest.main()

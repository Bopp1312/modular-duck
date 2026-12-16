"""Regression checks for Nero's current primitive URDF, in metres."""

from itertools import combinations
from math import pi
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


def vector(element, key):
    x, y, z = map(float, element.attrib[key].split())
    return x, y, z


class NeroGeometry(unittest.TestCase):
    def setUp(self):
        self.robot = ET.parse(Path(__file__).with_name("robot.urdf")).getroot()

    def test_wheels(self):
        self.assertEqual(len(self.robot.findall("joint")), 2)
        for side, sign in (("left", 1), ("right", -1)):
            with self.subTest(side=side):
                name = side + "_wheel"
                joint = self.robot.find(f"joint[@name='{name}_joint']")
                self.assertEqual(joint.get("type"), "continuous")
                self.assertEqual(joint.find("parent").get("link"), "base_link")
                self.assertEqual(joint.find("child").get("link"), name)
                self.assertEqual(vector(joint.find("axis"), "xyz"), (0, 1, 0))
                self.assertEqual(vector(joint.find("origin"), "xyz"),
                                 (0, sign * 0.06125, 0))
                wheel = self.robot.find(f"link[@name='{name}']")
                for kind in ("visual", "collision"):
                    shape = wheel.find(kind)
                    roll, pitch, yaw = vector(shape.find("origin"), "rpy")
                    self.assertAlmostEqual(roll, -pi / 2)
                    self.assertEqual((pitch, yaw), (0, 0))
                    cylinder = shape.find("geometry/cylinder")
                    self.assertEqual(float(cylinder.get("radius")), 0.0335)
                    self.assertEqual(float(cylinder.get("length")), 0.017)

    def test_chassis_boxes(self):
        body = self.robot.find("link[@name='base_link']")
        boxes = {}
        for name in ("plate", "battery", "computer", "left_servo", "right_servo"):
            for kind in ("collision", "visual"):
                shape = body.find(f"{kind}[@name='{name}_{kind}']")
                origin = shape.find("origin")
                self.assertIsNone(origin.get("rpy"), "Box check assumes aligned axes")
                center = vector(origin, "xyz")
                size = vector(shape.find("geometry/box"), "size")
                self.assertTrue(all(d > 0 for d in size))
                self.assertEqual(boxes.setdefault(name, (center, size)), (center, size))
        self.assertEqual(boxes["plate"][1], (0.005, 0.100, 0.150))
        # Face contact is expected at the mounting plate.
        for a, b in combinations(boxes, 2):
            ca, sa = boxes[a]
            cb, sb = boxes[b]
            gaps = [abs(x - y) - (u + v) / 2 for x, y, u, v in zip(ca, cb, sa, sb)]
            self.assertGreaterEqual(max(gaps), -1e-9, f"{a} overlaps {b}")


if __name__ == "__main__":
    unittest.main()

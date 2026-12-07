"""The Gazebo practice world must lay out the course the local mission is configured for.

config/course-gazebo-practice.json (Gazebo, east/north from the spawn) and
config/autonomy-course.json (mission, x right and y forward from the dock) are
separate files. These checks fail when they diverge, so Gazebo results stay
comparable with the seeded mission harness.
"""

import math
import unittest

from mission_harness import practice_markers
from roboat.missions.mission_config import load_course as load_mission_course
from sim.gazebo.course import load_course as load_gazebo_course


def mission_frame(course, east, north):
    """Gazebo ENU meters to the mission frame: x right of the spawn heading, y forward."""
    east0, north0, yaw_deg = course.spawn_enu
    yaw = math.radians(yaw_deg)  # Counterclockwise from east.
    de, dn = east - east0, north - north0
    return de * math.sin(yaw) - dn * math.cos(yaw), de * math.cos(yaw) + dn * math.sin(yaw)


def mission_heading(a, b):
    """Mission heading (degrees clockwise from the start heading) from point a to point b."""
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


class GazeboCourseMatchesMissionTest(unittest.TestCase):
    def setUp(self):
        self.gazebo = load_gazebo_course()
        self.mission = load_mission_course()
        self.tasks = {task["task"]: task for task in self.mission.tasks}
        self.gate = [mission_frame(self.gazebo, b.east_m, b.north_m) for b in self.gazebo.gate]
        self.slalom = [mission_frame(self.gazebo, b.east_m, b.north_m) for b in self.gazebo.slalom]

    def test_frame_conversion(self):
        course = type("Course", (), {"spawn_enu": (1.0, 2.0, 90.0)})()
        right, forward = mission_frame(course, 1.0, 5.0)  # 3 m north of a north-facing spawn.
        self.assertAlmostEqual(right, 0.0)
        self.assertAlmostEqual(forward, 3.0)
        right, forward = mission_frame(course, 2.0, 2.0)  # 1 m east is to starboard.
        self.assertAlmostEqual(right, 1.0)
        self.assertAlmostEqual(forward, 0.0)

    def test_buoy_radius(self):
        self.assertEqual(self.gazebo.buoy_radius_m, self.mission.raw["buoy_radius_m"])

    def test_gate_colors_sides_and_width(self):
        task = self.tasks["gate"]
        port, starboard = self.gazebo.gate
        self.assertEqual([port.color, starboard.color], task["colors"])  # colors[0] is the port buoy.
        (port_x, port_y), (starboard_x, starboard_y) = self.gate
        self.assertLess(port_x, starboard_x)
        self.assertAlmostEqual(port_y, starboard_y)  # The gate faces the start heading.
        width = math.dist(*self.gate)
        self.assertGreaterEqual(width, task["width_m"][0])
        self.assertLessEqual(width, task["width_m"][1])
        self.assertGreater(port_y, 0)

    def test_slalom_count_colors_sides_spacing_and_heading(self):
        task = self.tasks["slalom"]
        self.assertEqual(len(self.gazebo.slalom), len(task["sides"]))
        self.assertEqual({buoy.color for buoy in self.gazebo.slalom}, {task["color"]})
        # Gazebo pass_side is the vessel's side of the buoy; mission "starboard" passes to its right.
        self.assertEqual([buoy.pass_side for buoy in self.gazebo.slalom], task["sides"])
        for a, b in zip(self.slalom, self.slalom[1:]):
            self.assertGreaterEqual(math.dist(a, b), task["min_spacing_m"])
            self.assertAlmostEqual(mission_heading(a, b), task["heading_deg"] % 360)
        self.assertGreater(self.slalom[0][1], max(y for _, y in self.gate))

    def test_layout_is_the_mission_harness_course(self):
        markers = practice_markers(radius=self.mission.raw["buoy_radius_m"])
        expected = [(m.label, round(m.x, 9), round(m.y, 9)) for m in markers]
        buoys = self.gazebo.gate + self.gazebo.slalom
        actual = [(b.color, round(x, 9), round(y, 9)) for b, (x, y) in zip(buoys, self.gate + self.slalom)]
        self.assertEqual(actual, expected)


if __name__ == "__main__":
    unittest.main()

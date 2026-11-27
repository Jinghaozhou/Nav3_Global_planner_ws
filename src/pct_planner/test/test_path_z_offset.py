"""Exercise the ROS plan callback without loading native planner/map resources."""
from types import SimpleNamespace
import unittest

import numpy as np
from builtin_interfaces.msg import Time
from pct_planner_interfaces.srv import Plan
from pct_planner.ros.planner_node import PCTPlannerNode


class PathHeightOffsetTest(unittest.TestCase):
    def call(self, offset):
        trajectory = np.array([[1., 2., 3.], [2., 3., 4.]])
        trajectory.flags.writeable = False
        queries, published, errors = [], [], []

        def plan(start, goal):
            queries.append((start.copy(), goal.copy()))
            return trajectory

        clock = SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=42)))
        node = SimpleNamespace(
            _point=PCTPlannerNode._point,
            _ensure_planner=lambda: SimpleNamespace(plan=plan),
            _value=lambda name: offset,
            get_clock=lambda: clock,
            get_logger=lambda: SimpleNamespace(info=lambda message: None, error=errors.append),
            path_pub=SimpleNamespace(publish=published.append))
        request = Plan.Request()
        for message, xyz in [(request.start, (1., 2., 3.)), (request.goal, (2., 3., 4.))]:
            message.header.frame_id = 'map'
            message.pose.position.x, message.pose.position.y, message.pose.position.z = xyz
            message.pose.orientation.w = 1.
        response = PCTPlannerNode.handle_plan(node, request, Plan.Response())
        return response, trajectory, queries, published, errors

    def test_zero_preserves_native_output(self):
        response, native, queries, published, errors = self.call(0.)
        self.assertTrue(response.success, errors)
        np.testing.assert_allclose([[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                                    for p in response.path.poses], native)
        self.assertEqual(response.path.header.frame_id, 'map')
        self.assertEqual(len(published), 1)

    def test_offset_changes_only_output_height(self):
        response, native, queries, published, errors = self.call(-.333)
        self.assertTrue(response.success, errors)
        output = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                           for p in response.path.poses])
        np.testing.assert_allclose(output[:, :2], native[:, :2])
        np.testing.assert_allclose(output[:, 2], native[:, 2]-.333)
        np.testing.assert_array_equal(native, [[1., 2., 3.], [2., 3., 4.]])
        np.testing.assert_array_equal(queries[0][0], [1., 2., 3.])
        np.testing.assert_array_equal(queries[0][1], [2., 3., 4.])
        self.assertFalse(native.flags.writeable)

    def test_nonfinite_offset_returns_failure_and_clears_path(self):
        for offset in (float('nan'), float('inf'), -float('inf')):
            with self.subTest(offset=offset):
                response, _, _, published, errors = self.call(offset)
                self.assertFalse(response.success)
                self.assertEqual(len(response.path.poses), 0)
                self.assertEqual(len(published[-1].poses), 0)
                self.assertIn('finite', errors[-1])


if __name__ == '__main__':
    unittest.main()

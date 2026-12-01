import unittest

from navigation_goal_guard import goal_is_active


class NavigationGoalGuardTest(unittest.TestCase):
    def test_goal_is_active_when_goal_handle_exists(self):
        self.assertTrue(goal_is_active(object(), None))

    def test_goal_is_active_when_goal_name_is_waiting_for_acceptance(self):
        self.assertTrue(goal_is_active(None, "p5"))

    def test_goal_is_inactive_after_handle_and_name_are_cleared(self):
        self.assertFalse(goal_is_active(None, None))
        self.assertFalse(goal_is_active(None, ""))


if __name__ == "__main__":
    unittest.main()

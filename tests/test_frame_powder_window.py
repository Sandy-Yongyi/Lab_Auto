import unittest
from types import SimpleNamespace

from model.motionplan.MotionOutFxFramePlanning import MotionOutFxFramePlanning
from model.plc.MovingFrameData import create_axis_list
from tests.test_motion_out_fx_frame_planning import (
    FakeMotionToTarget,
    FrameQueueStub,
    empty_frame,
    populated_frame,
)


class FramePowderWindowTests(unittest.TestCase):
    def setUp(self):
        self.machine = {
            "sn": 0, "type": "out_fx", "install_orietation": "left",
            "axis_type": ["z", "y", "x1", "x2"], "origin_pos": [1000, 1500],
            "z_position": 300, "x_position": 100,
            "y_move_min": 0, "y_move_max": 100,
            "out_down_y_offset": 0, "out_up_y_offset": 100,
            "out_z_front_offset": 50, "out_z_after_offset": 50,
            "out_front_x_offset": 50, "x_pos_speed": 200, "y_recip_speed": 100,
            "max_limit_speed": [250, 400, 500], "min_limit_pos": [0, 0, 0],
            "max_limit_pos": [900, 430, 1000], "safe_pos": [0, 0, 0],
        }
        self.plc = SimpleNamespace(AxisList=create_axis_list(), ChainStatus="moving_forward")

    def commands(self, mode, offset, frames, **spray_overrides):
        planner = MotionOutFxFramePlanning(
            spray_cfg={"frame_x_interpolation_enabled": mode,
                       "frame_x_slow_in_out_enabled": 0,
                       "frame_x_no_data_target_mode": 1,
                       "frame_x_dynamic_speed_mode": 0,
                       **spray_overrides},
            read_data_cfg={"z_threshold": 10, "y_threshold": 10},
            motion_to_target=FakeMotionToTarget(),
        )
        cmds, _, stop_chain = planner.auto_out_fx_move(
            self.machine, {"x_status_offset": offset}, self.plc, FrameQueueStub(frames),
        )
        self.assertFalse(stop_chain)
        return cmds

    def test_advance_changes_only_opening_and_keeps_positioning_targets(self):
        # Original window: [25, 35]; 100 mm advance: front boundary 15.
        for mode in (0, 1):
            for index in (14, 15, 24, 25, 30, 35, 36, 45):
                with self.subTest(mode=mode, index=index):
                    frames = [empty_frame() for _ in range(60)]
                    frames[index] = populated_frame()
                    normal = self.commands(mode, 0, frames)
                    advanced = self.commands(mode, 100, frames)
                    for axis in ("x1", "x2"):
                        self.assertEqual(normal[axis].Status, int(25 <= index <= 35))
                        self.assertEqual(advanced[axis].Status, int(15 <= index <= 35))
                        self.assertEqual(advanced[axis].Pos, normal[axis].Pos)
                        self.assertEqual(advanced[axis].Speed, normal[axis].Speed)

    def test_advance_stays_per_gun_and_chain_stop_disables_powder(self):
        frames = [empty_frame() for _ in range(60)]
        frames[20] = populated_frame([(1050, 500, 800)])
        for mode in (0, 1):
            with self.subTest(mode=mode):
                advanced = self.commands(mode, 100, frames)
                self.assertEqual(advanced["x1"].Status, 1)
                self.assertEqual(advanced["x2"].Status, 0)
                self.plc.ChainStatus = "stopped"
                stopped = self.commands(mode, 100, frames)
                self.assertEqual(stopped["x1"].Status, 0)
                self.plc.ChainStatus = "moving_forward"

    def test_advance_clamps_at_queue_head_and_never_extends_tail(self):
        for mode in (0, 1):
            for index, expected in ((0, 1), (35, 1), (36, 0)):
                with self.subTest(mode=mode, index=index):
                    frames = [empty_frame() for _ in range(60)]
                    frames[index] = populated_frame()
                    cmds = self.commands(mode, 1000, frames)
                    self.assertEqual(cmds["x1"].Status, expected)

    def test_tracking_x_reciprocation_uses_same_opening_and_closing_boundaries(self):
        for index in (15, 25, 35, 36):
            with self.subTest(index=index):
                frames = [empty_frame() for _ in range(60)]
                frames[index] = populated_frame()
                planner = MotionOutFxFramePlanning(
                    spray_cfg={}, read_data_cfg={"z_threshold": 10},
                    motion_to_target=FakeMotionToTarget(),
                )
                window = planner.frame_helper.build_window(self.machine, {}, 0, len(frames))
                ranges = planner._calculate_static_global_x(self.machine, {}, frames, window)
                state = planner._get_state(0)
                cmds = planner._build_tracking_reciprocate_x_commands(
                    self.machine, {"x_status_offset": 100}, self.plc, state,
                    frames, window, ranges, True,
                )
                self.assertEqual(cmds["x1"].Status, int(15 <= index <= 35))

    def test_static_powder_uses_origin_to_current_y_with_configurable_margin(self):
        self.machine.update(origin_pos=[1420, 2000], y_move_max=300,
                            out_down_y_offset=300, out_up_y_offset=260)
        self.plc.AxisList[1].Pos = 200
        for margin in (0, 50, 80):
            lower, upper = 1420 - margin, 1620 + margin
            for point_y in (lower - 10, lower, 1520, upper, upper + 10):
                with self.subTest(margin=margin, point_y=point_y):
                    frames = [empty_frame() for _ in range(60)]
                    frames[30] = populated_frame([(point_y, 500, 800)])
                    cmds = self.commands(0, 0, frames, frame_x_static_spray_y_margin=margin)
                    self.assertEqual(cmds["x1"].Status, int(lower <= point_y <= upper))
                    # The wider X positioning search still contains this point.
                    self.assertEqual(cmds["x1"].Pos, 350)

    def test_static_powder_range_follows_current_y_on_up_and_down_strokes(self):
        self.machine.update(origin_pos=[1420, 2000], y_move_max=300,
                            out_down_y_offset=300, out_up_y_offset=260)
        frames = [empty_frame() for _ in range(60)]
        frames[30] = populated_frame([(1600, 500, 800)])
        for current_y, expected in ((100, 0), (200, 1), (100, 0)):
            with self.subTest(current_y=current_y):
                self.plc.AxisList[1].Pos = current_y
                self.assertEqual(self.commands(0, 0, frames)["x1"].Status, expected)

    def test_static_powder_uses_each_guns_own_origin(self):
        self.machine.update(origin_pos=[1170, 1420], y_move_max=300,
                            out_down_y_offset=300, out_up_y_offset=260)
        self.plc.AxisList[1].Pos = 200
        frames = [empty_frame() for _ in range(60)]
        frames[30] = populated_frame([(1600, 500, 800)])
        cmds = self.commands(0, 0, frames)
        self.assertEqual(cmds["x1"].Status, 0)
        self.assertEqual(cmds["x2"].Status, 1)

    def test_dynamic_powder_uses_exact_motion_search_range(self):
        self.machine.update(origin_pos=[1420, 2200], y_move_max=300,
                            out_down_y_offset=300, out_up_y_offset=260)
        self.plc.AxisList[1].Pos = 200
        # Dynamic motion range: 1420+200-300 .. 1420+200+260.
        for margin in (0, 500):
            for point_y, expected in ((1310, 0), (1320, 1), (1880, 1), (1890, 0)):
                with self.subTest(margin=margin, point_y=point_y):
                    frames = [empty_frame() for _ in range(60)]
                    frames[30] = populated_frame([(point_y, 500, 800)])
                    cmds = self.commands(1, 0, frames, frame_x_static_spray_y_margin=margin)
                    self.assertEqual(cmds["x1"].Status, expected)

    def test_negative_static_spray_margin_rejects_motion_config(self):
        planner = MotionOutFxFramePlanning(
            spray_cfg={"frame_x_static_spray_y_margin": -1},
            read_data_cfg={"z_threshold": 10}, motion_to_target=FakeMotionToTarget(),
        )
        frames = [empty_frame() for _ in range(60)]
        _, _, stop_chain = planner.auto_out_fx_move(self.machine, {}, self.plc, FrameQueueStub(frames))
        self.assertTrue(stop_chain)


if __name__ == "__main__":
    unittest.main()

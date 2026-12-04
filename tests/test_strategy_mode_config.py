import tomllib
import unittest
from pathlib import Path
from types import SimpleNamespace

from model.utils.StrategyUtil import strategy_name_from_code


class StrategyModeConfigTests(unittest.TestCase):
    def test_maps_supported_integer_codes(self):
        self.assertEqual(strategy_name_from_code(1), "frame_by_frame")
        self.assertEqual(strategy_name_from_code(2), "complete_workpiece")
        self.assertEqual(strategy_name_from_code(3), "continuous_bidirectional")

    def test_rejects_bool_string_and_unknown_code(self):
        for value in (True, "1", 0, 4, None):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    strategy_name_from_code(value)

    def test_mode_config_defaults_to_frame_by_frame(self):
        source = Path("model/tomls/ModeConfig.toml").read_text(encoding="utf-8")
        self.assertIn("strategy_name = 1", source)

    def test_mode_config_defaults_to_side_spraying(self):
        config = tomllib.loads(Path("model/tomls/ModeConfig.toml").read_text(encoding="utf-8-sig"))
        self.assertEqual(config.get("function_type"), 1)

    def test_top_bottom_function_is_only_effective_in_complete_workpiece_mode(self):
        from model.utils.StrategyUtil import get_spray_function_type

        for strategy, expected in (("frame_by_frame", 1), ("complete_workpiece", 2),
                                   ("continuous_bidirectional", 1)):
            with self.subTest(strategy=strategy):
                self.assertEqual(get_spray_function_type(strategy, {"function_type": 2}), expected)
        self.assertEqual(get_spray_function_type("complete_workpiece", {}), 1)

    def test_top_bottom_without_outside_produces_six_disabled_guns(self):
        from model.dataprocess.complete_workpiece.GunDistributor import GunDistributor
        from model.formats.complete_workpiece.BlockDataFormat import BlockData
        from model.utils.TomlLoader import TomlLoader

        machines = TomlLoader.load("model/tomls/MachineConfig2.toml")
        result = GunDistributor(machine_cfg=machines, function_type=2).distribute_for_machine(BlockData(), machines["1"])
        machine, = result.distribe_gun_list
        self.assertEqual([group.group_type for group in machine.gun_groups], ["up", "down"])
        guns = [gun for group in machine.gun_groups for gun in group.gundata_list]
        self.assertEqual([(gun.gun_y_upper, gun.gun_y_downer, gun.gun_y_enable) for gun in guns], [(0, 0, 0)] * 6)

    def test_top_bottom_non_cabinet_returns_six_disabled_zero_guns(self):
        from model.dataprocess.complete_workpiece.GunDistributor import GunDistributor
        from model.formats.complete_workpiece.BlockDataFormat import BlockData, OutsideData
        from model.utils.TomlLoader import TomlLoader

        machines = TomlLoader.load("model/tomls/MachineConfig2.toml")
        distributor = GunDistributor(machine_cfg=machines, function_type=2)
        machine_cfg = dict(machines["1"], out_up_y_offset=20, out_down_y_offset=10, spray_radius=10)
        block = BlockData(
            outside_data=[OutsideData(outside_x_min=0, outside_x_max=10, outside_y_min=1250, outside_y_max=1710)],
        )

        result = distributor.distribute_for_machine(block, machine_cfg)

        machine, = result.distribe_gun_list
        guns = sorted((gun for group in machine.gun_groups for gun in group.gundata_list), key=lambda gun: gun.gun_id)
        self.assertEqual([gun.gun_id for gun in guns], list(range(6)))
        self.assertEqual([(gun.gun_y_upper, gun.gun_y_downer, gun.gun_y_enable) for gun in guns], [(0, 0, 0)] * 6)

    def test_side_non_cabinet_distributes_outside_guns_only(self):
        from model.dataprocess.complete_workpiece.GunDistributor import GunDistributor
        from model.formats.complete_workpiece.BlockDataFormat import BlockData, InsideData, OutsideData
        from model.utils.TomlLoader import TomlLoader

        machines = TomlLoader.load("model/tomls/MachineConfig2.toml")
        distributor = GunDistributor(machine_cfg=machines, function_type=1)
        block = BlockData(
            outside_data=[OutsideData(outside_x_max=10, outside_y_min=1200, outside_y_max=1500, outside_z_max=500)],
            inside_data=[InsideData(inside_id=9)],
        )

        result = distributor.distribute_for_machine(block, machines["1"])

        self.assertEqual(len(result.distribe_gun_list), 1)
        outside, inside = result.distribe_gun_list[0].gun_groups
        self.assertEqual(outside.group_type, "outside")
        self.assertTrue(any(gun.gun_y_enable for gun in outside.gundata_list))
        self.assertEqual((inside.group_type, inside.group_id), ("inside", 0))
        self.assertEqual([gun.gun_y_enable for gun in inside.gundata_list], [0] * 6)
        self.assertEqual([part.inside_id for part in block.inside_data], [9])

    def test_top_bottom_placeholder_holds_xn_side_axes_without_spraying(self):
        from model.motionplan.MachineAxisMap import get_axis_map
        from model.motionplan.MotionCompleteWorkpiecePlanning import MotionCompleteWorkpiecePlanning
        from model.plc.MovingFrameData import AxisData, ReceiveMovingFrameData
        from model.utils.TomlLoader import TomlLoader

        machine = TomlLoader.load("model/tomls/MachineConfig2.toml")["1"]
        axis_index = get_axis_map("xn_side", "left")["x1"]
        plc_data = ReceiveMovingFrameData(Status=1, Operate=0b101)
        plc_data.AxisList[axis_index] = AxisData(Pos=120, Speed=50, Status=1)
        proc = SimpleNamespace(
            plc_data=plc_data,
            num_devices=2,
            machine_config={"1": machine},
            runtime_machine_config={},
            frame_queue_manager=SimpleNamespace(queues={}),
            last_operate_state=0,
            device_returning_to_origin={1: False},
            device_origin_complete={1: False},
        )

        frame = MotionCompleteWorkpiecePlanning(function_type=2).build_moving_frame(proc)

        self.assertEqual(frame.AxisList[axis_index], AxisData(Pos=120, Speed=0, Status=0))

    def test_main_frame_uses_cached_strategy(self):
        source = Path("control/MainFrameControl.py").read_text(encoding="utf-8")
        self.assertIn("self.strategy_name = strategy_name_from_code", source)
        self.assertIn("strategy_name = self.strategy_name", source)
        self.assertNotIn('validate_strategy_name("complete_workpiece")', source)


if __name__ == "__main__":
    unittest.main()

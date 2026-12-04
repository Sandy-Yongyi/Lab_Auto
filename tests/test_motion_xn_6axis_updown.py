import unittest
from types import SimpleNamespace

from model.formats.complete_workpiece.BlockDataFormat import (
    BlockData, DistribeGunData, GunGroupData, InsideData, JigData, OutsideData,
    SingleMachineData, SubInsideData,
)
from model.motionplan.MachineAxisMap import get_axis_map
from model.motionplan.MotionXN6AxisUpDownPlanning import MotionXN6AxisUpDownPlanning
from model.plc.MovingFrameData import AxisData, ReceiveMovingFrameData
from model.utils.TomlLoader import TomlLoader


class XN6AxisUpDownMotionTests(unittest.TestCase):
    def setUp(self):
        self.planner = MotionXN6AxisUpDownPlanning()
        self.machine = TomlLoader.load("model/tomls/MachineConfig2.toml")["1"]
        self.machine.update(z_position=0, x_position=0, out_z_front_offset=0, out_z_after_offset=0,
                            in_z_front_offset=0, in_z_after_offset=0,
                            out_front_x_offset=0, out_after_x_offset=0,
                            in_front_x_offset=0, in_after_x_offset=0)
        self.axis_map = get_axis_map("xn_side", "left")
        self.plc = SimpleNamespace(AxisList=ReceiveMovingFrameData().AxisList, ChainStatus="moving_forward")
        self.plc.AxisList[self.axis_map["z"]] = AxisData(Pos=25)
        self.block = BlockData(
            outside_data=[OutsideData(200, 700, 1000, 2000, 100, 1000)],
            jig_data=[JigData(jig_z_min=300, jig_z_max=400)],
            inside_data=[InsideData(0, [SubInsideData(0, 250, 650, 1200, 1800, 500, 750)])],
            distribe_gun_list=[SingleMachineData(1, [GunGroupData("up", 0, [
                DistribeGunData(0, 1, 100, 100, 0, "out_down"),
                DistribeGunData(1, 1, 200, 200, 0, "in_up", 0, 0),
                DistribeGunData(2, 1, 300, 300, 0, "out_up"),
            ])])],
        )

    def tick(self, chain, follow=True):
        self.block.fifo_frame_pos = chain + self.plc.AxisList[self.axis_map["z"]].Pos
        cmds, done, stop = self.planner.auto_xn_6axis_updown_machine_move(
            self.machine, {}, self.plc, [self.block],
        )
        if follow:
            for axis, command in cmds.items():
                self.plc.AxisList[self.axis_map[axis]] = command
        return cmds, done, stop

    def test_all_six_position_y_and_z_before_selected_guns_position_x_and_spray(self):
        guns = self.block.distribe_gun_list[0].gun_groups[0].gundata_list
        guns.extend(DistribeGunData(i, 0, 300, 300, 0) for i in range(3, 6))
        self.machine["safe_pos"] = [25, 0, 0, 0]
        axes, _, _ = self.tick(90)
        self.assertEqual([axes[f"y{i}"].Pos for i in range(1, 7)], [100, 200, 300, 300, 300, 300])
        self.assertTrue(all(axes[f"x{i}"].Speed == 0 for i in range(1, 7)))
        self.plc.AxisList[self.axis_map["z"]] = AxisData(Pos=50)
        self.block.fifo_frame_pos = 115
        axes, _, _ = self.planner.auto_xn_6axis_updown_machine_move(self.machine, {}, self.plc, [self.block])
        self.assertEqual(axes["z"].Pos, 25)
        self.assertTrue(all(axes[f"x{i}"].Speed == 0 for i in range(1, 7)))
        self.plc.AxisList[self.axis_map["z"]] = AxisData(Pos=25)
        axes, _, _ = self.tick(90)
        self.assertEqual([(axes[f"x{i}"].Pos, axes[f"x{i}"].Status) for i in (1, 2, 3)], [(100, 0)] * 3)
        self.assertTrue(all(axes[f"x{i}"] == AxisData() for i in (4, 5, 6)))
        self.plc.AxisList[self.axis_map["x3"]] = AxisData(Pos=0)
        axes, _, _ = self.tick(110)
        self.assertEqual([(axes[f"x{i}"].Pos, axes[f"x{i}"].Status) for i in (1, 2, 3)], [(100, 0)] * 3)
        for _ in range(3):
            axes, _, _ = self.tick(110)
        self.assertEqual([axes[f"x{i}"].Status for i in range(1, 7)], [1, 0, 1, 0, 0, 0])
        self.assertTrue(all(axes[f"x{i}"] == AxisData() for i in (4, 5, 6)))

    def test_return_waits_for_disabled_gun_x_before_moving_y_or_z(self):
        self.plc.ChainSpeed = 100
        self.plc.AxisList[self.axis_map["x6"]] = AxisData(Pos=300)
        self.plc.AxisList[self.axis_map["y6"]] = AxisData(Pos=250)
        axes, done, _ = self.tick(1000)
        self.assertFalse(done)
        self.assertEqual((axes["x6"].Pos, axes["x6"].Status), (0, 0))
        self.assertEqual((axes["y6"].Pos, axes["y6"].Speed), (250, 0))
        self.assertEqual((axes["z"].Pos, axes["z"].Speed), (25, 0))
        axes, done, _ = self.tick(1000)
        self.assertFalse(done)
        self.assertEqual((axes["y6"].Pos, axes["z"].Pos), (0, 0))

    def test_three_paths_jig_and_finish(self):
        for _ in range(3):
            axes, done, _ = self.tick(90)
        self.assertFalse(done)
        self.assertEqual([axes[f"y{i}"].Pos for i in (1, 2, 3)], [100, 200, 300])
        self.assertEqual([axes[f"x{i}"].Pos for i in (1, 2, 3)], [100, 100, 100])

        self.tick(100)
        axes, _, _ = self.tick(110)
        self.assertEqual([axes[f"x{i}"].Status for i in (1, 2, 3)], [1, 0, 1])
        axes, _, stop = self.tick(300)
        self.assertEqual((axes["x3"].Pos, axes["x3"].Status, stop), (100, 0, True))
        self.assertEqual(axes["x1"].Status, 1)
        self.tick(410)
        self.tick(510)
        axes, _, _ = self.tick(520)
        self.assertEqual([axes[f"x{i}"].Status for i in (1, 2, 3)], [1, 1, 1])

        axes, _, _ = self.tick(750)
        self.assertEqual([axes[f"x{i}"].Status for i in (1, 2, 3)], [1, 0, 1])
        self.assertEqual(axes["x2"].Pos, 100)
        _, done, _ = self.tick(1000)
        self.assertFalse(done)
        axes, done, _ = self.tick(1000)
        self.assertFalse(done)
        self.assertEqual(axes["z"].Pos, 0)
        _, done, _ = self.tick(1000)
        self.assertTrue(done)

    def test_plate_and_no_enabled_guns_complete_without_moving(self):
        self.block.outside_data[0].outside_x_max = 201
        axes, done, _ = self.tick(0)
        self.assertTrue(done)
        self.assertTrue(all(axis.Speed == axis.Status == 0 for axis in axes.values()))
        self.block.outside_data[0].outside_x_max = 700
        self.block.distribe_gun_list = []
        axes, done, _ = self.tick(0)
        self.assertTrue(done)
        self.assertTrue(all(axis.Speed == axis.Status == 0 for axis in axes.values()))

    def test_inside_gun_retracts_before_changing_y_between_columns(self):
        self.block.inside_data.append(InsideData(1, [SubInsideData(0, 260, 650, 1200, 1800, 750, 900)]))
        self.block.distribe_gun_list[0].gun_groups.append(GunGroupData("up", 1, [
            DistribeGunData(1, 1, 350, 350, 0, "in_up", 1, 0),
        ]))
        for _ in range(3):
            self.tick(90)
        self.tick(510)
        self.tick(520)
        axes, _, stop = self.tick(750)
        self.assertEqual((axes["x2"].Pos, axes["x2"].Status, axes["y2"].Pos), (100, 0, 200))
        self.assertTrue(stop)
        axes, _, stop = self.tick(750)
        self.assertEqual((axes["x2"].Pos, axes["x2"].Status, axes["y2"].Pos), (100, 0, 350))
        self.assertFalse(stop)

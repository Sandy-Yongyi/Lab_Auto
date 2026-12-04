import unittest

from model.dataprocess.complete_workpiece.gun_distributors.XN6AxisUpDOWNGunDistributor import (
    XN6AxisUpDOWNGunDistributor,
)
from model.formats.complete_workpiece.BlockDataFormat import BlockData, InsideData, OutsideData, SubInsideData


def inside_box(y_max, height=250, depth=250):
    return SubInsideData(
        subinside_y_min=y_max - height,
        subinside_y_max=y_max,
        subinside_z_min=0,
        subinside_z_max=depth,
    )


class XN6AxisUpDownGunDistributorTests(unittest.TestCase):
    def test_top_position_cannot_be_below_inside_when_bottom_is_first(self):
        self.config["origin_pos"] = [1090, 1390, 1690, 1990, 2290, 2590]
        self.config.update(out_down_y_offset=100, out_up_y_offset=100, in_up_y_offset=100)
        groups = self.distribute(1482, 2042, inside_box(1963, height=380, depth=498))
        self.assertEqual(self.gun_positions(groups), [(292, 1), (473, 1), (473, 1), (473, 0), (473, 0), (473, 0)])

    def test_top_keeps_assignments_when_shifting_cannot_reach_target(self):
        groups = self.distribute(1750, 2450, inside_box(2200))
        self.assertEqual(self.gun_positions(groups), [(0, 0), (0, 0), (150, 1), (300, 1), (300, 1), (300, 0)])

    def test_top_uses_lower_free_gun_when_it_reaches_target(self):
        groups = self.distribute(1450, 2250, inside_box(2050))
        self.assertEqual(self.gun_positions(groups), [(0, 0), (150, 1), (150, 0), (150, 1), (150, 1), (150, 0)])

    def test_next_guns_use_last_selected_gun_position(self):
        self.config["origin_pos"] = [1090, 1390, 1690, 1990, 2290, 2590]
        self.config.update(out_down_y_offset=100, out_up_y_offset=100, in_up_y_offset=100)
        groups = self.distribute(1667, 2698, inside_box(2525, height=682, depth=500))
        self.assertEqual(self.gun_positions(groups), [(0, 0), (177, 1), (177, 0), (435, 1), (508, 1), (508, 0)])

    def setUp(self):
        self.distributor = XN6AxisUpDOWNGunDistributor()
        self.config = {
            "type": "xn_side",
            "origin_pos": [1000, 1300, 1600, 1900, 2200, 2500],
            "max_limit_pos": [1000, 900, 900, 180],
        }

    def distribute(self, y_min, y_max, *inside):
        block = BlockData(
            outside_data=[OutsideData(outside_y_min=y_min, outside_y_max=y_max)],
            inside_data=[InsideData(subinside_datalist=list(inside))] if inside else [],
        )
        return self.distributor.distribute(block, self.config, spray_pos_tolerance=10)

    def gun_positions(self, groups):
        self.assertEqual([group.group_type for group in groups], ["up", "down"])
        guns = sorted((gun for group in groups for gun in group.gundata_list), key=lambda gun: gun.gun_id)
        self.assertEqual([gun.gun_id for gun in guns], list(range(6)))
        self.assertEqual([gun.gun_y_upper for gun in guns], [gun.gun_y_downer for gun in guns])
        return [(gun.gun_y_upper, gun.gun_y_enable) for gun in guns]

    def test_no_outside_returns_six_disabled_guns_even_with_inside(self):
        block = BlockData(inside_data=[InsideData(subinside_datalist=[inside_box(2200)])])
        groups = self.distributor.distribute(block, self.config, spray_pos_tolerance=10)
        self.assertEqual(self.gun_positions(groups), [(0, 0)] * 6)

    def test_external_targets_apply_offsets_and_park_skipped_guns(self):
        self.config.update(out_down_y_offset=10, out_up_y_offset=20, spray_radius=10)
        groups = self.distribute(1470, 2070)
        self.assertEqual(self.gun_positions(groups), [(0, 0), (150, 1), (150, 0), (200, 1), (200, 0), (200, 0)])
        self.assertEqual([gun.gun_id for gun in groups[1].gundata_list if gun.gun_y_enable], [1])

    def test_smallest_origin_gap_and_strict_comparison_select_bottom_gun(self):
        self.config["origin_pos"] = [1000, 1320, 1620, 1930, 2230, 2530]
        groups = self.distribute(1310, 2500)
        self.assertEqual([gun.gun_id for gun in groups[1].gundata_list], [0, 1])
        self.assertEqual(self.gun_positions(groups)[0:2], [(0, 0), (0, 0)])

    def test_inside_requires_both_clearances_and_uses_lowest_first(self):
        self.config.update(
            in_up_y_offset=30, in_down_y_offset=40, in_z_front_offset=50, in_z_after_offset=60, spray_radius=10,
        )
        groups = self.distribute(
            1460, 2790,
            inside_box(2390), inside_box(2000, height=90), inside_box(2150, depth=130),
            inside_box(2090, height=91, depth=131),
        )
        self.assertEqual(self.gun_positions(groups), [(0, 0), (150, 1), (150, 0), (150, 1), (150, 1), (300, 1)])

    def test_top_reserves_a_gun_by_shifting_assignments(self):
        cases = (
            (1450, 2800, [2050, 2350, 2650], [(0, 0), (150, 1), (450, 1), (450, 1), (450, 1), (450, 1)]),
            (1750, 3100, [2200, 2500, 2800], [(0, 0), (450, 1), (600, 1), (600, 1), (600, 1), (600, 1)]),
        )
        for bottom, top, inside_tops, expected in cases:
            with self.subTest(bottom=bottom):
                groups = self.distribute(bottom, top, *(inside_box(y) for y in inside_tops))
                self.assertEqual(self.gun_positions(groups), expected)

    def test_only_the_lowest_four_inside_tops_are_used(self):
        groups = self.distribute(1100, 2900, *(inside_box(y) for y in [2880, 2580, 2280, 1980, 1680, 1380]))
        self.assertEqual(self.gun_positions(groups), [(100, 1), (80, 1), (80, 1), (80, 1), (80, 1), (400, 1)])

    def test_each_inside_column_gets_its_own_six_gun_plan(self):
        block = BlockData(
            outside_data=[OutsideData(outside_y_min=1450, outside_y_max=2800)],
            inside_data=[
                InsideData(inside_id=4, subinside_datalist=[inside_box(2050, depth=20)]),
                InsideData(inside_id=9, subinside_datalist=[inside_box(2050)]),
                InsideData(subinside_datalist=[inside_box(2350)]),
            ],
        )

        groups = self.distributor.distribute(block, self.config)

        self.assertEqual([group.group_id for group in groups], [4, 4, 9, 9, 2, 2])
        self.assertEqual(self.gun_positions(groups[:2]), [(0, 0), (150, 1), (150, 0), (150, 0), (150, 0), (300, 1)])
        self.assertEqual(self.gun_positions(groups[2:4]), [(0, 0), (150, 1), (150, 0), (150, 1), (150, 0), (300, 1)])
        self.assertEqual(self.gun_positions(groups[4:]), [(0, 0), (150, 1), (150, 0), (150, 0), (150, 1), (300, 1)])

    def test_columns_share_exterior_guns_and_identify_inside_box(self):
        box = inside_box(2050)
        box.subinside_id = 7
        block = BlockData(
            outside_data=[OutsideData(outside_y_min=1450, outside_y_max=2250)],
            inside_data=[InsideData(inside_id=3), InsideData(inside_id=8, subinside_datalist=[box])],
        )

        first_up, first_down, second_up, second_down = self.distributor.distribute(block, self.config)

        for up, down in ((first_up, first_down), (second_up, second_down)):
            self.assertEqual([(g.gun_id, g.gun_y_upper) for g in up.gundata_list if g.spray_role == "out_up"], [(4, 150)])
            self.assertEqual([(g.gun_id, g.gun_y_upper) for g in down.gundata_list if g.spray_role == "out_down"], [(1, 150)])
        self.assertEqual([(g.gun_id, g.inside_id, g.subinside_id) for g in second_up.gundata_list
                          if g.spray_role == "in_up"], [(3, 8, 7)])

    def test_position_at_upper_limit_stays_enabled_and_above_limit_is_disabled(self):
        self.config["max_limit_pos"][1] = 300
        for top, enabled in [(2800, 1), (2801, 0)]:
            with self.subTest(top=top):
                self.assertEqual(self.gun_positions(self.distribute(1450, top))[-1], (300, enabled))

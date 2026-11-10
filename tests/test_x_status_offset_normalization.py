import unittest

from control.MachineConfigFrameControl import (
    _normalize_ui_values_for_save,
    _normalize_config_for_ui,
)
from model.utils.MachineConfigUtil import (
    get_machine_offset,
    normalize_machine_config_offsets,
    normalize_machine_offset_values,
)


class XStatusOffsetNormalizationTests(unittest.TestCase):
    def test_startup_preserves_zero_in_machine_and_flat_config(self):
        config = {"0": {"x_status_offset": 0, "flat": {"x_status_offset": 0}}}
        normalized = normalize_machine_config_offsets(config)["0"]
        self.assertEqual(normalized["x_status_offset"], 0)
        self.assertEqual(normalized["flat"]["x_status_offset"], 0)

    def test_ui_save_and_runtime_update_preserve_zero(self):
        config = {"x_status_offset": 0, "flat": {"x_status_offset": 0}}
        displayed = _normalize_config_for_ui(config)
        saved = _normalize_ui_values_for_save(displayed)
        updated = normalize_machine_offset_values(saved, fill_missing=False)
        for stage in (displayed, saved, updated):
            self.assertEqual(stage["x_status_offset"], 0)
            self.assertEqual(stage["flat"]["x_status_offset"], 0)

    def test_motion_reads_zero_and_runtime_zero_overrides_machine_value(self):
        self.assertEqual(get_machine_offset({"x_status_offset": 0}, "x_status_offset"), 0)
        self.assertEqual(
            get_machine_offset({"x_status_offset": 100}, "x_status_offset", {"x_status_offset": 0}),
            0,
        )

    def test_positive_values_and_invalid_defaults_remain_compatible(self):
        for value in (1, 100, "25"):
            with self.subTest(value=value):
                normalized = normalize_machine_offset_values({"x_status_offset": value})
                self.assertEqual(normalized["x_status_offset"], int(value))
        for value in (-1, None, "", "invalid"):
            with self.subTest(value=value):
                normalized = normalize_machine_offset_values({"x_status_offset": value})
                self.assertEqual(normalized["x_status_offset"], 100)
        self.assertEqual(normalize_machine_offset_values({})["x_status_offset"], 100)
        self.assertEqual(normalize_machine_offset_values({}, fill_missing=False), {})
        self.assertEqual(
            normalize_machine_offset_values({"out_front_x_offset": 0})["out_front_x_offset"],
            100,
        )


if __name__ == "__main__":
    unittest.main()

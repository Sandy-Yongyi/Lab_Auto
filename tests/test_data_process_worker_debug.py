import queue
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from control.DataProcessWorker import DataProcessWorker
from control.DataProcessingProcess import DataProcessingProcess
from control.PlcCommunicationProcess import PlcCommunicationProcess
from model.dataprocess.DataSplitting import DataSplitting
from model.dataprocess.complete_workpiece.DataFindBlocks import DataFindBlocks
from model.dataprocess.complete_workpiece.DataPartitionWholeCloud import DataPartitionWholeCloud
from model.formats.complete_workpiece.BlockDataFormat import BlockData, OutsideData


class DataProcessWorkerDebugTests(unittest.TestCase):
    def test_complete_workpiece_keeps_saved_z_span_as_outer_bounds_and_fifo(self):
        processor = DataProcessingProcess(queue.Queue(), queue.Queue())
        block = BlockData(fifo_frame_pos=681, outside_data=[OutsideData(outside_z_min=-4, outside_z_max=678)])
        processor._partition_points = Mock(return_value=block)
        points = np.array([[1700, 1800, 0], [2000, 2300, 691.5]])

        result = processor._build_block_data(points, 0, 1)

        outside = result.outside_data[0]
        self.assertEqual((outside.outside_z_min, outside.outside_z_max, result.fifo_frame_pos), (0, 692, 692))

    def test_workpiece_fifo_adds_initial_pulse_distance_once_before_quantized_updates(self):
        proc = PlcCommunicationProcess.__new__(PlcCommunicationProcess)
        block = BlockData(fifo_frame_pos=692)
        proc.frame_queue_manager = SimpleNamespace(queues={"right": {2: [{"data": block, "stop_pulse": 1000}]}})
        proc.plc_data = SimpleNamespace(ChainPulse=1087)
        proc.pulse_to_mm = 12.4
        proc.total_mm = 10000
        proc.workpiece_fifo_step_mm = 5
        proc.last_workpiece_chain_mm = {}
        proc.last_workpiece_chain_mm_residual = {}

        proc._sync_complete_workpiece_positions()
        self.assertEqual(block.fifo_frame_pos, 699)
        proc._sync_complete_workpiece_positions()
        self.assertEqual(block.fifo_frame_pos, 699)
        proc.plc_data.ChainPulse += 62
        proc._sync_complete_workpiece_positions()
        self.assertEqual(block.fifo_frame_pos, 704)

    def test_processing_process_selects_the_partition_algorithm(self):
        for mode in (1, 2, 3):
            with self.subTest(mode=mode):
                raw, output = queue.Queue(), queue.Queue()
                processor = DataProcessingProcess(raw, output)
                processor.process_config["find_boundary_type"] = mode
                raw.put({"all_data": np.array([[100, 1200, 0]])})
                block = BlockData()
                with (
                    patch.object(DataFindBlocks, "start_process", return_value=block) as legacy,
                    patch.object(DataPartitionWholeCloud, "process", return_value=block) as whole_cloud,
                    patch("control.DataProcessingProcess.check_and_rotate_log",
                          side_effect=lambda: setattr(processor, "shutdown_flag", True)),
                ):
                    processor.run()

                self.assertEqual(output.get_nowait(), 0)
                self.assertIs(output.get_nowait()["left"]["data"], block)
                self.assertEqual(legacy.call_count, int(mode != 3))
                self.assertEqual(whole_cloud.call_count, int(mode == 3))

    def setUp(self):
        self.temp_dir = tempfile.TemporaryDirectory()
        self.data_dir = Path(self.temp_dir.name)

    def tearDown(self):
        self.temp_dir.cleanup()

    def build_worker(self, translate_data_origin, strategy="frame_by_frame", data_name="sample.txt"):
        worker = DataProcessWorker.__new__(DataProcessWorker)
        worker.data_paths = str(self.data_dir)
        worker.data_name = data_name
        worker.strategy_name = strategy
        worker.read_data_config = {
            "translate_data_origin": translate_data_origin,
            "combined_x_min": 0,
            "combined_x_max": 2000,
            "combined_y_min": 1000,
            "combined_y_max": 2000,
            "x_threshold": 10,
            "y_threshold": 10,
            "z_threshold": 10,
            "max_pulse": 1000,
            "pulse_to_mm": 1,
            "draw_type": 2,
        }
        worker.process_config = dict(worker.read_data_config)
        worker.translate_data_origin = translate_data_origin
        worker.draw_type = 2
        worker.directions = ("left", "right")
        worker.data_split = DataSplitting()
        worker.all_frames = {}
        worker.current_frame_index = 0
        worker.max_frame_index = -1
        worker.current_pulse = 0
        worker.current_fifo = 0
        worker.max_fifo = 100
        worker.accum = {direction: [] for direction in worker.directions}
        worker.lidar_status = 0
        worker.machine_data_queue = queue.Queue()
        worker.pulse_queue = queue.Queue()
        worker.viz_queue = queue.Queue()
        return worker

    def write_points(self, file_name, rows):
        np.savetxt(self.data_dir / file_name, np.asarray(rows, dtype=float))

    def test_frame_mode_same_origin_uses_combined_file_for_all_directions(self):
        self.write_points("combined_sample.txt", [(111, 1200, 0), (222, 1200, 10)])
        self.write_points("left_sample.txt", [(333, 1200, 0)])
        self.write_points("right_sample.txt", [(444, 1200, 0)])
        worker = self.build_worker(translate_data_origin=1)

        worker._load_all_frames()

        self.assertEqual(worker.all_frames["left"][0][0, 0], 111)
        self.assertEqual(worker.all_frames["right"][0][0, 0], 111)
        self.assertEqual(len(worker.all_frames["left"]), 2)

    def test_frame_mode_different_origins_use_each_direction_file(self):
        self.write_points("combined_sample.txt", [(111, 1200, 0)])
        self.write_points("left_sample.txt", [(333, 1200, 0)])
        self.write_points("right_sample.txt", [(444, 1200, 0)])
        worker = self.build_worker(translate_data_origin=2)

        worker._load_all_frames()

        self.assertEqual(worker.all_frames["left"][0][0, 0], 333)
        self.assertEqual(worker.all_frames["right"][0][0, 0], 444)

    def test_frame_loading_preserves_empty_z_bins(self):
        self.write_points("left_sample.txt", [(100, 1200, 0), (200, 1200, 20)])
        self.write_points("right_sample.txt", [(300, 1200, 0), (400, 1200, 20)])
        worker = self.build_worker(translate_data_origin=2)

        worker._load_all_frames()

        self.assertEqual(len(worker.all_frames["left"]), 3)
        self.assertEqual(worker.all_frames["left"][1].shape, (0, 3))
        self.assertEqual(worker.all_frames["left"][2][0, 0], 200)

    def test_fifo_must_advance_and_each_step_sends_the_next_frame(self):
        worker = self.build_worker(translate_data_origin=2)
        worker.all_frames = {
            "left": [
                np.asarray([(100, 1200, 0)], dtype=float),
                np.asarray([(200, 1200, 10)], dtype=float),
            ],
            "right": [
                np.asarray([(300, 1200, 0)], dtype=float),
                np.asarray([(400, 1200, 10)], dtype=float),
            ],
        }

        sent_count = worker._process_fifo_advance(last_fifo=0, current_fifo=0)
        self.assertEqual(sent_count, 0)
        self.assertTrue(worker.machine_data_queue.empty())

        sent_count = worker._process_fifo_advance(last_fifo=0, current_fifo=2)
        self.assertEqual(sent_count, 2)
        first_packet = worker.machine_data_queue.get_nowait()
        second_packet = worker.machine_data_queue.get_nowait()
        self.assertEqual((first_packet["fifo"], second_packet["fifo"]), (1, 2))
        self.assertEqual((first_packet["repeat_count"], second_packet["repeat_count"]), (1, 1))
        self.assertEqual(self.get_first_x_min(first_packet["left"]), 100)
        self.assertEqual(self.get_first_x_min(second_packet["left"]), 200)
        self.assertEqual(worker.current_frame_index, 2)

    def test_complete_mode_same_origin_sends_combined_data_once(self):
        self.write_points("combined_sample.txt", [(111, 1200, 0)])
        self.write_points("left_sample.txt", [(333, 1200, 0)])
        self.write_points("right_sample.txt", [(444, 1200, 0)])
        worker = self.build_worker(
            translate_data_origin=1,
            strategy="complete_workpiece",
        )

        with patch("control.DataProcessWorker.time.sleep", return_value=None):
            worker._process_complete_workpieces()

        raw_data = worker.machine_data_queue.get_nowait()
        self.assertEqual(raw_data["translate_data_origin"], 1)
        self.assertEqual(raw_data["all_data"][0, 0], 111)
        self.assertNotIn("left_data", raw_data)
        self.assertNotIn("right_data", raw_data)
        self.assertIn("left_stop_pulse", raw_data)
        self.assertIn("right_stop_pulse", raw_data)
        self.assertTrue(worker.machine_data_queue.empty())

    def test_complete_mode_different_origins_sends_each_direction(self):
        self.write_points("combined_sample.txt", [(111, 1200, 0)])
        self.write_points("left_sample.txt", [(333, 1200, 0)])
        self.write_points("right_sample.txt", [(444, 1200, 0)])
        worker = self.build_worker(
            translate_data_origin=2,
            strategy="complete_workpiece",
        )

        with patch("control.DataProcessWorker.time.sleep", return_value=None):
            worker._process_complete_workpieces()

        raw_data = worker.machine_data_queue.get_nowait()
        self.assertEqual(raw_data["translate_data_origin"], 2)
        self.assertNotIn("all_data", raw_data)
        self.assertEqual(raw_data["left_data"][0, 0], 333)
        self.assertEqual(raw_data["right_data"][0, 0], 444)

    def test_complete_mode_without_name_groups_files_by_shared_suffix(self):
        self.write_points("left_first.txt", [(101, 1200, 0)])
        self.write_points("right_first.txt", [(201, 1200, 0)])
        self.write_points("left_second.txt", [(102, 1200, 0)])
        self.write_points("right_second.txt", [(202, 1200, 0)])
        worker = self.build_worker(
            translate_data_origin=2,
            strategy="complete_workpiece",
            data_name=None,
        )

        with patch("control.DataProcessWorker.time.sleep", return_value=None):
            worker._process_complete_workpieces()

        first_packet = worker.machine_data_queue.get_nowait()
        second_packet = worker.machine_data_queue.get_nowait()
        self.assertEqual(first_packet["left_data"][0, 0], 101)
        self.assertEqual(first_packet["right_data"][0, 0], 201)
        self.assertEqual(second_packet["left_data"][0, 0], 102)
        self.assertEqual(second_packet["right_data"][0, 0], 202)

    def test_folder_replay_waits_for_processing_then_pauses_between_point_clouds(self):
        self.write_points("combined_first.txt", [(111, 1200, 0)])
        self.write_points("combined_second.txt", [(222, 1200, 0)])
        worker = self.build_worker(1, strategy="complete_workpiece", data_name=None)
        worker.debug_processing_done = Mock()
        events = []

        def complete_processing(timeout):
            self.assertTrue(worker.machine_data_queue.qsize() == 1)
            packet = worker.machine_data_queue.get_nowait()
            events.append(("processed", int(packet["all_data"][0, 0])))
            return True

        worker.debug_processing_done.wait.side_effect = complete_processing
        with patch.object(worker, "_heartbeat_sleep", side_effect=lambda seconds: events.append(("sleep", seconds))):
            worker._process_complete_workpieces()

        self.assertEqual(events[:3], [("processed", 111), ("sleep", 30), ("processed", 222)])
        self.assertTrue(all(event != ("sleep", 30) for event in events[3:]))

    @staticmethod
    def get_first_x_min(axis_frame):
        return next(
            row.V_Axis_Min
            for row in axis_frame.FrameData
            if row.H_Axis not in (None, 0)
        )


if __name__ == "__main__":
    unittest.main()

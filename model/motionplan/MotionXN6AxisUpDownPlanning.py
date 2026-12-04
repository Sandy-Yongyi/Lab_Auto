from dataclasses import dataclass
from model.dataprocess.complete_workpiece.gun_distributors.BaseGunDistributor import BaseGunDistributor
from model.motionplan.MachineAxisMap import get_axis_map, get_axis_position_limits, get_axis_safe_pos, get_axis_speed_limit
from model.motionplan.MotionReciprocate import MotionReciprocate
from model.motionplan.MotionToTarget import MotionToTarget
from model.motionplan.motionutil.AxisLimits import build_axis, clamp_to_limit_yx
from model.motionplan.motionutil.WorkpieceMotionHelper import WorkpieceMotionHelper
from model.utils.TomlLoader import TomlLoader


@dataclass(frozen=True)
class SprayWindow:
    front: int
    rear: int
    x_min: int
    x_max: int
    y: int
    role: str


class MotionXN6AxisUpDownPlanning:
    def __init__(self):
        self.positioning = MotionToTarget()
        self.reciprocate = MotionReciprocate()
        self.process_cfg = TomlLoader.load("model/tomls/ProcessConfig.toml")
        self.workpieces = {}

    def reset_motion_state(self, sn=None):
        WorkpieceMotionHelper.reset_state(self.workpieces, sn)

    def auto_xn_6axis_updown_machine_move(self, machine_cfg, runtime_cfg, plc_data, frame_queue):
        sn = int(machine_cfg.get("sn", -1))
        block = WorkpieceMotionHelper.peek_first_block(frame_queue)
        cmds = self.positioning.hold_current_position(machine_cfg, plc_data)
        if block is None:
            self.reset_motion_state(sn)
            return cmds, False, False
        if not BaseGunDistributor.check_if_cabinet(
            block, *(self.process_cfg.get(key, 300) for key in ("x_range", "y_range", "z_range"))
        ):
            self.reset_motion_state(sn)
            return cmds, True, False

        ctx = WorkpieceMotionHelper.build_block_context(machine_cfg, runtime_cfg, plc_data, block)
        axis_map = get_axis_map(machine_cfg["type"], machine_cfg.get("install_orietation", "left"))
        state = self.workpieces.get(sn)
        if state is None or state["block"] is not block:
            state = self._plan(ctx, sn)
            self.workpieces[sn] = state
        if not state["position_y"]:
            return cmds, True, False

        chain = ctx["fifo_frame_pos"] - self._position(ctx, axis_map, "z")
        x_axes = [f"x{i}" for i in range(1, 7)]
        if state["returning"] or chain >= state["rear"]:
            state["returning"] = True
            # Hold Y and Z until every gun has retracted to its safe X position.
            for axis in x_axes:
                cmds[axis] = self._axis(ctx, axis, get_axis_safe_pos(machine_cfg, axis), "x_pos_speed")
            if not all(self._arrived(ctx, axis_map, axis, cmds[axis].Pos) for axis in x_axes):
                return cmds, False, False
            safe, done = self.positioning.move_to_origin_safe(
                machine_cfg, runtime_cfg, plc_data,
            )
            cmds.update(safe or {})
            if done:
                self.reset_motion_state(sn)
            return cmds, done, False

        if not state["positioned"]:
            for axis, target in state["position_y"].items():
                cmds[axis] = self._axis(ctx, axis, target, "y_pos_speed")
            cmds["z"] = self._axis(ctx, "z", get_axis_safe_pos(machine_cfg, "z"), "z_zeroing_speed")
            yz_axes = (*state["position_y"], "z")
            if not all(self._arrived(ctx, axis_map, axis, cmds[axis].Pos) for axis in yz_axes):
                return cmds, False, False

            # Only guns with spray windows move to the X standby position.
            selected_x_axes = [f"x{gun_id + 1}" for gun_id in state["windows"]]
            for axis in selected_x_axes:
                cmds[axis] = self._axis(ctx, axis, state["wait_x"], "x_pos_speed")
            state["positioned"] = all(
                self._arrived(ctx, axis_map, axis, cmds[axis].Pos) for axis in selected_x_axes
            )
            return cmds, False, False

        stop_chain = False
        for gun_id, windows in state["windows"].items():
            stop_chain |= self._move_gun(ctx, axis_map, cmds, state, gun_id, windows, chain)
        return cmds, False, stop_chain

    def _plan(self, ctx, sn):
        block = ctx["block_data"]
        outer = block.outside_data[0]
        front = self._boundary(ctx, WorkpieceMotionHelper.get_outside_front_z_pair(
            ctx, "out_z_front_offset", "outside_z_min",
        ))
        rear = self._boundary(ctx, WorkpieceMotionHelper.get_outside_after_z_pair(
            ctx, "out_z_after_offset", "outside_z_max",
        ))
        outer_x = self._x_range(ctx, outer, "outside", "out")
        boxes = {
            (column.inside_id if column.inside_id is not None else col_index,
             box.subinside_id if box.subinside_id is not None else box_index): box
            for col_index, column in enumerate(block.inside_data or [])
            for box_index, box in enumerate(column.subinside_datalist or [])
        }
        windows = {}
        initial_y = {}
        exterior = set()
        for device in block.distribe_gun_list or []:
            if device.machine_id != sn:
                continue
            for group in device.gun_groups or []:
                for gun in group.gundata_list or []:
                    if gun.gun_id is None or not 0 <= gun.gun_id < 6:
                        continue
                    if gun.gun_y_upper is not None:
                        initial_y.setdefault(f"y{gun.gun_id + 1}", gun.gun_y_upper)
                    if not gun.gun_y_enable or gun.gun_y_upper is None:
                        continue
                    role = getattr(gun, "spray_role", None)
                    if role in ("out_up", "out_down"):
                        if gun.gun_id in exterior:
                            continue
                        exterior.add(gun.gun_id)
                        interval = front, rear
                        x_range = outer_x
                    elif role == "in_up":
                        box = boxes.get((gun.inside_id, gun.subinside_id))
                        if box is None or box.subinside_z_min is None or box.subinside_z_max is None:
                            continue
                        interval = (
                            self._boundary(ctx, WorkpieceMotionHelper.get_inside_front_z_pair(
                                ctx, "in_z_front_offset", box.subinside_z_min,
                            )),
                            self._boundary(ctx, WorkpieceMotionHelper.get_inside_after_z_pair(
                                ctx, "in_z_after_offset", box.subinside_z_max,
                            )),
                        )
                        x_range = self._x_range(ctx, box, "subinside", "in")
                    else:
                        continue
                    if x_range is None or interval[0] >= interval[1]:
                        continue
                    windows.setdefault(gun.gun_id, []).append(
                        SprayWindow(*interval, *x_range, gun.gun_y_upper, role)
                    )
        for schedule in windows.values():
            schedule.sort(key=lambda window: window.front)

        position_y = {}
        if initial_y and outer_x is not None and front < rear:
            for i in range(1, 7):
                axis = f"y{i}"
                position_y[axis] = initial_y.get(axis, get_axis_safe_pos(ctx["machine_cfg"], axis))
        return {
            "block": block,
            "rear": rear,
            "wait_x": (outer_x[0] if outer_x else 0) - self.positioning.x_pre_distance,
            "windows": windows,
            "position_y": position_y,
            "positioned": False,
            "jigs": self._jig_windows(ctx),
            "active": {},
            "strokes": {},
            "returning": False,
        }

    def _move_gun(self, ctx, axis_map, cmds, state, gun_id, windows, chain):
        x_axis, y_axis = f"x{gun_id + 1}", f"y{gun_id + 1}"
        retract = self._axis(ctx, x_axis, state["wait_x"], "x_pos_speed")
        window = next((window for window in windows if chain < window.rear), None)
        active = state["active"].get(gun_id)
        blocked_by_jig = window is not None and window.role == "out_up" and any(
            front <= chain < rear for front, rear in state["jigs"]
        )
        if window is not active or blocked_by_jig:
            cmds[x_axis] = retract
            if not self._arrived(ctx, axis_map, x_axis, retract.Pos):
                return active is not None
            state["active"][gun_id] = window
            state["strokes"].pop(gun_id, None)

        if window is None:
            cmds[x_axis] = retract
            return False
        y_cmd = self._axis(ctx, y_axis, window.y, "y_pos_speed")
        cmds[y_axis] = y_cmd
        if blocked_by_jig or chain < window.front or not self._arrived(ctx, axis_map, y_axis, y_cmd.Pos):
            cmds[x_axis] = retract
            return False

        low, high = (self._axis(ctx, x_axis, x, "x_pos_speed").Pos for x in (window.x_min, window.x_max))
        current = self._position(ctx, axis_map, x_axis)
        stroke = state["strokes"].get(gun_id)
        if stroke is None and abs(current - low) > self.positioning.tolerance:
            cmds[x_axis] = self._axis(ctx, x_axis, low, "x_pos_speed")
            return False
        target = self.reciprocate.next_linear_target(current, low, high, stroke)
        state["strokes"][gun_id] = target
        speed = self._setting(ctx, "x_recip_speed", 100)
        status = self.reciprocate._resolve_x_status(ctx["plc_data"], 1)
        cmds[x_axis] = build_axis(target, speed, status, get_axis_speed_limit(ctx["machine_cfg"], x_axis))
        return False

    def _jig_windows(self, ctx):
        # Expand the measured span in the direction of travel to allow retraction.
        machine_z = int(ctx["machine_cfg"].get("z_position", 0) or 0)
        radius = int(ctx["machine_cfg"].get("spray_radius", 0) or 0)
        lead = self._setting(ctx, "out_z_front_offset", 0) + radius
        tail = self._setting(ctx, "out_z_after_offset", 0) + radius
        return [
            (machine_z + jig.jig_z_min - lead, machine_z + jig.jig_z_max + tail)
            for jig in ctx["block_data"].jig_data or []
            if jig.jig_z_min is not None and jig.jig_z_max is not None
        ]

    def _x_range(self, ctx, box, prefix, offset_prefix):
        lo = getattr(box, f"{prefix}_x_min")
        hi = getattr(box, f"{prefix}_x_max")
        if lo is None or hi is None:
            return None
        origin = int(ctx["machine_cfg"].get("x_position", 0) or 0)
        lo -= origin + self._setting(ctx, f"{offset_prefix}_front_x_offset", 0)
        hi -= origin + self._setting(ctx, f"{offset_prefix}_after_x_offset", 0)
        return (lo, hi) if lo <= hi else None

    def _axis(self, ctx, axis, target, speed_key):
        machine = ctx["machine_cfg"]
        target = clamp_to_limit_yx(target, *get_axis_position_limits(machine, axis))
        return build_axis(target, self._setting(ctx, speed_key, 100), 0, get_axis_speed_limit(machine, axis))

    def _position(self, ctx, axis_map, axis):
        return self.positioning._get_axis_current_pos(ctx["plc_data"], axis_map[axis])

    def _arrived(self, ctx, axis_map, axis, target):
        return abs(self._position(ctx, axis_map, axis) - target) <= self.positioning.tolerance

    @staticmethod
    def _setting(ctx, key, default):
        return int(ctx["runtime_cfg"].get(key, ctx["machine_cfg"].get(key, default)) or 0)

    @staticmethod
    def _boundary(ctx, pair):
        machine_z, chain_z = pair
        return machine_z + ctx["fifo_frame_pos"] - chain_z

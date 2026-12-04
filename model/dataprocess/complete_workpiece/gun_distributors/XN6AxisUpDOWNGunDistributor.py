from dataclasses import replace
from model.dataprocess.complete_workpiece.gun_distributors.BaseGunDistributor import BaseGunDistributor


class XN6AxisUpDOWNGunDistributor(BaseGunDistributor):
    GUN_COUNT = 6

    def distribute(self, blockdata, machine_cfg, spray_pos_tolerance=10):
        origins = machine_cfg.get("origin_pos") or []
        limits = machine_cfg.get("max_limit_pos") or []
        if not blockdata.outside_data or len(origins) != self.GUN_COUNT or len(limits) < 2:
            return self._build_updown_zero_groups(self.GUN_COUNT, down_count=1)

        gun_spacing = min(upper - lower for lower, upper in zip(origins, origins[1:]))
        max_y = limits[1]
        if gun_spacing <= 0 or max_y is None or max_y <= 0:
            return self._build_updown_zero_groups(self.GUN_COUNT, down_count=1)

        outside = blockdata.outside_data[0]
        y_min, y_max = outside.outside_y_min, outside.outside_y_max
        if y_min is None and y_max is None:
            return self._build_updown_zero_groups(self.GUN_COUNT, down_count=1)
        if y_min is not None and y_max is not None and y_min > y_max:
            return self._build_updown_zero_groups(self.GUN_COUNT, down_count=1)

        spray_radius = int(machine_cfg.get("spray_radius", 0) or 0)
        bottom_target = None
        if y_min is not None:
            bottom_target = y_min - int(machine_cfg.get("out_down_y_offset", 0) or 0) - spray_radius
        top_target = None
        if y_max is not None:
            top_target = y_max + int(machine_cfg.get("out_up_y_offset", 0) or 0) + spray_radius

        columns = []
        for index, column in enumerate(blockdata.inside_data or [None]):
            column_id = index
            inside_targets = []
            if column is not None:
                if column.inside_id is not None:
                    column_id = column.inside_id
                inside_targets = self._inside_targets(
                    column.subinside_datalist or [], machine_cfg, spray_radius, spray_pos_tolerance,
                )
            columns.append((column_id, inside_targets))

        reference = max(range(len(columns)), key=lambda i: len(columns[i][1]))
        guns, down_count = self._distribute_column(
            origins, gun_spacing, max_y, bottom_target, top_target, *columns[reference],
        )
        groups = []
        for index, (column_id, inside_targets) in enumerate(columns):
            column_guns = guns
            if index != reference:
                column_guns = self._distribute_fixed_exterior(
                    guns, origins, gun_spacing, max_y, column_id, inside_targets,
                )
            groups.extend(self._build_updown_groups(column_guns, down_count, column_id))
        return groups

    def _distribute_fixed_exterior(self, reference, origins, gun_spacing, max_y, column_id, inside_targets):
        guns = [self._zero_gun(i) for i in range(self.GUN_COUNT)]
        bottom = next((g for g in reference if g.spray_role == "out_down"), None)
        top = next((g for g in reference if g.spray_role == "out_up"), None)
        start = bottom.gun_id + 1 if bottom else 0
        end = top.gun_id if top else self.GUN_COUNT
        parked_y = bottom.gun_y_upper if bottom else 0
        upper_y = top.gun_y_upper if top else max_y
        for exterior in (bottom, top):
            if exterior is not None:
                guns[exterior.gun_id] = replace(exterior)
        for target, subinside_id in inside_targets[:self.GUN_COUNT - 2]:
            eligible = [
                i for i in range(start, end) if 0 < target - origins[i] <= upper_y
            ]
            if not eligible:
                continue
            selected = next(
                (i for i in eligible if origins[i] + parked_y + gun_spacing > target),
                eligible[-1],
            )
            for i in range(start, selected):
                guns[i].gun_y_upper = guns[i].gun_y_downer = parked_y
            parked_y = target - origins[selected]
            guns[selected] = self._inside_gun(selected, parked_y, column_id, subinside_id)
            start = selected + 1

        for i in range(start, end):
            guns[i].gun_y_upper = guns[i].gun_y_downer = parked_y
        if top is not None:
            for gun in guns[end + 1:]:
                gun.gun_y_upper = gun.gun_y_downer = top.gun_y_upper
        return guns

    def _inside_gun(self, gun_id, offset, column_id, subinside_id):
        return replace(
            self._enable_gun(gun_id, offset, offset, 0),
            spray_role="in_up", inside_id=column_id, subinside_id=subinside_id,
        )

    def _distribute_column(self, origins, gun_spacing, max_y, bottom_target, top_target, column_id, inside_targets):
        guns = [self._zero_gun(i) for i in range(self.GUN_COUNT)]
        targets = [None] * self.GUN_COUNT
        bottom_offset = 0
        search_position = 0
        next_gun = 0
        if bottom_target is not None:
            bottom_gun = self._assign_target(targets, origins, next_gun, gun_spacing, bottom_target)
            bottom_offset = bottom_target - origins[bottom_gun]
            search_position = bottom_offset
            next_gun = bottom_gun + 1

        for target, _ in inside_targets[:self.GUN_COUNT - 2]:
            selected_gun = self._assign_target(targets, origins, next_gun, gun_spacing + search_position, target)
            search_position = target - origins[selected_gun]
            next_gun = selected_gun + 1

        if top_target is not None:
            top_gun = self._assign_target(targets, origins, next_gun, gun_spacing + search_position, top_target)
            previous_gun = next((i for i in range(top_gun - 1, -1, -1) if targets[i] is not None), None)
            if previous_gun is not None and top_target - origins[top_gun] < targets[previous_gun] - origins[previous_gun]:
                if top_gun > previous_gun + 1:
                    moved_top = previous_gun + 1
                    moved_offset = top_target - origins[moved_top]
                    previous_offset = targets[previous_gun] - origins[previous_gun]
                    if previous_offset <= moved_offset <= max_y:
                        targets[top_gun] = None
                        top_gun = moved_top
                        targets[top_gun] = top_target
                elif any(target is None for target in targets[:top_gun]):
                    gap = max(i for i in range(top_gun) if targets[i] is None)
                    moved = targets[:]
                    moved[gap:top_gun] = moved[gap + 1:top_gun + 1]
                    moved[top_gun] = None
                    moved_top = top_gun - 1
                    moved_previous = next(i for i in range(moved_top - 1, -1, -1) if moved[i] is not None)
                    moved_offset = top_target - origins[moved_top]
                    previous_offset = moved[moved_previous] - origins[moved_previous]
                    if previous_offset <= moved_offset <= max_y:
                        targets = moved
                        top_gun = moved_top

        down_count = 0
        if bottom_target is not None:
            # 腾枪可能移动外底枪，按最终枪号重新计算预定位位移。
            bottom_gun = next(i for i, target in enumerate(targets) if target is not None)
            bottom_offset = bottom_target - origins[bottom_gun]
            down_count = bottom_gun + 1

        parked_y = 0
        inside_ids = iter(subinside_id for _, subinside_id in inside_targets)
        for i, target in enumerate(targets):
            if target is None:
                if i >= down_count:
                    guns[i].gun_y_upper = guns[i].gun_y_downer = parked_y
                continue
            offset = target - origins[i]
            if top_target is not None and i == top_gun and offset < parked_y:
                offset = parked_y
            parked_y = max(0, min(offset, max_y))
            is_bottom = bottom_target is not None and i == bottom_gun
            is_top = top_target is not None and i == top_gun
            if is_bottom or is_top:
                if 0 < offset <= max_y:
                    guns[i] = self._enable_gun(i, offset, offset, 0)
                guns[i].spray_role = "out_down" if is_bottom else "out_up"
            else:
                subinside_id = next(inside_ids)
                if 0 < offset <= max_y:
                    guns[i] = self._inside_gun(i, offset, column_id, subinside_id)
            if offset > max_y:
                guns[i].gun_y_upper = guns[i].gun_y_downer = max_y

        return guns, down_count

    @staticmethod
    def _assign_target(targets, origins, start, search_offset, target):
        last_gun = len(origins) - 1
        if start > last_gun:
            # 从最高的空位开始，把连续分配的目标下移，腾出最后一把枪。
            gap = next(i for i in range(last_gun - 1, -1, -1) if targets[i] is None)
            targets[gap:last_gun] = targets[gap + 1:]
            gun = last_gun
        else:
            gun = next(
                (i for i in range(start, last_gun) if origins[i] + search_offset > target),
                last_gun,
            )
        targets[gun] = target
        return gun

    @staticmethod
    def _inside_targets(inside_blocks, machine_cfg, spray_radius, spray_pos_tolerance):
        up_offset = int(machine_cfg.get("in_up_y_offset", 0) or 0)
        down_offset = int(machine_cfg.get("in_down_y_offset", 0) or 0)
        front_offset = int(machine_cfg.get("in_z_front_offset", 0) or 0)
        after_offset = int(machine_cfg.get("in_z_after_offset", 0) or 0)
        min_y_range = up_offset + down_offset + 2 * spray_pos_tolerance
        min_z_range = front_offset + after_offset + 2 * spray_pos_tolerance

        targets = []
        for index, block in enumerate(inside_blocks):
            y_min, y_max = block.subinside_y_min, block.subinside_y_max
            z_min, z_max = block.subinside_z_min, block.subinside_z_max
            if None in (y_min, y_max, z_min, z_max):
                continue
            if y_max - y_min > min_y_range and z_max - z_min > min_z_range:
                subinside_id = block.subinside_id if block.subinside_id is not None else index
                targets.append((y_max - up_offset - spray_radius, subinside_id))
        return sorted(targets, key=lambda target: target[0])

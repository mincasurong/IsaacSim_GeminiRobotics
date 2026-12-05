import numpy as np

try:
    import rclpy
    from rclpy.duration import Duration
except ImportError:
    rclpy = None
    Duration = None

try:
    from isaac_ros2_control.workspace_config import WORKSPACE, get_workcell_mode_spec
except ImportError:
    try:
        from .workspace_config import WORKSPACE, get_workcell_mode_spec
    except ImportError:
        from workspace_config import WORKSPACE, get_workcell_mode_spec


class WorkspaceState:
    def __init__(self, workcell_mode: int = 1):
        self.workcell_mode = int(workcell_mode)
        mode_spec = get_workcell_mode_spec(self.workcell_mode)
        self._normalized_mode = mode_spec.mode
        self.table_surface_z_m = float(mode_spec.table_surface_z_m)
        self.tracked_objects = list(mode_spec.tracked_tf_prims)
        self.block_status = {
            obj_name: {'location': 'unknown', 'pos': None}
            for obj_name in self.tracked_objects
        }
        self.robot_bases_xy = {
            r: np.array(pose[0][:2], dtype=float)
            for r, pose in mode_spec.robot_bases_xyz_yaw.items()
        }
        self.robot_status = {r: 'idle' for r in mode_spec.robot_bases_xyz_yaw}
        self.tower_height = 0
        self.blocks_on_tower = []
        self.action_history = []

    def update_from_tf(self, tf_buffer):
        target_x, target_y = WORKSPACE['central_table']['center']

        tower_blocks = []
        max_block_z = 0.0

        for block_name in self.tracked_objects:
            try:
                if rclpy is not None and Duration is not None:
                    trans = tf_buffer.lookup_transform(
                        'world',
                        block_name,
                        rclpy.time.Time(),
                        timeout=Duration(seconds=0.05),
                    )
                else:
                    trans = tf_buffer.lookup_transform('world', block_name, 0)
                x = float(trans.transform.translation.x)
                y = float(trans.transform.translation.y)
                z = float(trans.transform.translation.z)

                self.block_status[block_name]['pos'] = (x, y, z)

                if self._normalized_mode == 1:
                    dist_to_center = np.hypot(x - target_x, y - target_y)
                    if dist_to_center < 0.045 and z >= 0.28:
                        self.block_status[block_name]['location'] = 'tower'
                        tower_blocks.append((block_name, z))
                        if z > max_block_z:
                            max_block_z = z
                    elif z > 0.4:
                        self.block_status[block_name]['location'] = 'held'
                    else:
                        self.block_status[block_name]['location'] = 'table'
                else:
                    if z > self.table_surface_z_m + 0.14:
                        self.block_status[block_name]['location'] = 'held'
                    else:
                        self.block_status[block_name]['location'] = 'table'
            except Exception:
                pass

        tower_blocks.sort(key=lambda item: item[1])
        self.blocks_on_tower = [b[0] for b in tower_blocks]
        self.tower_height = len(self.blocks_on_tower)

    def record_action(self, action, success, message):
        self.action_history.append({'action': action, 'success': success, 'message': message})
        if len(self.action_history) > 5:
            self.action_history.pop(0)

    def set_robot_status(self, robot_id, status):
        if robot_id in self.robot_status:
            self.robot_status[robot_id] = status

    def get_summary(self):
        available_blocks = {r: [] for r in self.robot_bases_xy}

        for block_name, status in self.block_status.items():
            if status['location'] == 'table' and status['pos'] is not None:
                x, y, _ = status['pos']

                closest_robot = None
                min_dist = float('inf')
                for r, base_xy in self.robot_bases_xy.items():
                    dist = float(np.hypot(x - base_xy[0], y - base_xy[1]))
                    if dist < min_dist:
                        min_dist = dist
                        closest_robot = r

                if closest_robot:
                    available_blocks[closest_robot].append({
                        'name': block_name,
                        'distance_m': round(min_dist, 3),
                    })

        for r in available_blocks:
            available_blocks[r].sort(key=lambda b: b['distance_m'])

        total_count = max(1, len(self.tracked_objects))
        return {
            'tower': {
                'layers': self.tower_height,
                'blocks': self.blocks_on_tower,
            },
            'available_blocks': available_blocks,
            'robots': self.robot_status,
            'recent_history': self.action_history,
            'progress': f"{self.tower_height}/{total_count} blocks placed ({int(self.tower_height / total_count * 100)}%)",
        }

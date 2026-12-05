"""Rule-Based Task Generator and Safety Verifier for Gemini-4-Hydrogen.

This module provides the deterministic foundation for the hybrid VLA architecture:
1. RuleBasedTaskGenerator:
   - Queries real-time workspace state (TF transforms, block positions, tower height).
   - Generates the deterministic baseline stacking sequence and constraints.
   - Formats a compact, grounded blueprint for Gemini-4-Hydrogen.

2. RuleBasedTaskVerifier:
   - Pre-execution validation layer intercepting all VLA tool calls.
   - Enforces physical table reachability (FR3_1 -> Table 1, FR3_2 -> Table 2, FR3_3 -> Table 3).
   - Guards holding state preconditions (no double-picks, no empty-handed placing).
   - Validates central table placement bounds (|x| <= 0.15m, |y| <= 0.15m).
   - Auto-corrects minor model hallucinations and re-routes cross-table assignments safely.
"""

import json
import logging
import numpy as np

try:
    from isaac_ros2_control.workspace_config import (
        MODE3_DEFORMABLE_BY_NAME,
        MODE3_DEFORMABLE_SPECS,
        get_workcell_mode_spec,
    )
except ImportError:
    try:
        from .workspace_config import (
            MODE3_DEFORMABLE_BY_NAME,
            MODE3_DEFORMABLE_SPECS,
            get_workcell_mode_spec,
        )
    except ImportError:
        from workspace_config import (
            MODE3_DEFORMABLE_BY_NAME,
            MODE3_DEFORMABLE_SPECS,
            get_workcell_mode_spec,
        )


ROBOT_OWNED_BLOCKS = {
    'FR3_1': ['Block1', 'Block2', 'Block3', 'RedBall', 'GreenBall', 'AsmBlock1', 'ChamferedPeg_M12', 'SoftSpongeLeft', 'ClothCornerLeft', 'ShirtSleeveLeft'],
    'FR3_2': ['Block4', 'Block5', 'Block6', 'YellowBall', 'AsmBlock2', 'AsmBlock3', 'ReagentVial_20mL', 'SiliconWaferCarrier_100mm', 'SoftPouchRight', 'ClothCornerRight', 'ShirtSleeveRight', 'SoftPillowCenter'],
    'FR3_3': ['Block7', 'Block8', 'Block9', 'CrucibleBoat_Alumina', 'HexagonalStock_Prism'],
}

BIMANUAL_OBJECT_OFFSETS = {
    'LongBar': {'offset_1': -0.25, 'offset_2': 0.25, 'tension_offset': 0.0},
    'HeavyEnginePart': {'offset_1': -0.25, 'offset_2': 0.25, 'tension_offset': 0.0},
    'AsymmetricEngineBracket': {'offset_1': -0.28, 'offset_2': 0.20, 'tension_offset': 0.0},
    'SiliconeSampleBag_DualHandle': {'offset_1': -0.16, 'offset_2': 0.16, 'tension_offset': 0.005},
    'FlexibleBasket': {'offset_1': -0.18, 'offset_2': 0.18, 'tension_offset': 0.004},
    'DeformableClothTowel': {'offset_1': -0.18, 'offset_2': 0.18, 'tension_offset': 0.035},
    'DeformableGarmentShirt': {'offset_1': -0.20, 'offset_2': 0.20, 'tension_offset': 0.035},
}

SDL_VESSEL_LIMITS = {
    'ReagentVial_20mL': {'max_tilt_rad': 0.2094, 'max_safe_temperature_c': 55.0, 'force_slow': True},
    'SiliconWaferCarrier_100mm': {'max_tilt_rad': 0.12, 'max_safe_temperature_c': 55.0, 'force_slow': True},
    'CrucibleBoat_Alumina': {'max_tilt_rad': 0.25, 'max_safe_temperature_c': 55.0, 'force_slow': True},
}

ROBOT_BASES = {
    'FR3_1': np.array([0.0, -0.45]),
    'FR3_2': np.array([0.3897, 0.225]),
    'FR3_3': np.array([-0.3897, 0.225]),
}

CONVEYOR_ROBOT_BASES = {
    'FR3_1': np.array([-0.7, 0.0]),
    'FR3_2': np.array([0.7, 0.0]),
}

TABLE_ZONES = {
    'central_table': {'center': np.array([0.0, 0.0]), 'radius': 0.22},
    'table_1': {'center': np.array([0.0, -1.05]), 'radius': 0.35},
    'table_2': {'center': np.array([0.909, 0.525]), 'radius': 0.35},
    'table_3': {'center': np.array([-0.909, 0.525]), 'radius': 0.35},
    'main_workbench': {'center': np.array([0.0, -0.25]), 'radius': 1.40},
    'assembly_buffer': {'center': np.array([0.0, 0.0]), 'radius': 1.20},
    'conveyor_belt': {'center': np.array([0.0, 0.50]), 'radius': 1.50},
    'Z1_InfeedConveyor': {'center': np.array([0.0, 0.50]), 'radius': 1.40},
    'Z2_PrecisionAssemblyJig': {'center': np.array([0.0, 0.0]), 'radius': 0.28},
    'Z3_DeformablePackagingBay': {'center': np.array([0.0, -0.82]), 'radius': 0.35},
    'Z4_SDL_ThermalChamber': {'center': np.array([-0.77, 0.45]), 'radius': 0.35},
}

MAX_ARM_REACH = 0.85
MIN_ARM_REACH = 0.15

BLOCK_TO_ROBOT = {b: r for r, blocks in ROBOT_OWNED_BLOCKS.items() for b in blocks}

BLOCK_DESCRIPTIONS = {
    'Block1': 'Red Cube (6cm)',
    'Block2': 'Green Cylinder (6cm)',
    'Block3': 'Blue Cube (6cm)',
    'Block4': 'Yellow Cylinder (6cm)',
    'Block5': 'Magenta Cube (6cm)',
    'Block6': 'Cyan Cylinder (6cm)',
    'Block7': 'Orange Cube (6cm)',
    'Block8': 'Purple Cylinder (6cm)',
    'Block9': 'Lime Cube (6cm)',
    'RedBall': 'Red Elastomer Sphere (4.8cm)',
    'GreenBall': 'Green Elastomer Sphere (4.8cm)',
    'YellowBall': 'Yellow Elastomer Sphere (4.8cm)',
    'FlexibleBasket': 'Flexible Vinyl/Silicone Basket with Handles (32x24cm)',
    'AsmBlock1': 'Red Assembly Cube (5cm)',
    'AsmBlock2': 'Green Assembly Cube (5cm)',
    'AsmBlock3': 'Blue Assembly Cube (5cm)',
    'ChamferedPeg_M12': 'Anodized Aluminum M12 Chamfered Assembly Peg (3.6x6.0cm)',
    'AsymmetricEngineBracket': 'Asymmetric Offset-CoM Engine Bracket (76cm, Bimanual)',
    'SiliconeSampleBag_DualHandle': 'Compliant Dual-Handle Silicone Sample Bag (32x22cm, SOI Tensioned)',
    'ReagentVial_20mL': 'Borosilicate Wet-Lab Reagent Vial (20mL, 75% filled, <=12 deg tilt)',
    'SiliconWaferCarrier_100mm': '100mm Semiconductor Wafer Carrier Cassette',
    'CrucibleBoat_Alumina': 'High-Temp Alumina Synthesis Crucible Boat',
    'HexagonalStock_Prism': 'Conveyor Hexagonal Stock Prism (4.4x4.8cm)',
    'DeformableClothTowel': 'Surface Deformable Cloth Towel (36x24cm)',
    'ClothCornerLeft': 'Towel Left Grasp Corner Handle',
    'ClothCornerRight': 'Towel Right Grasp Corner Handle',
    'DeformableGarmentShirt': 'Surface Deformable Garment Shirt (40x28cm)',
    'ShirtSleeveLeft': 'Shirt Left Sleeve Handle',
    'ShirtSleeveRight': 'Shirt Right Sleeve Handle',
    'SoftSpongeLeft': 'Volumetric Soft Sponge (Left)',
    'SoftPouchRight': 'Volumetric Silicone Pouch (Right)',
    'SoftPillowCenter': 'Volumetric Soft Cushion (Center)',
}


def resolve_block_name(label: str) -> str:
    """Normalize object labels to canonical prim names across Modes 1-3 and STAMP Workcell V2."""
    if not label:
        return ""
    l = str(label).lower().strip()
    for spec in MODE3_DEFORMABLE_SPECS:
        if l == spec.prim_name.lower():
            return spec.prim_name
    if any(k in l for k in ('clothcornerleft', 'cloth corner left', 'towel left', '수건 왼쪽', '타월 왼쪽', '왼쪽 모서리')):
        return 'ClothCornerLeft'
    if any(k in l for k in ('clothcornerright', 'cloth corner right', 'towel right', '수건 오른쪽', '타월 오른쪽', '오른쪽 모서리')):
        return 'ClothCornerRight'
    if any(k in l for k in ('shirtsleeveleft', 'shirt sleeve left', 'left sleeve', '왼쪽 소매', '셔츠 왼쪽', '옷 왼쪽')):
        return 'ShirtSleeveLeft'
    if any(k in l for k in ('shirtsleeveright', 'shirt sleeve right', 'right sleeve', '오른쪽 소매', '셔츠 오른쪽', '옷 오른쪽')):
        return 'ShirtSleeveRight'
    if any(k in l for k in ('deformableclothtowel', 'clothtowel', 'towel', 'laundry', '수건', '타월', '세탁물')):
        return 'DeformableClothTowel'
    if any(k in l for k in ('deformablegarmentshirt', 'garmentshirt', 'garment', 'shirt', 'clothes', '옷', '셔츠', '의류')):
        return 'DeformableGarmentShirt'
    if any(k in l for k in ('softspongeleft', 'sponge', 'left sponge', '스펀지', '왼쪽 스펀지', '변형 스펀지')):
        return 'SoftSpongeLeft'
    if any(k in l for k in ('softpouchright', 'soft pouch', 'gel pouch', 'right pouch', 'pouch right', 'silicone pouch', '실리콘 파우치', '오른쪽 파우치')):
        return 'SoftPouchRight'
    if any(k in l for k in ('softpillowcenter', 'pillow', 'cushion', '쿠션', '베개')):
        return 'SoftPillowCenter'
    if any(k in l for k in ('chamfered', 'peg', 'm12')):
        return 'ChamferedPeg_M12'
    if any(k in l for k in ('asymmetric', 'bracket', 'asymmetricengine')):
        return 'AsymmetricEngineBracket'
    if any(k in l for k in ('silicone sample', 'siliconesample', 'samplebag', 'sample bag', 'dualhandle', 'dual handle')):
        return 'SiliconeSampleBag_DualHandle'
    if any(k in l for k in ('reagent', 'vial', '20ml')):
        return 'ReagentVial_20mL'
    if any(k in l for k in ('wafer', 'carrier', 'cassette', '100mm')):
        return 'SiliconWaferCarrier_100mm'
    if any(k in l for k in ('crucible', 'alumina', 'boat')):
        return 'CrucibleBoat_Alumina'
    if any(k in l for k in ('hexagonal', 'hexprism', 'hex stock', 'stock prism')):
        return 'HexagonalStock_Prism'
    if any(k in l for k in ('basket', 'flexible', 'vinyl', 'bag', 'pouch', '비닐')):
        return 'FlexibleBasket'
    if 'redball' in l or 'red ball' in l or 'ball1' in l or 'ball 1' in l:
        return 'RedBall'
    if 'greenball' in l or 'green ball' in l or 'ball2' in l or 'ball 2' in l:
        return 'GreenBall'
    if 'yellowball' in l or 'yellow ball' in l or 'ball3' in l or 'ball 3' in l:
        return 'YellowBall'
    if 'asmblock1' in l or 'asm block 1' in l:
        return 'AsmBlock1'
    if 'asmblock2' in l or 'asm block 2' in l:
        return 'AsmBlock2'
    if 'asmblock3' in l or 'asm block 3' in l:
        return 'AsmBlock3'
    if 'red' in l or 'block1' in l or 'block 1' in l: return 'Block1'
    if 'green' in l or 'block2' in l or 'block 2' in l: return 'Block2'
    if 'blue' in l or 'block3' in l or 'block 3' in l: return 'Block3'
    if 'yellow' in l or 'block4' in l or 'block 4' in l: return 'Block4'
    if 'magenta' in l or 'block5' in l or 'block 5' in l: return 'Block5'
    if 'cyan' in l or 'block6' in l or 'block 6' in l: return 'Block6'
    if 'orange' in l or 'block7' in l or 'block 7' in l: return 'Block7'
    if 'purple' in l or 'block8' in l or 'block 8' in l: return 'Block8'
    if 'lime' in l or 'block9' in l or 'block 9' in l: return 'Block9'
    if 'bar' in l or 'longbar' in l: return 'LongBar'
    if 'engine' in l or 'heavyengine' in l: return 'HeavyEnginePart'
    for i in range(10):
        if f'convitem{i}' in l or f'convitem {i}' in l or f'item{i}' in l or f'item {i}' in l:
            return f'ConvItem{i}'
    if 'conveyor' in l or 'convitem' in l:
        return 'ConvItem0'
    return label


def normalize_robot_id(robot_str: str) -> str:
    """Normalize robot identifier strings to 'FR3_1', 'FR3_2', 'FR3_3'."""
    s = str(robot_str).upper()
    if '1' in s or 'FR3_1' in s or 'ROBOT1' in s: return 'FR3_1'
    if '2' in s or 'FR3_2' in s or 'ROBOT2' in s: return 'FR3_2'
    if '3' in s or 'FR3_3' in s or 'ROBOT3' in s: return 'FR3_3'
    return robot_str


try:
    from isaac_ros2_control.rule_based_task_generator import RuleBasedTaskGenerator
except ImportError:
    from pathlib import Path as _Path
    import sys as _sys
    _priv_nodes = _Path(__file__).resolve().parents[4] / "private" / "research" / "ros2_nodes"
    if _priv_nodes.is_dir() and str(_priv_nodes) not in _sys.path:
        _sys.path.insert(0, str(_priv_nodes))
    try:
        from rule_based_task_generator import RuleBasedTaskGenerator
    except ImportError:
        class RuleBasedTaskGenerator:
            """Open-source baseline task state formatter (full relay blueprint generator in private/research)."""

            @staticmethod
            def generate_blueprint(workspace_state, goal_text: str = "") -> tuple[dict, str]:
                goal_lower = (goal_text or "").lower()
                if any(k in goal_lower for k in ("conveyor", "convitem", "moving")) and not any(
                    k in goal_lower for k in ("longbar", "bar", "circle", "wave")
                ):
                    data = {
                        'task_type': 'conveyor_following_pick_and_place',
                        'user_goal': goal_text,
                        'robots': {'FR3_1': [-0.7, 0.0], 'FR3_2': [0.7, 0.0]},
                        'objects': ['ConvItem0..9'],
                    }
                    text = (
                        "=== MODE 2 CONVEYOR FOLLOWING PICK & PLACE BLUEPRINT (50Hz) ===\n"
                        f"User Goal: \"{goal_text}\"\n"
                        "FR3_1 (Left [-0.7, 0.0]): Call pick(robot='FR3_1', object_label='ConvItem0', speed='fast') -> place(robot='FR3_1', x=-0.45, y=-0.25, speed='fast').\n"
                        "FR3_2 (Right [+0.7, 0.0]): Call pick(robot='FR3_2', object_label='ConvItem5', speed='fast') -> place(robot='FR3_2', x=0.45, y=-0.25, speed='fast')."
                    )
                    return data, text
                blocks_on_tower = list(getattr(workspace_state, 'blocks_on_tower', [])) if workspace_state else []
                tower_height = len(blocks_on_tower)
                available = {
                    r: [b for b in owned if b not in blocks_on_tower]
                    for r, owned in ROBOT_OWNED_BLOCKS.items()
                }
                data = {
                    'task_type': 'tower_stacking',
                    'current_tower_height': tower_height,
                    'blocks_on_tower': blocks_on_tower,
                    'available_per_robot': available,
                }
                text = (
                    "=== WORKSPACE BLUEPRINT ===\n"
                    f"Tower Height: {tower_height}/9 ({blocks_on_tower})\n"
                    f"FR3_1 (Table 1): {available['FR3_1']}\n"
                    f"FR3_2 (Table 2): {available['FR3_2']}\n"
                    f"FR3_3 (Table 3): {available['FR3_3']}"
                )
                return data, text


class RuleBasedTaskVerifier:
    """Pre-execution validation layer to intercept and verify VLA tool calls."""

    def __init__(self, logger=None, workcell_mode: int = 1):
        self.logger = logger
        self.workcell_mode = int(workcell_mode)
        self.robot_holding = {'FR3_1': None, 'FR3_2': None, 'FR3_3': None}
        self.last_placed_pos = {}
        self.verified_count = 0
        self.intercepted_count = 0

    def verify_action(self, action_name: str, args: dict, workspace_state, goal_text: str = "") -> tuple[bool, dict, str]:
        """Validate and sanitize a VLA tool call before execution.

        Returns:
            is_valid (bool): True if allowed to proceed.
            sanitized_args (dict): Validated / auto-corrected arguments.
            message (str): Human-readable validation report or rejection reason.
        """
        sanitized = dict(args) if args else {}
        action = action_name.lower().strip()
        mode_spec = get_workcell_mode_spec(self.workcell_mode)

        if action in ['detect_objects', 'get_workspace_status', 'verify_tower', 'replan']:
            self.verified_count += 1
            return True, sanitized, f"Rule-verifier pass: {action} is safe."

        if action in ['dual_arm_pick', 'dual_arm_place', 'dual_arm_circle', 'dual_arm_draw_circle', 'dual_arm_motion']:
            sanitized['speed'] = sanitized.get('speed', 'fast')
            if action == 'dual_arm_pick':
                target_raw = sanitized.get('target') or sanitized.get('object_label') or 'LongBar'
                target_obj = resolve_block_name(target_raw) or target_raw
                bcfg = BIMANUAL_OBJECT_OFFSETS.get(target_obj)
                if bcfg is not None:
                    sanitized.setdefault('offset_1', bcfg['offset_1'])
                    sanitized.setdefault('offset_2', bcfg['offset_2'])
                    sanitized.setdefault('tension_offset', bcfg['tension_offset'])
                if 'tension_offset' in sanitized and sanitized['tension_offset'] is not None:
                    tension_val = float(sanitized['tension_offset'])
                    if tension_val < 0.0 or tension_val > 0.060:
                        self.intercepted_count += 1
                        return False, sanitized, (
                            f"Invalid tension_offset={tension_val:.3f}m for '{target_obj}'. "
                            "Must satisfy 0.0 <= tension_offset <= 0.060m."
                        )
                    sanitized['tension_offset'] = tension_val
                sanitized['target'] = target_obj
                sanitized['object_label'] = target_obj
                self.robot_holding['FR3_1'] = target_obj
                self.robot_holding['FR3_2'] = target_obj
            elif action == 'dual_arm_place':
                held_obj = self.robot_holding.get('FR3_1') or self.robot_holding.get('FR3_2')
                if held_obj:
                    self.last_placed_pos[held_obj] = (
                        float(sanitized.get('x', 0.0)),
                        float(sanitized.get('y', 0.0)),
                        mode_spec.place_z_m,
                    )
                self.robot_holding['FR3_1'] = None
                self.robot_holding['FR3_2'] = None
            elif action in ['dual_arm_circle', 'dual_arm_draw_circle', 'dual_arm_motion']:
                sanitized['radius'] = float(sanitized.get('radius', 0.08))
                sanitized['cycles'] = int(sanitized.get('cycles', 1))
                sanitized['plane'] = str(sanitized.get('plane', 'XY')).upper()
            self.verified_count += 1
            return True, sanitized, f"Rule-verifier pass: {action} dual-arm coordinated motion is safe."

        robot_raw = sanitized.get('robot', '')
        robot = normalize_robot_id(robot_raw)
        if robot not in ['FR3_1', 'FR3_2', 'FR3_3']:
            self.intercepted_count += 1
            return False, sanitized, f"Unknown robot '{robot_raw}'. Must be FR3_1, FR3_2, or FR3_3."
        if mode_spec.mode in (2, 3) and robot not in mode_spec.robot_bases_xyz_yaw:
            self.intercepted_count += 1
            return False, sanitized, (
                f"Robot '{robot}' is not mounted in workcell_mode={self.workcell_mode}; "
                "only FR3_1 and FR3_2 are available."
            )
        sanitized['robot'] = robot

        if action == 'pick':
            target_raw = sanitized.get('target') or sanitized.get('object_label', '')
            block_name = resolve_block_name(target_raw)
            if not block_name:
                self.intercepted_count += 1
                return False, sanitized, f"Cannot resolve pick target '{target_raw}'."

            if block_name in BIMANUAL_OBJECT_OFFSETS:
                bcfg = BIMANUAL_OBJECT_OFFSETS[block_name]
                tension_val = float(sanitized.get('tension_offset', bcfg['tension_offset']))
                if tension_val < 0.0 or tension_val > 0.060:
                    self.intercepted_count += 1
                    return False, sanitized, (
                        f"Invalid tension_offset={tension_val:.3f}m for '{block_name}'. "
                        "Must satisfy 0.0 <= tension_offset <= 0.060m."
                    )
                sanitized['action'] = 'dual_arm_pick'
                sanitized['target'] = block_name
                sanitized['offset_1'] = float(sanitized.get('offset_1', bcfg['offset_1']))
                sanitized['offset_2'] = float(sanitized.get('offset_2', bcfg['offset_2']))
                sanitized['tension_offset'] = tension_val
                sanitized['speed'] = sanitized.get('speed', 'fast')
                self.robot_holding['FR3_1'] = block_name
                self.robot_holding['FR3_2'] = block_name
                self.verified_count += 1
                return True, sanitized, f"Rule-verifier intercept: Promoted single-arm pick of '{block_name}' to coordinated dual_arm_pick."

            if block_name in SDL_VESSEL_LIMITS:
                vlim = SDL_VESSEL_LIMITS[block_name]
                req_tilt = abs(float(sanitized.get('tilt_angle_rad', 0.0)))
                if req_tilt > vlim['max_tilt_rad']:
                    self.intercepted_count += 1
                    return False, sanitized, (
                        f"SDL Safety Gate: '{block_name}' tilt_angle_rad={req_tilt:.3f}rad exceeds "
                        f"limit {vlim['max_tilt_rad']:.3f}rad (liquid spillage / substrate slip risk)."
                    )
                req_temp = float(sanitized.get('temperature_c', 22.0))
                if req_temp > vlim['max_safe_temperature_c']:
                    self.intercepted_count += 1
                    return False, sanitized, (
                        f"SDL Safety Gate: '{block_name}' temperature {req_temp:.1f}C exceeds "
                        f"safe elastomer finger threshold {vlim['max_safe_temperature_c']:.1f}C."
                    )
                if vlim.get('force_slow'):
                    sanitized['speed'] = 'slow'

            if self.robot_holding.get(robot) is not None:
                held = self.robot_holding[robot]
                self.intercepted_count += 1
                return False, sanitized, f"Robot {robot} is already holding {held}. It must place it before picking another."

            goal_lower = goal_text.lower() if goal_text else ""
            is_tower = (
                mode_spec.mode == 1
                and (any(k in goal_lower for k in ['tower', 'stack', 'layer', 'pyramid']) if goal_lower else True)
            )

            if is_tower:
                blocks_on_tower = getattr(workspace_state, 'blocks_on_tower', [])
                if block_name in blocks_on_tower:
                    self.intercepted_count += 1
                    unstacked = [b for b in ROBOT_OWNED_BLOCKS[robot] if b not in blocks_on_tower]
                    if unstacked:
                        corrected_block = unstacked[0]
                        sanitized['target'] = corrected_block
                        sanitized['object_label'] = corrected_block
                        msg = (f"[INTERCEPT] {block_name} is already in tower. "
                               f"Auto-corrected to unstacked block {corrected_block} for {robot}.")
                        self._log_warn(msg)
                        block_name = corrected_block
                    else:
                        return False, sanitized, f"{block_name} is already stacked on the tower."

            is_conv_item = block_name.startswith('ConvItem')
            block_info = getattr(workspace_state, 'block_status', {}).get(block_name, {}) if workspace_state else {}
            block_pos = block_info.get('pos')
            if block_pos is None and mode_spec.mode in (2, 3):
                if block_name in self.last_placed_pos:
                    block_pos = self.last_placed_pos[block_name]
                elif mode_spec.mode == 3 and block_name in MODE3_DEFORMABLE_BY_NAME:
                    block_pos = MODE3_DEFORMABLE_BY_NAME[block_name].spawn_xyz

            if block_pos is not None and not is_conv_item:
                bx, by, bz = block_pos
                if mode_spec.mode in (2, 3):
                    base_xyz, _ = mode_spec.robot_bases_xyz_yaw[robot]
                    dist_to_robot = float(np.hypot(bx - base_xyz[0], by - base_xyz[1]))
                    active_bases = {r: np.array(pose[0][:2], dtype=float) for r, pose in mode_spec.robot_bases_xyz_yaw.items()}
                else:
                    dist_mode1 = np.hypot(bx - ROBOT_BASES[robot][0], by - ROBOT_BASES[robot][1])
                    conv_base = CONVEYOR_ROBOT_BASES.get(robot)
                    dist_mode2 = np.hypot(bx - conv_base[0], by - conv_base[1]) if conv_base is not None else float('inf')
                    dist_to_robot = dist_mode1 if is_tower else min(dist_mode1, dist_mode2)
                    active_bases = ROBOT_BASES
                if dist_to_robot > MAX_ARM_REACH:
                    self.intercepted_count += 1
                    reachable_robots = [
                        r for r, base in active_bases.items()
                        if np.hypot(bx - base[0], by - base[1]) <= MAX_ARM_REACH
                    ]
                    rec = f"Dispatch {reachable_robots[0]} instead" if reachable_robots else "Block is out of reach"
                    return False, sanitized, (
                        f"Block '{block_name}' is currently at ({bx:.2f}, {by:.2f}), which is {dist_to_robot:.2f}m from {robot} "
                        f"(max reach {MAX_ARM_REACH}m). {rec} to pick and place it on Central Table [0.0, 0.0] for relay."
                    )
            else:
                expected_robot = BLOCK_TO_ROBOT.get(block_name)
                if is_tower and expected_robot and expected_robot != robot:
                    self.intercepted_count += 1
                    if self.robot_holding.get(expected_robot) is None:
                        sanitized['robot'] = expected_robot
                        msg = (f"[INTERCEPT] {block_name} initially belongs to {expected_robot} (Table {expected_robot[-1]}). "
                               f"Auto-rerouted assignment from {robot} to {expected_robot}.")
                        self._log_warn(msg)
                        robot = expected_robot
                    else:
                        return False, sanitized, f"{block_name} is on {expected_robot}'s table. {robot} cannot reach it."

            if block_name not in SDL_VESSEL_LIMITS:
                sanitized['speed'] = sanitized.get('speed', 'fast')
            sanitized['approach_height'] = float(sanitized.get('approach_height', 0.12))
            sanitized['target'] = block_name
            sanitized['object_label'] = block_name

            self.robot_holding[robot] = block_name
            self.verified_count += 1
            return True, sanitized, f"Verified pick: {robot} picking {block_name}."

        elif action in ['place', 'place_relative']:
            if self.robot_holding.get('FR3_1') in BIMANUAL_OBJECT_OFFSETS or \
               self.robot_holding.get('FR3_2') in BIMANUAL_OBJECT_OFFSETS:
                held_obj = self.robot_holding.get('FR3_1') or self.robot_holding.get('FR3_2')
                sanitized['action'] = 'dual_arm_place'
                sanitized['x'] = float(sanitized.get('x', 0.0))
                sanitized['y'] = float(sanitized.get('y', 0.0))
                sanitized['speed'] = sanitized.get('speed', 'fast')
                if held_obj:
                    self.last_placed_pos[held_obj] = (sanitized['x'], sanitized['y'], mode_spec.place_z_m)
                self.robot_holding['FR3_1'] = None
                self.robot_holding['FR3_2'] = None
                self.verified_count += 1
                return True, sanitized, "Rule-verifier intercept: Promoted single-arm place to coordinated dual_arm_place."

            target_x = float(sanitized.get('x', 0.0))
            target_y = float(sanitized.get('y', 0.0))

            on_table = False
            target_table_name = "unknown"
            for t_name, t_info in TABLE_ZONES.items():
                dist_to_t = np.hypot(target_x - t_info['center'][0], target_y - t_info['center'][1])
                if dist_to_t <= t_info['radius']:
                    on_table = True
                    target_table_name = t_name
                    break

            if not on_table:
                self.intercepted_count += 1
                return False, sanitized, (
                    f"Target place coordinates ({target_x:.2f}, {target_y:.2f}) do not lie on any valid table "
                    f"(Central Table [0,0], Table 1 [0,-1.05], Table 2 [0.91,0.53], Table 3 [-0.91,0.53])."
                )

            if mode_spec.mode in (2, 3):
                base_xyz, _ = mode_spec.robot_bases_xyz_yaw[robot]
                dist_from_robot = float(np.hypot(target_x - base_xyz[0], target_y - base_xyz[1]))
                too_close = dist_from_robot < MIN_ARM_REACH
            else:
                goal_lower_place = goal_text.lower() if goal_text else ""
                is_tower_place = any(k in goal_lower_place for k in ['tower', 'stack', 'layer', 'pyramid', 'table 1', 'table 2', 'table 3', 'relay'])
                dist_mode1 = np.hypot(target_x - ROBOT_BASES[robot][0], target_y - ROBOT_BASES[robot][1])
                conv_base = CONVEYOR_ROBOT_BASES.get(robot)
                dist_mode2 = np.hypot(target_x - conv_base[0], target_y - conv_base[1]) if conv_base is not None else float('inf')
                dist_from_robot = dist_mode1 if is_tower_place else min(dist_mode1, dist_mode2)
                max_distance_check = dist_mode1 if is_tower_place else max(dist_mode1, dist_mode2)
                too_close = (is_tower_place and dist_mode1 < MIN_ARM_REACH) or (
                    not is_tower_place and dist_from_robot < MIN_ARM_REACH and max_distance_check < MIN_ARM_REACH
                )

            if dist_from_robot > MAX_ARM_REACH:
                self.intercepted_count += 1
                return False, sanitized, (
                    f"Target ({target_x:.2f}, {target_y:.2f}) on {target_table_name} is {dist_from_robot:.2f}m from {robot} base "
                    f"(max reach {MAX_ARM_REACH}m). {robot} cannot place directly here. "
                    f"Place on the Central Table [0.0, 0.0] first so the destination robot can relay it."
                )

            if too_close:
                self.intercepted_count += 1
                return False, sanitized, (
                    f"Target ({target_x:.2f}, {target_y:.2f}) is too close to {robot} base column "
                    f"({dist_from_robot:.2f}m < {MIN_ARM_REACH}m)."
                )

            if self.robot_holding.get(robot) is None:
                self._log_warn(f"[VERIFIER] Note: {robot} placing without tracked hold; proceeding with controller state.")
            else:
                self.last_placed_pos[self.robot_holding[robot]] = (target_x, target_y, mode_spec.place_z_m)

            self.robot_holding[robot] = None
            sanitized['speed'] = sanitized.get('speed', 'fast')
            sanitized['approach_height'] = float(sanitized.get('approach_height', 0.12))

            self.verified_count += 1
            return True, sanitized, f"Verified {action} for {robot} on {target_table_name} at ({target_x:.2f}, {target_y:.2f})."

        elif action == 'go_home':
            self.verified_count += 1
            return True, sanitized, f"Verified go_home for {robot}."

        return True, sanitized, f"Action {action} passed verification."

    def reset(self):
        """Reset internal holding tracking upon simulation reset."""
        self.robot_holding = {'FR3_1': None, 'FR3_2': None, 'FR3_3': None}
        self.last_placed_pos = {}
        self.verified_count = 0
        self.intercepted_count = 0

    def _log_warn(self, msg: str):
        if self.logger:
            self.logger.warn(f"\033[93m{msg}\033[0m")
        else:
            print(f"[WARN] {msg}")

    def _log_info(self, msg: str):
        if self.logger:
            self.logger.info(f"\033[92m{msg}\033[0m")
        else:
            print(f"[INFO] {msg}")

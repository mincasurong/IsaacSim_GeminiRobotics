import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Literal, Optional, Tuple
import numpy as np

WorkcellMode = Literal[1, 2, 3]


@dataclass(frozen=True)
class DeformableObjectSpec:
    prim_name: str
    kind: Literal["surface", "volume", "handle"]
    spawn_xyz: Tuple[float, float, float]
    bimanual_offsets: Optional[Tuple[float, float]] = None
    default_tension_m: float = 0.0
    max_tension_m: float = 0.060


@dataclass(frozen=True)
class WorkcellModeSpec:
    mode: WorkcellMode
    robot_bases_xyz_yaw: Dict[str, Tuple[Tuple[float, float, float], float]]
    table_surface_z_m: float
    place_z_m: float
    central_mutex_half_width_m: float
    tracked_tf_prims: Tuple[str, ...]


MODE3_DEFORMABLE_SPECS: Tuple[DeformableObjectSpec, ...] = (
    DeformableObjectSpec("DeformableClothTowel", "surface", (0.00, -0.24, 0.216), (-0.18, 0.18), 0.035, 0.060),
    DeformableObjectSpec("ClothCornerLeft", "handle", (-0.18, -0.24, 0.226)),
    DeformableObjectSpec("ClothCornerRight", "handle", (0.18, -0.24, 0.226)),
    DeformableObjectSpec("DeformableGarmentShirt", "surface", (0.00, 0.18, 0.216), (-0.20, 0.20), 0.035, 0.060),
    DeformableObjectSpec("ShirtSleeveLeft", "handle", (-0.20, 0.18, 0.226)),
    DeformableObjectSpec("ShirtSleeveRight", "handle", (0.20, 0.18, 0.226)),
    DeformableObjectSpec("SoftSpongeLeft", "volume", (-0.36, -0.20, 0.226)),
    DeformableObjectSpec("SoftPouchRight", "volume", (0.36, -0.20, 0.226)),
    DeformableObjectSpec("SoftPillowCenter", "volume", (0.00, -0.44, 0.226)),
)

MODE3_DEFORMABLE_BY_NAME: Dict[str, DeformableObjectSpec] = {
    spec.prim_name: spec for spec in MODE3_DEFORMABLE_SPECS
}

WORKCELL_MODES: Dict[int, WorkcellModeSpec] = {
    1: WorkcellModeSpec(
        mode=1,
        robot_bases_xyz_yaw={
            "FR3_1": ((0.0, -0.45, 0.20), math.radians(168.0)),
            "FR3_2": ((0.3897, 0.225, 0.20), math.radians(-64.0)),
            "FR3_3": ((-0.3897, 0.225, 0.20), math.radians(42.0)),
        },
        table_surface_z_m=0.20,
        place_z_m=0.335,
        central_mutex_half_width_m=0.18,
        tracked_tf_prims=tuple(f"Block{i}" for i in range(1, 10)),
    ),
    2: WorkcellModeSpec(
        mode=2,
        robot_bases_xyz_yaw={
            "FR3_1": ((-0.70, 0.0, 0.20), math.pi / 2.0),
            "FR3_2": ((0.70, 0.0, 0.20), math.pi / 2.0),
        },
        table_surface_z_m=0.20,
        place_z_m=0.350,
        central_mutex_half_width_m=0.18,
        tracked_tf_prims=("LongBar",) + tuple(f"ConvItem{i}" for i in range(10)),
    ),
    3: WorkcellModeSpec(
        mode=3,
        robot_bases_xyz_yaw={
            "FR3_1": ((-0.70, 0.0, 0.20), math.pi / 2.0),
            "FR3_2": ((0.70, 0.0, 0.20), math.pi / 2.0),
        },
        table_surface_z_m=0.208,
        place_z_m=0.232,
        central_mutex_half_width_m=0.18,
        tracked_tf_prims=tuple(s.prim_name for s in MODE3_DEFORMABLE_SPECS),
    ),
}


def get_workcell_mode_spec(workcell_mode: int = 1) -> WorkcellModeSpec:
    normalized = 3 if workcell_mode in (3, 6) else (2 if workcell_mode in (2, 5) else 1)
    return WORKCELL_MODES[normalized]

WORKSPACE = {
    'robots': {
        'FR3_1': {
            'base_xy': np.array([0.0, -0.45]),
            'table_center': np.array([0.0, -1.05]),
            'quadrant': 'bottom',
        },
        'FR3_2': {
            'base_xy': np.array([0.3897, 0.225]),
            'table_center': np.array([0.909, 0.525]),
            'quadrant': 'top-right',
        },
        'FR3_3': {
            'base_xy': np.array([-0.3897, 0.225]),
            'table_center': np.array([-0.909, 0.525]),
            'quadrant': 'top-left',
        },
    },
    'central_table': {
        'center': np.array([0.0, 0.0]),
        'bounds': ((-0.15, 0.15), (-0.15, 0.15)),
    },
    'block_height': 0.045,
    'table_surface_z': 0.30,
    'conveyor_speed': 0.08,
    'conveyor_direction': np.array([1.0, 0.0, 0.0]),
    'conveyor_surface_z': 0.50,
    'buffer_table_z': 0.32,
}

for _cand in (
    Path(__file__).resolve().parents[4] / "private" / "research" / "stamp_v2_sota",
):
    if _cand.is_dir():
        if str(_cand) not in sys.path:
            sys.path.insert(0, str(_cand))
        try:
            from sota_v2_overlay import SOTA_V2_WORKSPACE_OVERLAY

            WORKSPACE.update(SOTA_V2_WORKSPACE_OVERLAY)
        except Exception:
            pass
        break

"""Shared Isaac Sim 6.0 performance, decoupled PhysX stepping, and benchmarking utilities."""

from __future__ import annotations

import argparse
import time
from typing import Any, Dict, List, Optional


def add_perf_args(parser: argparse.ArgumentParser) -> argparse.ArgumentParser:
    parser.add_argument(
        "--turbo",
        default=False,
        action="store_true",
        help="Enable decoupled multi-substep PhysX, uncap main loop FPS, skip heavy background/PiP, and strip expensive RTX passes.",
    )
    parser.add_argument(
        "--physics-steps-per-render",
        type=int,
        default=0,
        help="PhysX simulation steps executed per Kit render tick (0 = auto: 1 normal, 4 GUI turbo, 32 headless turbo).",
    )
    parser.add_argument(
        "--no-background",
        default=False,
        action="store_true",
        help="Skip loading heavy simple_room.usd background meshes to speed up startup and RTX BVH updates.",
    )
    parser.add_argument(
        "--enable-pip",
        default=False,
        action="store_true",
        help="Auto-open the secondary 320x240 wrist PiP RTX viewport on GUI startup (disabled by default for ~1.7x higher GUI FPS).",
    )
    parser.add_argument(
        "--benchmark-steps",
        type=int,
        default=0,
        help="Run N physics steps after warmup, print measured steps/s and x-real-time speedup, then exit.",
    )
    parser.add_argument(
        "--max-fps",
        type=int,
        default=60,
        help="Main loop rate limit in non-turbo interactive GUI mode (0 = uncapped).",
    )
    return parser


def resolve_steps_per_render(args: argparse.Namespace) -> int:
    explicit = int(getattr(args, "physics_steps_per_render", 0) or 0)
    if explicit > 0:
        return explicit
    bench = int(getattr(args, "benchmark_steps", 0) or 0)
    headless = bool(getattr(args, "headless", False))
    turbo = bool(getattr(args, "turbo", False))
    if bench > 0 and headless:
        return 64
    if headless and turbo:
        return 32
    if turbo:
        return 4
    return 1


def should_skip_background(args: argparse.Namespace) -> bool:
    return bool(
        getattr(args, "no_background", False)
        or getattr(args, "turbo", False)
        or getattr(args, "headless", False)
        or int(getattr(args, "benchmark_steps", 0) or 0) > 0
    )


def should_auto_open_pip(args: argparse.Namespace) -> bool:
    if getattr(args, "headless", False) or getattr(args, "test", False) or getattr(args, "turbo", False):
        return False
    return bool(getattr(args, "enable_pip", False))


def build_simulation_app_config(
    args: argparse.Namespace,
    *,
    default_width: int = 1280,
    default_height: int = 720,
    enable_ao: bool = False,
    enable_sampled_lighting: bool = False,
) -> Dict[str, Any]:
    headless = bool(getattr(args, "headless", False))
    test_mode = bool(getattr(args, "test", False))
    turbo = bool(getattr(args, "turbo", False))
    bench = int(getattr(args, "benchmark_steps", 0) or 0) > 0
    max_fps = int(getattr(args, "max_fps", 60) or 0)

    uncapped = headless or test_mode or turbo or bench or max_fps <= 0
    fast_headless = headless and (turbo or bench)

    ao_flag = "true" if (enable_ao and not turbo and not headless) else "false"
    sampled_flag = "true" if (enable_sampled_lighting and not turbo and not headless) else "false"

    extra_args: List[str] = [
        f"--/app/runLoops/main/rateLimitEnabled={'false' if uncapped else 'true'}",
        "--/app/useFabricSceneDelegate=true",
        "--/rtx-transient/dlssg/enabled=false",
        "--/rtx/post/dlss/execMode=0",
        "--/rtx/reflections/enabled=false",
        f"--/rtx/ambientOcclusion/enabled={ao_flag}",
        "--/rtx/indirectDiffuse/enabled=false",
        "--/rtx/translucency/enabled=false",
        f"--/rtx/directLighting/sampledLighting/enabled={sampled_flag}",
        "--/omni/replicator/asyncRendering=false",
    ]
    if not uncapped:
        extra_args.append(f"--/app/runLoops/main/rateLimitFrequency={max_fps}")
    if turbo or fast_headless:
        extra_args.extend([
            "--/rtx/shadows/enabled=false",
            "--/rtx/post/aa/op=0",
            "--/rtx/raytracing/subsurface/enabled=false",
            "--/rtx/raytracing/maxBounces=0",
            "--/physics/updateToUsd=false",
            "--/physics/updateVelocitiesToUsd=false",
            "--/physics/outputVelocitiesLocalSpace=true",
        ])

    small_headless = headless and not bool(getattr(args, "enable_cameras", False))
    return {
        "renderer": "RayTracedLighting",
        "width": 320 if small_headless else default_width,
        "height": 320 if small_headless else default_height,
        "headless": headless,
        "physics_gpu": 0,
        "multi_gpu": False,
        "sync_loads": True,
        "fast_shutdown": True,
        "extra_args": extra_args,
    }


def apply_post_init_perf_settings(
    args: argparse.Namespace,
    carb_settings: Any,
    *,
    default_update_to_usd: bool = False,
    default_fabric_points: bool = False,
    enable_ao: bool = False,
    enable_sampled_lighting: bool = False,
) -> None:
    if carb_settings is None:
        return
    headless = bool(getattr(args, "headless", False))
    turbo = bool(getattr(args, "turbo", False))
    bench = int(getattr(args, "benchmark_steps", 0) or 0) > 0
    fast = turbo or bench

    try:
        carb_settings.set("/rtx/post/dlss/execMode", 0)
        carb_settings.set_bool("/rtx/reflections/enabled", False)
        carb_settings.set_bool("/rtx/ambientOcclusion/enabled", bool(enable_ao and not fast and not headless))
        carb_settings.set_bool("/rtx/indirectDiffuse/enabled", False)
        carb_settings.set_bool("/rtx/translucency/enabled", False)
        carb_settings.set_bool("/rtx/directLighting/sampledLighting/enabled", bool(enable_sampled_lighting and not fast and not headless))
        if fast:
            carb_settings.set_bool("/rtx/shadows/enabled", False)
        carb_settings.set_bool("/physics/updateToUsd", bool(default_update_to_usd and not fast and not headless))
        carb_settings.set_bool("/physics/updateVelocitiesToUsd", False)
        if default_fabric_points:
            carb_settings.set_bool("/physics/fabricUpdatePoints", bool(not (headless and fast)))
    except Exception:
        pass


def configure_fast_physics_scene(
    physx_scene_api: Any,
    args: argparse.Namespace,
    *,
    default_hz: int = 120,
    turbo_hz: int = 60,
) -> int:
    turbo = bool(getattr(args, "turbo", False)) or int(getattr(args, "benchmark_steps", 0) or 0) > 0
    hz = turbo_hz if turbo else default_hz
    try:
        physx_scene_api.CreateTimeStepsPerSecondAttr().Set(int(hz))
        if turbo:
            if hasattr(physx_scene_api, "CreateEnableCCDAttr"):
                physx_scene_api.CreateEnableCCDAttr().Set(False)
            if hasattr(physx_scene_api, "CreateEnableStabilizationAttr"):
                physx_scene_api.CreateEnableStabilizationAttr().Set(False)
    except Exception:
        pass
    return hz


class TurboPhysicsStepper:
    """Decoupled PhysX substepper that runs N physics steps per Kit render frame."""

    def __init__(
        self,
        simulation_app: Any,
        *,
        dt: float = 1.0 / 60.0,
        steps_per_render: int = 1,
        headless: bool = False,
    ) -> None:
        self.simulation_app = simulation_app
        self.dt = float(dt)
        self.steps_per_render = max(1, int(steps_per_render))
        self.headless = bool(headless)
        self._physx: Optional[Any] = None
        self.sim_time: float = 0.0
        self.total_physics_steps: int = 0
        self.total_render_frames: int = 0

    def _get_physx(self) -> Optional[Any]:
        if self._physx is None:
            try:
                import omni.physx

                self._physx = omni.physx.get_physx_interface()
            except Exception:
                self._physx = None
        return self._physx

    def step_physics_only(self, num_steps: int, *, sync_fabric: bool = False) -> int:
        px = self._get_physx()
        if px is None or num_steps <= 0:
            return 0
        dt = self.dt
        t = self.sim_time
        for _ in range(num_steps):
            px.update_simulation(dt, t)
            t += dt
        if sync_fabric:
            px.update_transformations(True, False, False, False)
        self.sim_time = t
        self.total_physics_steps += num_steps
        return num_steps

    def step(self, *, is_playing: bool = True, render: bool = True) -> int:
        if not is_playing:
            self.simulation_app.update()
            self.total_render_frames += 1
            return 0

        if not render:
            return self.step_physics_only(self.steps_per_render, sync_fabric=False)

        extra_steps = self.steps_per_render - 1
        if extra_steps > 0:
            self.step_physics_only(extra_steps, sync_fabric=not self.headless)

        self.simulation_app.update()
        self.sim_time += self.dt
        self.total_physics_steps += 1
        self.total_render_frames += 1
        return self.steps_per_render

    def run_benchmark(self, total_steps: int, *, label: str = "IsaacSim") -> Dict[str, float]:
        n = max(60, int(total_steps))
        t_base0 = time.perf_counter()
        base_frames = min(60, n)
        for _ in range(base_frames):
            self.simulation_app.update()
        t_base = max(1e-6, time.perf_counter() - t_base0)
        base_sps = base_frames / t_base
        base_rt = base_sps * self.dt

        t_turbo0 = time.perf_counter()
        remaining = n
        burst = max(self.steps_per_render, 64)
        while remaining > 0:
            chunk = min(burst, remaining)
            self.step_physics_only(chunk, sync_fabric=False)
            remaining -= chunk
        self.step_physics_only(1, sync_fabric=True)
        t_turbo = max(1e-6, time.perf_counter() - t_turbo0)
        turbo_sps = (n + 1) / t_turbo
        turbo_rt = turbo_sps * self.dt
        speedup = turbo_sps / max(1e-6, base_sps)

        print(
            f"[PERF BENCHMARK | {label}] "
            f"render_update={base_sps:.1f} steps/s ({base_rt:.2f}x RT) | "
            f"decoupled_physx={turbo_sps:.1f} steps/s ({turbo_rt:.1f}x RT) | "
            f"speedup={speedup:.1f}x ({n} steps in {t_turbo:.3f}s)",
            flush=True,
        )
        return {
            "render_steps_per_sec": round(base_sps, 2),
            "render_realtime_x": round(base_rt, 2),
            "turbo_steps_per_sec": round(turbo_sps, 2),
            "turbo_realtime_x": round(turbo_rt, 2),
            "speedup_vs_render_x": round(speedup, 2),
            "benchmark_wall_s": round(t_turbo, 4),
        }


if __name__ == "__main__":
    import ctypes
    import os
    import sys

    _isaac_rel = os.environ.get("ISAAC_PATH", r"D:\git\isaacsim\src\isaacsim\_build\windows-x86_64\release")
    _dll = os.path.join(_isaac_rel, "exts", "isaacsim.ros2.core", "jazzy", "lib", "tinyxml2.dll")
    if os.path.exists(_dll):
        try:
            ctypes.WinDLL(_dll)
        except OSError:
            pass

    from isaacsim.simulation_app import SimulationApp

    p = argparse.ArgumentParser()
    p.add_argument("--headless", default=True, action="store_true")
    p.add_argument("--test", default=False, action="store_true")
    add_perf_args(p)
    _args, _unk = p.parse_known_args()
    sys.argv = [sys.argv[0]] + _unk
    _args.turbo = True
    _args.benchmark_steps = _args.benchmark_steps or 3000

    app = SimulationApp(build_simulation_app_config(_args))
    import isaacsim.core.experimental.utils.app as app_utils
    import omni.usd
    from pxr import Gf, PhysxSchema, UsdPhysics

    stage = omni.usd.get_context().get_stage()
    ps = UsdPhysics.Scene.Define(stage, "/PhysicsScene")
    ps.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    ps.CreateGravityMagnitudeAttr().Set(9.81)
    api = PhysxSchema.PhysxSceneAPI.Apply(stage.GetPrimAtPath("/PhysicsScene"))
    configure_fast_physics_scene(api, _args)
    app_utils.play()
    for _ in range(10):
        app.update()
    stepper = TurboPhysicsStepper(app, dt=1.0 / 60.0, steps_per_render=resolve_steps_per_render(_args), headless=True)
    stepper.run_benchmark(_args.benchmark_steps, label="ProbeEmptyScene")
    app.close()

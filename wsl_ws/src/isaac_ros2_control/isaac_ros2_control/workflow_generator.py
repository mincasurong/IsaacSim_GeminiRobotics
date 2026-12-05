#!/usr/bin/env python3
"""
Workflow Generator Engine
Converts natural language user instructions into structured parallel Directed Acyclic Graphs (DAGs)
with nodes, coordinates, robot assignments, and execution edges using gemini-4-hydrogen.
"""

import argparse
import json
import os
import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Tuple

if hasattr(sys.stdout, "reconfigure"):
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass

try:
    from google import genai
    from google.genai import types as genai_types
    GENAI_AVAILABLE = True
except ImportError:
    GENAI_AVAILABLE = False

try:
    from isaac_ros2_control import gemini_config, gemini_decisions
    from isaac_ros2_control.workspace_config import MODE3_DEFORMABLE_BY_NAME
except ImportError:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import gemini_config
    import gemini_decisions
    from workspace_config import MODE3_DEFORMABLE_BY_NAME

PreFlightGate = None
WriteBackPlannerLoop = None
ContentionAwareWavefrontScheduler = None
for _research_cand in (
    Path(__file__).resolve().parents[4] / "private" / "research",
    Path.home() / "catkin_ws" / "private" / "research",
):
    if _research_cand.is_dir():
        if str(_research_cand) not in sys.path:
            sys.path.insert(0, str(_research_cand))
        try:
            from src.scheduler.rcpsp_wavefront import ContentionAwareWavefrontScheduler
            from src.shield.pre_flight_gate import PreFlightGate, WriteBackPlannerLoop
        except Exception:
            pass
        break


def _build_mode3_deformable_tamp_dag() -> Dict[str, Any]:
    return {
        "reasoning": (
            "4-Stage Mode 3 Deformable Clothes & Garment Folding TAMP: "
            "(1) FR3_1 and FR3_2 stage auxiliary soft-laundry items SoftSpongeLeft and SoftPouchRight in parallel, "
            "(2) FR3_1 hands over SoftSpongeLeft to FR3_2 via central zone [0.0, -0.04], "
            "(3) FR3_1+FR3_2 perform bimanual tensioned unfolding of DeformableClothTowel with tension_offset=0.035m and place flat at [0.0, -0.24], "
            "(4) FR3_1 folds ClothCornerLeft inward to [0.08, -0.24] followed by parallel ShirtSleeveLeft/ShirtSleeveRight garment sleeve folding (closed-loop span <= 0.20m)."
        ),
        "nodes": [
            {"id": "1", "action": "pick", "robot": "FR3_1", "target": "SoftSpongeLeft", "x": -0.36, "y": -0.20, "z": 0.226, "speed": "fast"},
            {"id": "2", "action": "pick", "robot": "FR3_2", "target": "SoftPouchRight", "x": 0.36, "y": -0.20, "z": 0.226, "speed": "fast"},
            {"id": "3", "action": "place", "robot": "FR3_1", "target": "SoftSpongeLeft", "x": -0.26, "y": -0.04, "z": 0.232, "speed": "fast"},
            {"id": "4", "action": "place", "robot": "FR3_2", "target": "SoftPouchRight", "x": 0.26, "y": -0.04, "z": 0.232, "speed": "fast"},
            {"id": "5", "action": "pick", "robot": "FR3_1", "target": "SoftSpongeLeft", "x": -0.26, "y": -0.04, "z": 0.232, "speed": "fast"},
            {"id": "6", "action": "place", "robot": "FR3_1", "target": "SoftSpongeLeft", "x": 0.0, "y": -0.04, "z": 0.232, "speed": "fast"},
            {"id": "7", "action": "pick", "robot": "FR3_2", "target": "SoftSpongeLeft", "x": 0.0, "y": -0.04, "z": 0.232, "speed": "fast"},
            {"id": "8", "action": "place", "robot": "FR3_2", "target": "SoftSpongeLeft", "x": 0.32, "y": 0.06, "z": 0.232, "speed": "fast"},
            {
                "id": "9",
                "action": "dual_arm_pick",
                "robot": "FR3_1+FR3_2",
                "target": "DeformableClothTowel",
                "offset_1": -0.18,
                "offset_2": 0.18,
                "tension_offset": 0.035,
                "x": 0.0,
                "y": -0.24,
                "z": 0.226,
                "speed": "fast",
            },
            {
                "id": "10",
                "action": "dual_arm_place",
                "robot": "FR3_1+FR3_2",
                "target": "DeformableClothTowel",
                "offset_1": -0.18,
                "offset_2": 0.18,
                "tension_offset": 0.035,
                "x": 0.0,
                "y": -0.24,
                "z": 0.232,
                "speed": "fast",
            },
            {"id": "11", "action": "pick", "robot": "FR3_1", "target": "ClothCornerLeft", "x": -0.18, "y": -0.24, "z": 0.226, "speed": "fast"},
            {"id": "12", "action": "place", "robot": "FR3_1", "target": "ClothCornerLeft", "x": 0.08, "y": -0.24, "z": 0.232, "speed": "fast"},
            {"id": "13", "action": "pick", "robot": "FR3_1", "target": "ShirtSleeveLeft", "x": -0.20, "y": 0.18, "z": 0.226, "speed": "fast"},
            {"id": "14", "action": "pick", "robot": "FR3_2", "target": "ShirtSleeveRight", "x": 0.20, "y": 0.18, "z": 0.226, "speed": "fast"},
            {"id": "15", "action": "place", "robot": "FR3_1", "target": "ShirtSleeveLeft", "x": -0.05, "y": 0.18, "z": 0.232, "speed": "fast"},
            {"id": "16", "action": "place", "robot": "FR3_2", "target": "ShirtSleeveRight", "x": 0.05, "y": 0.18, "z": 0.232, "speed": "fast"},
        ],
        "edges": [
            {"source": "1", "target": "3"},
            {"source": "2", "target": "4"},
            {"source": "3", "target": "5"},
            {"source": "4", "target": "5"},
            {"source": "5", "target": "6"},
            {"source": "6", "target": "7"},
            {"source": "7", "target": "8"},
            {"source": "8", "target": "9"},
            {"source": "9", "target": "10"},
            {"source": "10", "target": "11"},
            {"source": "11", "target": "12"},
            {"source": "12", "target": "13"},
            {"source": "12", "target": "14"},
            {"source": "13", "target": "15"},
            {"source": "14", "target": "16"},
        ],
    }


def _validate_and_schedule_mode3_dag(graph: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
    out = graph
    passed = True
    if PreFlightGate is not None:
        gate = PreFlightGate(mode="strict", workcell_mode=3)
        if WriteBackPlannerLoop is not None:
            wb = WriteBackPlannerLoop(gate, max_retries=3)
            out, _, _ = wb.validate_and_repair_dag(out)
        passed, _ = gate.validate(out)
    if passed and ContentionAwareWavefrontScheduler is not None:
        out = ContentionAwareWavefrontScheduler(mode="rcpsp").schedule_dag(out)
    return passed, out


def _auto_layout_dag(
    nodes: List[Dict[str, Any]],
    edges: List[Dict[str, Any]],
    mode: int = 1,
) -> List[Dict[str, Any]]:
    if not nodes:
        return []
    node_ids = [str(n.get("id", idx + 1)) for idx, n in enumerate(nodes)]
    preds: Dict[str, List[str]] = {nid: [] for nid in node_ids}
    for e in edges or []:
        s = str(e.get("source", ""))
        t = str(e.get("target", ""))
        if s in preds and t in preds and s != t:
            preds[t].append(s)

    depth: Dict[str, int] = {}

    def get_depth(nid: str, visited: set) -> int:
        if nid in depth:
            return depth[nid]
        if nid in visited or not preds.get(nid):
            depth[nid] = 0
            return 0
        visited.add(nid)
        d = 1 + max(get_depth(p, visited) for p in preds[nid])
        depth[nid] = d
        return d

    for nid in node_ids:
        get_depth(nid, set())

    waves: Dict[int, List[Dict[str, Any]]] = {}
    for idx, n in enumerate(nodes):
        nid = str(n.get("id", idx + 1))
        n["id"] = nid
        w = depth.get(nid, 0)
        waves.setdefault(w, []).append(n)

    is_mode3 = mode in (3, 6)
    latest_obj_xyz: Dict[str, Tuple[float, float, float]] = {
        name: spec.spawn_xyz for name, spec in MODE3_DEFORMABLE_BY_NAME.items()
    }
    held_by_arm: Dict[str, str] = {}

    for w_idx, w_nodes in sorted(waves.items()):
        count = len(w_nodes)
        for col_idx, n in enumerate(w_nodes):
            if count == 1:
                default_x = 280
            elif count == 2:
                default_x = 120 + col_idx * 340
            else:
                default_x = 80 + col_idx * 260
            default_y = 50 + w_idx * 180
            n["x_pos"] = int(default_x)
            n["y_pos"] = int(default_y)

            raw_act = str(n.get("action") or n.get("subtask_name") or n.get("type") or "pick").strip().lower()
            if "dual" in raw_act and "pick" in raw_act:
                n["action"] = "dual_arm_pick"
            elif "circle" in raw_act or "wave" in raw_act:
                n["action"] = "dual_arm_circle"
            elif "dual" in raw_act and "place" in raw_act:
                n["action"] = "dual_arm_place"
            elif "place" in raw_act:
                n["action"] = "place"
            elif "home" in raw_act:
                n["action"] = "go_home"
            else:
                n["action"] = "pick"

            raw_rob = str(n.get("robot") or n.get("agent") or ("FR3_1+FR3_2" if "dual_arm" in n["action"] else "FR3_1")).strip().upper()
            if ("FR3_1" in raw_rob and "FR3_2" in raw_rob) or "+" in raw_rob or "dual_arm" in n["action"]:
                n["robot"] = "FR3_1+FR3_2"
            elif "FR3_2" in raw_rob or "ROBOT2" in raw_rob or raw_rob.endswith("2"):
                n["robot"] = "FR3_2"
            elif "FR3_3" in raw_rob or "ROBOT3" in raw_rob or raw_rob.endswith("3"):
                n["robot"] = "FR3_3"
            else:
                n["robot"] = "FR3_1"

            default_target = held_by_arm.get(n["robot"]) if n["action"] in ("place", "dual_arm_place") else None
            if not default_target:
                default_target = "DeformableClothTowel" if (is_mode3 and "dual_arm" in n["action"]) else (
                    "LongBar" if "dual_arm" in n["action"] else ("SoftSpongeLeft" if is_mode3 else "Block1")
                )
            raw_target = n.get("target") or n.get("object_label") or n.get("object") or default_target
            n["target"] = str(raw_target)
            if n["target"].lower() in (
                "longbar",
                "long_bar",
                "heavyenginepart",
                "deformableclothtowel",
                "deformablegarmentshirt",
            ) and n["action"] == "pick":
                n["action"] = "dual_arm_pick"
                n["robot"] = "FR3_1+FR3_2"

            if n["action"] == "dual_arm_pick" and n["target"] in ("DeformableClothTowel", "DeformableGarmentShirt"):
                n.setdefault("offset_1", -0.20 if n["target"] == "DeformableGarmentShirt" else -0.18)
                n.setdefault("offset_2", 0.20 if n["target"] == "DeformableGarmentShirt" else 0.18)
                n.setdefault("tension_offset", 0.035)
            elif n.get("tension_offset") is not None:
                n["tension_offset"] = float(n["tension_offset"])

            loc = str(n.get("location") or "").lower()
            loc_coords = {
                "table_1": (0.0, -1.05),
                "table 1": (0.0, -1.05),
                "table_2": (0.91, 0.53),
                "table 2": (0.91, 0.53),
                "table_3": (-0.91, 0.53),
                "table 3": (-0.91, 0.53),
                "table_4": (0.0, 0.0),
                "center": (0.0, 0.0),
                "central": (0.0, 0.0),
                "central_table": (0.0, 0.0),
            }
            default_xy = (0.0, 0.0)
            if is_mode3 and n["target"] in latest_obj_xyz and n["action"] in ("pick", "dual_arm_pick"):
                cur_xyz = latest_obj_xyz[n["target"]]
                default_xy = (cur_xyz[0], cur_xyz[1])
                n.setdefault("z", float(cur_xyz[2]))
            elif is_mode3 and n["action"] in ("place", "dual_arm_place"):
                default_xy = (0.0, -0.24) if n["action"] == "dual_arm_place" else (0.0, -0.04)
                n.setdefault("z", 0.232)
            for k_loc, xy in loc_coords.items():
                if k_loc in loc:
                    default_xy = xy
                    break
            n["x"] = float(n.get("x") if n.get("x") is not None else (n.get("target_x") if n.get("target_x") is not None else default_xy[0]))
            n["y"] = float(n.get("y") if n.get("y") is not None else (n.get("target_y") if n.get("target_y") is not None else default_xy[1]))
            n.setdefault("speed", "fast")

            if n["action"] in ("pick", "dual_arm_pick"):
                held_by_arm[n["robot"]] = n["target"]
            elif n["action"] in ("place", "dual_arm_place"):
                moved_obj = held_by_arm.pop(n["robot"], None) or n["target"]
                if moved_obj:
                    latest_obj_xyz[moved_obj] = (n["x"], n["y"], float(n.get("z", 0.232)))
    return nodes


def _default_prompt_for_mode(mode: int) -> str:
    if mode in (3, 6):
        return (
            "Execute 4-stage Mode 3 Deformable Clothes & Garment Folding TAMP: "
            "1) FR3_1 and FR3_2 stage SoftSpongeLeft and SoftPouchRight in parallel, "
            "2) hand over SoftSpongeLeft from FR3_1 to FR3_2 via central zone [0.0, -0.04], "
            "3) dual_arm_pick DeformableClothTowel with tension_offset=0.035 and dual_arm_place flat at [0.0, -0.24], "
            "4) fold ClothCornerLeft inward to [0.08, -0.24] and fold ShirtSleeveLeft and ShirtSleeveRight in parallel (span <= 0.20m)."
        )
    if mode in (2, 5):
        return "Parallel dual-arm conveyor stream intercept and LongBar bimanual placement"
    return "Build 3-layer tower with maximum parallelism"


class WorkflowGeneratorEngine:
    """Generates visual task workflow graphs with parallel execution branches."""

    def __init__(self, model_override: str = "", offline: bool = False):
        env_disables_api = (
            offline
            or os.getenv("WORKFLOW_OFFLINE") == "1"
            or ("GEMINI_API_KEY" in os.environ and os.environ["GEMINI_API_KEY"].strip() == "")
        )
        self.model_override = str(model_override or "").strip()
        self.api_key = "" if env_disables_api else gemini_config.get_api_key()
        self.model_name = self.model_override or os.getenv("WORKFLOW_MODEL") or gemini_config.get_model_name() or "gemini-4-hydrogen"
        self.escalation_model = gemini_config.get_escalation_model()
        self.decision_model = gemini_config.get_decision_model()
        self.client = genai.Client(api_key=self.api_key) if (GENAI_AVAILABLE and self.api_key) else None
        self.decision_client = gemini_decisions.GeminiDecisionClient(
            api_key="" if env_disables_api else self.api_key,
            model_name=self.decision_model,
            client=self.client,
        )

    def generate_workflow(self, prompt: str, mode: int = 1) -> Dict[str, Any]:
        """Synthesize natural language prompt into a DAG of task blocks and edges."""
        effective_prompt = (prompt or "").strip() or _default_prompt_for_mode(mode)
        if self.client:
            try:
                system_prompt = """
You are the Gemini-4-Hydrogen Multi-Robot Workflow Architect for a physical AI workcell with Franka FR3 arms.
Workstation Layout:
- Mode 1: 3-Robot Tower Assembly. FR3_1 (Table 1 [0, -1.05], Block1..Block3), FR3_2 (Table 2 [0.91, 0.53], Block4..Block6), FR3_3 (Table 3 [-0.91, 0.53], Block7..Block9). Shared Central Table [0.0, 0.0].
- Mode 2 / Mode 5: Conveyor Dual-Arm Cell (ONLY FR3_1 at [-0.70, 0.0, 0.20] and FR3_2 at [+0.70, 0.0, 0.20]; NO FR3_3). Conveyor at Y=0.50m (ConvItem0..9). LongBar (0.8m) centered at [0.0, 0.0].
- Mode 3 / Mode 6: Deformable Object Task and Motion Planning (TAMP) Cell (ONLY FR3_1 at [-0.70, 0.0, 0.20] and FR3_2 at [+0.70, 0.0, 0.20], max reach 0.85m; NEVER use FR3_3). /MainTable surface Z=0.208m, place Z=0.232m, central handover zone [0.0, -0.04].
  Deformable & Handle Prims:
  * DeformableClothTowel [0.0, -0.24], ClothCornerLeft [-0.18, -0.24], ClothCornerRight [+0.18, -0.24]
  * DeformableGarmentShirt [0.0, +0.18], ShirtSleeveLeft [-0.20, +0.18], ShirtSleeveRight [+0.20, +0.18]
  * SoftSpongeLeft [-0.36, -0.20], SoftPouchRight [+0.36, -0.20], SoftPillowCenter [0.0, -0.44]
  Canonical 4-Stage Mode 3 Deformable TAMP Sequence:
  1) Parallel SoftSpongeLeft (FR3_1 -> [-0.26, -0.04]) + SoftPouchRight (FR3_2 -> [+0.26, -0.04]) pick/place
  2) SoftSpongeLeft handover from FR3_1 to [0.0, -0.04], then FR3_2 picks SoftSpongeLeft and places at [0.32, 0.06]
  3) DeformableClothTowel dual_arm_pick (robot="FR3_1+FR3_2", offset_1=-0.18, offset_2=0.18, tension_offset=0.035) -> dual_arm_place at [0.0, -0.24]
  4) ClothCornerLeft fold (FR3_1 -> [0.08, -0.24]) + parallel ShirtSleeveLeft (FR3_1 -> [-0.05, 0.18]) & ShirtSleeveRight (FR3_2 -> [0.05, 0.18]) fold (sleeve span <= 0.20m)

CRITICAL INSTRUCTION - MAXIMIZE PARALLELISM:
- Schedule independent robot arms as parallel branches without edges between them.
- Only add edges for physical dependencies (pick before place, handover staging, bimanual barriers, or central zone mutex).

Available Actions & Node Fields:
- "pick": robot ("FR3_1", "FR3_2", or "FR3_3" in Mode 1 only), target, speed ("fast")
- "place": robot, x (float), y (float), speed ("fast")
- "dual_arm_pick": robot ("FR3_1+FR3_2"), target ("DeformableClothTowel", "DeformableGarmentShirt", "LongBar", "HeavyEnginePart"), offset_1, offset_2, tension_offset (0.035 for deformable cloth/garment, within [0.0, 0.06]), speed ("fast")
- "dual_arm_circle": robot ("FR3_1+FR3_2"), plane ("XY", "YZ", "XZ"), radius (0.08), cycles (1), speed ("fast")
- "dual_arm_place": robot ("FR3_1+FR3_2"), x (float), y (float), speed ("fast")
- "go_home": robot
"""
                workflow_schema = genai_types.Schema(
                    type="OBJECT",
                    properties={
                        "reasoning": genai_types.Schema(type="STRING"),
                        "nodes": genai_types.Schema(
                            type="ARRAY",
                            items=genai_types.Schema(
                                type="OBJECT",
                                properties={
                                    "id": genai_types.Schema(type="STRING"),
                                    "action": genai_types.Schema(type="STRING"),
                                    "robot": genai_types.Schema(type="STRING"),
                                    "target": genai_types.Schema(type="STRING"),
                                    "x": genai_types.Schema(type="NUMBER"),
                                    "y": genai_types.Schema(type="NUMBER"),
                                    "offset_1": genai_types.Schema(type="NUMBER"),
                                    "offset_2": genai_types.Schema(type="NUMBER"),
                                    "tension_offset": genai_types.Schema(type="NUMBER"),
                                    "speed": genai_types.Schema(type="STRING"),
                                    "plane": genai_types.Schema(type="STRING"),
                                    "radius": genai_types.Schema(type="NUMBER"),
                                    "cycles": genai_types.Schema(type="INTEGER"),
                                },
                                required=["id", "action", "robot"],
                            ),
                        ),
                        "edges": genai_types.Schema(
                            type="ARRAY",
                            items=genai_types.Schema(
                                type="OBJECT",
                                properties={
                                    "source": genai_types.Schema(type="STRING"),
                                    "target": genai_types.Schema(type="STRING"),
                                },
                                required=["source", "target"],
                            ),
                        ),
                    },
                    required=["reasoning", "nodes", "edges"],
                )
                active_model = self.model_name
                thinking_level = "high" if "neon" in str(active_model).lower() else "low"
                if self.decision_client.available and not self.model_override:
                    complexity = self.decision_client.classify_workflow_complexity(effective_prompt, mode=mode)
                    if complexity and complexity.get("use_neon"):
                        active_model = self.escalation_model
                        thinking_level = "high"
                    else:
                        active_model = self.model_name
                        thinking_level = "low"

                wf_cfg_kwargs = dict(
                    system_instruction=system_prompt,
                    temperature=0.1,
                    response_mime_type="application/json",
                    response_schema=workflow_schema,
                )
                thinking_cfg = gemini_config.build_thinking_config(
                    genai_types, active_model, thinking_level
                )
                if thinking_cfg is not None:
                    wf_cfg_kwargs["thinking_config"] = thinking_cfg
                response = self.client.models.generate_content(
                    model=active_model,
                    contents=f"User Directive: \"{effective_prompt}\" (Operating Mode {mode})\nGenerate optimal parallel multi-arm DAG workflow.",
                    config=genai_types.GenerateContentConfig(**wf_cfg_kwargs),
                )
                raw_text = (response.text or "").strip()
                raw_text = re.sub(r"^```(?:json)?\s*", "", raw_text)
                raw_text = re.sub(r"\s*```$", "", raw_text)
                graph = json.loads(raw_text)
                if isinstance(graph, dict) and graph.get("nodes"):
                    graph["nodes"] = _auto_layout_dag(graph["nodes"], graph.get("edges", []), mode=mode)
                    graph["model"] = active_model
                    if mode in (3, 6):
                        passed_mode3, graph = _validate_and_schedule_mode3_dag(graph)
                        if passed_mode3:
                            return graph
                    else:
                        return graph
            except Exception as e:
                print(f"[WORKFLOW_GEN] Gemini-4-Hydrogen generation fallback: {e}", file=sys.stderr)

        fallback = self._deterministic_fallback(effective_prompt, mode)
        fallback["nodes"] = _auto_layout_dag(fallback.get("nodes", []), fallback.get("edges", []), mode=mode)
        if mode in (3, 6):
            _, fallback = _validate_and_schedule_mode3_dag(fallback)
        fallback["model"] = f"{self.model_name} (fallback)"
        return fallback

    def _deterministic_fallback(self, prompt: str, mode: int = 1) -> Dict[str, Any]:
        """Fast offline rule-based fallback generating parallel or serial DAGs."""
        lower = (prompt or "").lower()

        has_unfold = any(w in lower for w in ["펼치", "펼쳐", "unfold", "spread"])
        has_fold = bool(re.search(r"\bfold(?:ing|s|ed)?\b", lower) or any(w in lower for w in ["접기", "접어"])) or (
            not has_unfold and any(w in lower for w in ["세탁물", "수건", "타월", "옷"])
        )
        has_handover = any(w in lower for w in ["건네", "handover", "relay"]) or (
            not has_unfold and not has_fold and "스펀지" in lower
        )
        is_full_mode3_tamp = "tamp" in lower or sum([has_fold, has_unfold, has_handover]) >= 2

        if not is_full_mode3_tamp:
            if has_fold:
                return {
                    "reasoning": "Deformable Clothes & Garment Folding: FR3_1 folds ClothCornerLeft across the towel center onto (+0.08, -0.24), then FR3_1 and FR3_2 simultaneously fold ShirtSleeveLeft and ShirtSleeveRight inward to (-0.05, 0.18) and (+0.05, 0.18).",
                    "nodes": [
                        {"id": "1", "action": "pick", "robot": "FR3_1", "target": "ClothCornerLeft", "x": -0.18, "y": -0.24, "z": 0.226, "speed": "fast", "x_pos": 100, "y_pos": 40},
                        {"id": "2", "action": "place", "robot": "FR3_1", "target": "ClothCornerLeft", "x": 0.08, "y": -0.24, "z": 0.232, "speed": "fast", "x_pos": 100, "y_pos": 210},
                        {"id": "3", "action": "pick", "robot": "FR3_1", "target": "ShirtSleeveLeft", "x": -0.20, "y": 0.18, "z": 0.226, "speed": "fast", "x_pos": 100, "y_pos": 380},
                        {"id": "4", "action": "pick", "robot": "FR3_2", "target": "ShirtSleeveRight", "x": 0.20, "y": 0.18, "z": 0.226, "speed": "fast", "x_pos": 440, "y_pos": 380},
                        {"id": "5", "action": "place", "robot": "FR3_1", "target": "ShirtSleeveLeft", "x": -0.05, "y": 0.18, "z": 0.232, "speed": "fast", "x_pos": 100, "y_pos": 550},
                        {"id": "6", "action": "place", "robot": "FR3_2", "target": "ShirtSleeveRight", "x": 0.05, "y": 0.18, "z": 0.232, "speed": "fast", "x_pos": 440, "y_pos": 550},
                    ],
                    "edges": [
                        {"source": "1", "target": "2"},
                        {"source": "2", "target": "3"},
                        {"source": "3", "target": "5"},
                        {"source": "4", "target": "6"},
                    ],
                }

            if has_unfold:
                return {
                    "reasoning": "Two-Robot Collaborative Cloth & Garment Unfolding: FR3_1 and FR3_2 grasp DeformableClothTowel and DeformableGarmentShirt with outward tension_offset (+3.5cm) to stretch and flatten wrinkles.",
                    "nodes": [
                        {"id": "1", "action": "dual_arm_pick", "robot": "FR3_1+FR3_2", "target": "DeformableClothTowel", "offset_1": -0.18, "offset_2": 0.18, "tension_offset": 0.035, "x": 0.0, "y": -0.24, "z": 0.226, "speed": "fast", "x_pos": 270, "y_pos": 40},
                        {"id": "2", "action": "dual_arm_place", "robot": "FR3_1+FR3_2", "target": "DeformableClothTowel", "offset_1": -0.18, "offset_2": 0.18, "tension_offset": 0.035, "x": 0.0, "y": -0.24, "z": 0.232, "speed": "fast", "x_pos": 270, "y_pos": 210},
                        {"id": "3", "action": "dual_arm_pick", "robot": "FR3_1+FR3_2", "target": "DeformableGarmentShirt", "offset_1": -0.20, "offset_2": 0.20, "tension_offset": 0.035, "x": 0.0, "y": 0.18, "z": 0.226, "speed": "fast", "x_pos": 270, "y_pos": 380},
                        {"id": "4", "action": "dual_arm_place", "robot": "FR3_1+FR3_2", "target": "DeformableGarmentShirt", "offset_1": -0.20, "offset_2": 0.20, "tension_offset": 0.035, "x": 0.0, "y": 0.18, "z": 0.232, "speed": "fast", "x_pos": 270, "y_pos": 550},
                    ],
                    "edges": [
                        {"source": "1", "target": "2"},
                        {"source": "2", "target": "3"},
                        {"source": "3", "target": "4"},
                    ],
                }

            if has_handover:
                return {
                    "reasoning": "Two-Robot Soft-Laundry Deformable Handover: FR3_1 picks SoftSpongeLeft at (-0.36, -0.20) and hands it over at central zone (0.0, -0.04); FR3_2 picks SoftSpongeLeft from (0.0, -0.04) and places it at (+0.32, +0.06).",
                    "nodes": [
                        {"id": "1", "action": "pick", "robot": "FR3_1", "target": "SoftSpongeLeft", "x": -0.36, "y": -0.20, "z": 0.226, "speed": "fast", "x_pos": 100, "y_pos": 40},
                        {"id": "2", "action": "place", "robot": "FR3_1", "target": "SoftSpongeLeft", "x": 0.0, "y": -0.04, "z": 0.232, "speed": "fast", "x_pos": 100, "y_pos": 210},
                        {"id": "3", "action": "pick", "robot": "FR3_2", "target": "SoftSpongeLeft", "x": 0.0, "y": -0.04, "z": 0.232, "speed": "fast", "x_pos": 440, "y_pos": 380},
                        {"id": "4", "action": "place", "robot": "FR3_2", "target": "SoftSpongeLeft", "x": 0.32, "y": 0.06, "z": 0.232, "speed": "fast", "x_pos": 440, "y_pos": 550},
                    ],
                    "edges": [
                        {"source": "1", "target": "2"},
                        {"source": "2", "target": "3"},
                        {"source": "3", "target": "4"},
                    ],
                }

        if mode in (3, 6) or is_full_mode3_tamp or any(
            w in lower for w in ["deformable", "towel", "sponge", "pouch", "shirt", "sleeve", "mode 3", "mode 6"]
        ):
            return _build_mode3_deformable_tamp_dag()

        if any(w in lower for w in ["conveyor", "stream", "item", "follow"]):
            return {
                "reasoning": "Parallel dual-arm conveyor stream intercept: FR3_1 (left) and FR3_2 (right) track and pick moving items at 50Hz in parallel, then place them onto the workbench.",
                "nodes": [
                    {"id": "1", "action": "pick", "robot": "FR3_1", "target": "ConvItem0", "speed": "fast", "x_pos": 100, "y_pos": 50},
                    {"id": "2", "action": "pick", "robot": "FR3_2", "target": "ConvItem3", "speed": "fast", "x_pos": 450, "y_pos": 50},
                    {"id": "3", "action": "place", "robot": "FR3_1", "x": -0.45, "y": -0.25, "speed": "fast", "x_pos": 100, "y_pos": 230},
                    {"id": "4", "action": "place", "robot": "FR3_2", "x": 0.45, "y": -0.25, "speed": "fast", "x_pos": 450, "y_pos": 230},
                ],
                "edges": [
                    {"source": "1", "target": "3"},
                    {"source": "2", "target": "4"},
                ],
            }

        if any(w in lower for w in ["circle", "wave", "longbar", "bar", "mode 2", "mode 5"]):
            return {
                "reasoning": "Coordinated bimanual sequence: dual pick LongBar, perform synchronized circle wave, and place on buffer.",
                "nodes": [
                    {"id": "1", "action": "dual_arm_pick", "robot": "FR3_1+FR3_2", "target": "LongBar", "speed": "fast", "x_pos": 280, "y_pos": 50},
                    {"id": "2", "action": "dual_arm_circle", "robot": "FR3_1+FR3_2", "plane": "XY", "radius": 0.08, "cycles": 1, "speed": "fast", "x_pos": 280, "y_pos": 210},
                    {"id": "3", "action": "dual_arm_place", "robot": "FR3_1+FR3_2", "x": 0.0, "y": 0.0, "speed": "fast", "x_pos": 280, "y_pos": 370},
                ],
                "edges": [
                    {"source": "1", "target": "2"},
                    {"source": "2", "target": "3"},
                ],
            }

        return {
            "reasoning": "Parallel Multi-Arm Tower: FR3_1, FR3_2, and FR3_3 pick simultaneously in parallel, then sequentially place on the center table.",
            "nodes": [
                {"id": "1", "action": "pick", "robot": "FR3_1", "target": "Block1", "speed": "fast", "x_pos": 80, "y_pos": 50},
                {"id": "2", "action": "pick", "robot": "FR3_2", "target": "Block4", "speed": "fast", "x_pos": 340, "y_pos": 50},
                {"id": "3", "action": "pick", "robot": "FR3_3", "target": "Block7", "speed": "fast", "x_pos": 600, "y_pos": 50},
                {"id": "4", "action": "place", "robot": "FR3_1", "x": 0.0, "y": 0.0, "speed": "fast", "x_pos": 80, "y_pos": 220},
                {"id": "5", "action": "place", "robot": "FR3_2", "x": 0.0, "y": 0.0, "speed": "fast", "x_pos": 340, "y_pos": 390},
                {"id": "6", "action": "place", "robot": "FR3_3", "x": 0.0, "y": 0.0, "speed": "fast", "x_pos": 600, "y_pos": 560},
            ],
            "edges": [
                {"source": "1", "target": "4"},
                {"source": "2", "target": "5"},
                {"source": "3", "target": "6"},
                {"source": "4", "target": "5"},
                {"source": "5", "target": "6"},
            ],
        }


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--prompt", type=str, default="", help="User directive")
    parser.add_argument("--mode", type=int, default=1, help="Operating mode")
    parser.add_argument("--offline", action="store_true", help="Use deterministic fallback without API call")
    args = parser.parse_args()

    engine = WorkflowGeneratorEngine(offline=args.offline)
    result = engine.generate_workflow(args.prompt, args.mode)
    print(json.dumps(result, indent=2))

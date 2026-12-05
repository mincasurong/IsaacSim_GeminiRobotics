#!/usr/bin/env python3
"""Unit tests for Gemini 4 + Decisions API integration, pricing, and workflow routing."""

import importlib
import json
import os
import sys
import types
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

pkg_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if pkg_root not in sys.path:
    sys.path.insert(0, pkg_root)

from isaac_ros2_control import gemini_config
from isaac_ros2_control import gemini_decisions
from isaac_ros2_control import model_comparator
from isaac_ros2_control import workflow_generator

try:
    from google.genai import types as genai_types
except ImportError:
    genai_types = None


def _make_fake_sdk_client(answers: dict, total_input_tokens: int = 1200):
    client = MagicMock()
    client.decisions.create.return_value = {
        "answers": answers,
        "usage": {"total_input_tokens": total_input_tokens},
    }
    return client


class TestGeminiConfig(unittest.TestCase):
    def test_model_defaults_without_env_overrides(self):
        missing_env = Path("/nonexistent_dir_for_test/.env")
        clean_env = {
            k: v
            for k, v in os.environ.items()
            if k
            not in (
                "ROBOTICS_MODEL",
                "PLANNER_MODEL",
                "ESCALATION_MODEL",
                "EMBODIED_MODEL",
                "MONITORING_MODEL",
                "DECISION_MODEL",
            )
        }
        with patch.dict(os.environ, clean_env, clear=True):
            self.assertEqual(gemini_config.get_model_name(missing_env), "gemini-4-hydrogen")
            self.assertEqual(gemini_config.get_planner_model(missing_env), "gemini-3.8-flash")
            self.assertEqual(gemini_config.get_escalation_model(missing_env), "gemini-4-neon")
            self.assertEqual(gemini_config.get_embodied_model(missing_env), "gemini-robotics-er-2-preview")
            self.assertEqual(gemini_config.get_monitoring_model(missing_env), "gemini-3.8-flash")
            self.assertEqual(gemini_config.get_decision_model(missing_env), "gemini-decision-1")

    def test_build_thinking_config(self):
        if genai_types is None:
            self.skipTest("google.genai.types not installed")

        self.assertIsNone(gemini_config.build_thinking_config(genai_types, "gemini-4-hydrogen", None))
        self.assertIsNone(gemini_config.build_thinking_config(genai_types, "gemini-4-hydrogen", "none"))
        self.assertIsNone(gemini_config.build_thinking_config(genai_types, "gemini-decision-1", "high"))
        self.assertIsNone(gemini_config.build_thinking_config(genai_types, "gemini-3.5-flash-lite", "low"))

        h_cfg = gemini_config.build_thinking_config(genai_types, "gemini-4-hydrogen", "low")
        self.assertIsNotNone(h_cfg)
        self.assertEqual(h_cfg.thinking_level, genai_types.ThinkingLevel.LOW)

        n_cfg = gemini_config.build_thinking_config(genai_types, "gemini-4-neon", "high")
        self.assertIsNotNone(n_cfg)
        self.assertEqual(n_cfg.thinking_level, genai_types.ThinkingLevel.HIGH)

        er2_cfg = gemini_config.build_thinking_config(genai_types, "gemini-robotics-er-2-preview", "medium")
        self.assertIsNotNone(er2_cfg)
        self.assertEqual(er2_cfg.thinking_budget, 512)
        self.assertIsNone(getattr(er2_cfg, "thinking_level", None))


class TestGeminiDecisionClient(unittest.TestCase):
    def test_verify_assembly_frame_pass_no_escalation(self):
        client = _make_fake_sdk_client(
            {
                "assembly_stable": {"noul": 0.96, "confidence": 0.93},
                "visual_state": {"choice": "nominal", "confidence": 0.91},
                "quality_rubric": {"score": 3.5},
            },
            total_input_tokens=1500,
        )
        dc = gemini_decisions.GeminiDecisionClient(client=client)
        res = dc.verify_assembly_frame(b"fake-png-bytes", context_text="Mode 1")

        self.assertIsNotNone(res)
        self.assertFalse(res["escalate"])
        self.assertTrue(res["success"])
        self.assertEqual(res["visual_state"], "nominal")
        self.assertEqual(res["quality_score"], 4.5)
        self.assertEqual(res["usage"]["output_tokens"], 0)
        self.assertEqual(res["usage"]["input_tokens"], 1500)
        self.assertAlmostEqual(res["usage"]["cost_usd"], 0.00015, places=6)

    def test_verify_assembly_frame_low_confidence_escalates(self):
        client = _make_fake_sdk_client(
            {
                "assembly_stable": {"noul": 0.88, "confidence": 0.72},
                "visual_state": {"choice": "nominal", "confidence": 0.82},
                "quality_rubric": {"score": 3.0},
            }
        )
        dc = gemini_decisions.GeminiDecisionClient(client=client)
        res = dc.verify_assembly_frame(b"fake-png-bytes")

        self.assertIsNotNone(res)
        self.assertTrue(res["escalate"])
        self.assertFalse(res["success"])
        self.assertFalse(res["confident_fail"])

    def test_verify_assembly_frame_collapsed_escalates_with_confident_fail(self):
        client = _make_fake_sdk_client(
            {
                "assembly_stable": {"noul": 0.12, "confidence": 0.90},
                "visual_state": {"choice": "dropped_or_collapsed", "confidence": 0.89},
                "quality_rubric": {"score": 0.0},
            }
        )
        dc = gemini_decisions.GeminiDecisionClient(client=client)
        res = dc.verify_assembly_frame(b"fake-png-bytes")

        self.assertIsNotNone(res)
        self.assertTrue(res["escalate"])
        self.assertTrue(res["confident_fail"])
        self.assertFalse(res["success"])

    def test_triage_monitoring_logs_healthy_skips_generative(self):
        client = _make_fake_sdk_client(
            {
                "needs_attention": {"noul": 0.08, "confidence": 0.92},
                "health_status": {"choice": "HEALTHY", "confidence": 0.90},
                "health_band": {"score": 4.0},
            }
        )
        dc = gemini_decisions.GeminiDecisionClient(client=client)
        res = dc.triage_monitoring_logs("[INFO] ctrl: steady 50Hz", "PickSR=100%")

        self.assertIsNotNone(res)
        self.assertFalse(res["escalate_to_generative"])
        self.assertFalse(res["use_neon"])
        self.assertEqual(res["status"], "HEALTHY")
        self.assertEqual(res["health_score"], 100)

    def test_triage_monitoring_logs_degraded_escalates_without_neon(self):
        client = _make_fake_sdk_client(
            {
                "needs_attention": {"noul": 0.62, "confidence": 0.88},
                "health_status": {"choice": "DEGRADED", "confidence": 0.85},
                "health_band": {"score": 2.0},
            }
        )
        dc = gemini_decisions.GeminiDecisionClient(client=client)
        res = dc.triage_monitoring_logs("[WARN] retry pick", "PickSR=75%")

        self.assertIsNotNone(res)
        self.assertTrue(res["escalate_to_generative"])
        self.assertFalse(res["use_neon"])
        self.assertEqual(res["status"], "DEGRADED")
        self.assertEqual(res["health_score"], 50)

    def test_triage_monitoring_logs_critical_escalates_to_neon(self):
        client = _make_fake_sdk_client(
            {
                "needs_attention": {"noul": 0.95, "confidence": 0.94},
                "health_status": {"choice": "CRITICAL", "confidence": 0.91},
                "health_band": {"score": 0.0},
            }
        )
        dc = gemini_decisions.GeminiDecisionClient(client=client)
        res = dc.triage_monitoring_logs("[ERROR] TF_OLD_DATA & IK divergence", "PickSR=10%")

        self.assertIsNotNone(res)
        self.assertTrue(res["escalate_to_generative"])
        self.assertTrue(res["use_neon"])
        self.assertEqual(res["status"], "CRITICAL")
        self.assertEqual(res["health_score"], 0)

    def test_classify_workflow_complexity(self):
        canonical_client = _make_fake_sdk_client(
            {"complexity": {"choice": "canonical_template", "confidence": 0.91}}
        )
        dc = gemini_decisions.GeminiDecisionClient(client=canonical_client)
        res_canon = dc.classify_workflow_complexity("Build 9-layer tower", mode=1)
        self.assertFalse(res_canon["use_neon"])
        self.assertEqual(res_canon["complexity"], "canonical_template")

        complex_client = _make_fake_sdk_client(
            {"complexity": {"choice": "complex_bimanual_deformable", "confidence": 0.84}}
        )
        dc2 = gemini_decisions.GeminiDecisionClient(client=complex_client)
        res_complex = dc2.classify_workflow_complexity("Unfold towel and fold shirt sleeves", mode=3)
        self.assertTrue(res_complex["use_neon"])
        self.assertEqual(res_complex["complexity"], "complex_bimanual_deformable")

    def test_classify_video_phase_and_rest_fallback(self):
        payload = json.dumps(
            {
                "answers": {
                    "event_phase": {"choice": "idle_no_action", "confidence": 0.88},
                },
                "usage": {"total_input_tokens": 500},
            }
        ).encode("utf-8")
        fake_resp = MagicMock()
        fake_resp.read.return_value = payload
        fake_resp.__enter__.return_value = fake_resp
        fake_resp.__exit__.return_value = False

        dc = gemini_decisions.GeminiDecisionClient(api_key="test-key", client=None)
        with patch("urllib.request.urlopen", return_value=fake_resp):
            res_idle = dc.classify_video_phase(b"png-bytes", metadata_text="t=1.0s")
        self.assertIsNotNone(res_idle)
        self.assertFalse(res_idle["keep"])
        self.assertEqual(res_idle["phase"], "idle_no_action")
        self.assertEqual(res_idle["usage"]["transport"], "rest")

        active_client = _make_fake_sdk_client(
            {"event_phase": {"choice": "grasp_start", "confidence": 0.90}}
        )
        dc2 = gemini_decisions.GeminiDecisionClient(client=active_client)
        res_grasp = dc2.classify_video_phase("gripper closing on Block1")
        self.assertTrue(res_grasp["keep"])
        self.assertEqual(res_grasp["phase"], "grasp_start")


class TestModelComparatorAndWorkflowGenerator(unittest.TestCase):
    def test_model_pricing_per_1m(self):
        pricing = model_comparator.MODEL_PRICING_PER_1M
        self.assertEqual(pricing["gemini-decision-1"], {"input": 0.10, "cached": 0.10, "output": 0.00})
        self.assertEqual(pricing["gemini-3.8-flash"], {"input": 0.50, "cached": 0.05, "output": 3.00})
        self.assertEqual(pricing["gemini-4-hydrogen"], {"input": 1.50, "cached": 0.15, "output": 7.50})
        self.assertEqual(pricing["gemini-4-neon"], {"input": 3.00, "cached": 0.30, "output": 15.00})
        self.assertEqual(pricing["gemini-robotics-er-2-preview"], {"input": 1.25, "cached": 0.125, "output": 10.00})

        self.assertAlmostEqual(
            model_comparator.compute_call_cost_usd("gemini-decision-1", 1_000_000, 500, 0, 0),
            0.10,
            places=6,
        )

    def test_ab_comparison_offline_projection_models(self):
        with patch.object(gemini_config, "get_api_key", return_value=""):
            res = model_comparator.run_ab_comparison("Build a 9-layer tower", mode=1, max_steps_estimate=3)
        rows = {r["id"]: r for r in res["comparison_rows"]}
        self.assertEqual(
            set(rows.keys()),
            {"gemini-robotics-er-2-preview", "gemini-4-hydrogen", "hydrogen_optimized", "gemini-4-neon"},
        )
        opt = rows["hydrogen_optimized"]
        self.assertEqual(opt["brain_model"], "gemini-4-hydrogen")
        self.assertEqual(opt["exec_model"], "gemini-3.8-flash")
        fp_opt = opt["full_task_projection"]
        self.assertEqual(fp_opt["hydrogen_calls"], 1)
        self.assertEqual(fp_opt["neon_calls"], 0)
        self.assertEqual(fp_opt["flash_calls"], fp_opt["flash_lite_calls"])
        self.assertGreater(fp_opt["flash_calls"], 0)
        self.assertEqual(rows["gemini-4-neon"]["full_task_projection"]["neon_calls"], 6)
        self.assertEqual(rows["gemini-robotics-er-2-preview"]["full_task_projection"]["er2_calls"], 6)

    def test_workflow_generator_offline_fallback(self):
        engine = workflow_generator.WorkflowGeneratorEngine(offline=True)
        self.assertFalse(engine.decision_client.available)
        self.assertEqual(engine.escalation_model, gemini_config.get_escalation_model())

        for mode in (1, 2, 3):
            dag = engine.generate_workflow("", mode=mode)
            self.assertIn("nodes", dag)
            self.assertIn("edges", dag)
            self.assertGreater(len(dag["nodes"]), 0)
            self.assertIn("(fallback)", dag["model"])

    def test_workflow_generator_decision_routing_to_neon(self):
        engine = workflow_generator.WorkflowGeneratorEngine(offline=True)
        mock_dag = {
            "reasoning": "Complex bimanual deformable plan",
            "nodes": [{"id": "1", "action": "dual_arm_pick", "robot": "FR3_1+FR3_2", "target": "DeformableClothTowel"}],
            "edges": [],
        }
        fake_resp = SimpleNamespace(text=json.dumps(mock_dag))
        fake_client = MagicMock()
        fake_client.models.generate_content.return_value = fake_resp

        engine.client = fake_client
        engine.decision_client = MagicMock()
        engine.decision_client.available = True
        engine.decision_client.classify_workflow_complexity.return_value = {
            "complexity": "complex_bimanual_deformable",
            "confidence": 0.91,
            "use_neon": True,
        }

        dag = engine.generate_workflow("Fold deformable towel and garment shirt", mode=3)
        self.assertEqual(dag["model"], engine.escalation_model)
        called_kwargs = fake_client.models.generate_content.call_args.kwargs
        self.assertEqual(called_kwargs["model"], engine.escalation_model)


def _ensure_ros_stubs():
    """Provide minimal ROS 2 module stubs only when rclpy is unavailable (e.g. Windows pytest)."""
    try:
        import rclpy  # noqa: F401
        return {}
    except ImportError:
        pass

    class _FakeNode:
        def __init__(self, *args, **kwargs):
            pass

        def get_logger(self):
            return MagicMock()

        def declare_parameter(self, *args, **kwargs):
            return None

        def get_parameter(self, *args, **kwargs):
            val = SimpleNamespace(double_value=25.0, integer_value=200, string_value="")
            return SimpleNamespace(get_parameter_value=lambda: val)

        def create_subscription(self, *args, **kwargs):
            return MagicMock()

        def create_publisher(self, *args, **kwargs):
            return MagicMock()

        def create_service(self, *args, **kwargs):
            return MagicMock()

        def create_timer(self, *args, **kwargs):
            return MagicMock()

    rclpy_mod = types.ModuleType("rclpy")
    rclpy_mod.ok = lambda: False
    rclpy_mod.time = SimpleNamespace(Time=lambda: None)
    rclpy_node_mod = types.ModuleType("rclpy.node")
    rclpy_node_mod.Node = _FakeNode
    rclpy_dur_mod = types.ModuleType("rclpy.duration")
    rclpy_dur_mod.Duration = lambda **kw: None
    rclpy_cb_mod = types.ModuleType("rclpy.callback_groups")
    rclpy_cb_mod.ReentrantCallbackGroup = MagicMock

    rcl_iface_mod = types.ModuleType("rcl_interfaces")
    rcl_iface_msg_mod = types.ModuleType("rcl_interfaces.msg")
    rcl_iface_msg_mod.Log = MagicMock

    std_msgs_mod = types.ModuleType("std_msgs")
    std_msgs_msg_mod = types.ModuleType("std_msgs.msg")
    std_msgs_msg_mod.String = lambda: SimpleNamespace(data="")
    std_msgs_msg_mod.Empty = lambda: SimpleNamespace()

    std_srvs_mod = types.ModuleType("std_srvs")
    std_srvs_srv_mod = types.ModuleType("std_srvs.srv")
    std_srvs_srv_mod.Trigger = MagicMock

    sensor_msgs_mod = types.ModuleType("sensor_msgs")
    sensor_msgs_msg_mod = types.ModuleType("sensor_msgs.msg")
    sensor_msgs_msg_mod.Image = MagicMock
    sensor_msgs_msg_mod.CameraInfo = MagicMock

    tf2_mod = types.ModuleType("tf2_ros")
    tf2_mod.Buffer = MagicMock
    tf2_mod.TransformListener = MagicMock

    return {
        "rclpy": rclpy_mod,
        "rclpy.node": rclpy_node_mod,
        "rclpy.duration": rclpy_dur_mod,
        "rclpy.callback_groups": rclpy_cb_mod,
        "rcl_interfaces": rcl_iface_mod,
        "rcl_interfaces.msg": rcl_iface_msg_mod,
        "std_msgs": std_msgs_mod,
        "std_msgs.msg": std_msgs_msg_mod,
        "std_srvs": std_srvs_mod,
        "std_srvs.srv": std_srvs_srv_mod,
        "sensor_msgs": sensor_msgs_mod,
        "sensor_msgs.msg": sensor_msgs_msg_mod,
        "tf2_ros": tf2_mod,
    }


class TestMonitoringAndRoboticsNodeLogic(unittest.TestCase):
    def test_monitoring_agent_cache_triage_and_neon_escalation(self):
        stubs = _ensure_ros_stubs()
        with patch.dict(sys.modules, stubs):
            mon_mod = importlib.import_module("isaac_ros2_control.monitoring_agent_node")
            node = mon_mod.MonitoringAgentNode.__new__(mon_mod.MonitoringAgentNode)
            node.get_logger = lambda: MagicMock()
            node.model_name = "gemini-3.8-flash"
            node.escalation_model = "gemini-4-neon"
            node.decision_model = "gemini-decision-1"
            node.audit_file = None
            node.summary_pub = MagicMock()
            node.latest_metrics = {"tower_height": 3, "center_occupied_by": "FREE"}
            node.latest_summary = None
            node._last_audited_log_count = -1
            node.guardrail_denies = []
            node.action_history = []
            node.log_buffer = [{"level": "INFO", "node": "ctrl", "msg": "nominal 50Hz"}]
            node.stats = {
                "total_logs": 1,
                "errors": 0,
                "warnings": 0,
                "guardrail_denies": 0,
                "actions_dispatched": 1,
                "actions_succeeded": 1,
                "actions_failed": 0,
            }
            node.decision_client = MagicMock()
            node.decision_client.available = True
            node.decision_client.triage_monitoring_logs.return_value = {
                "escalate_to_generative": False,
                "use_neon": False,
                "status": "HEALTHY",
                "health_score": 100,
                "usage": {"input_tokens": 200, "output_tokens": 0},
            }
            node.ai_auditor = MagicMock()
            node.rule_auditor = mon_mod.RuleBasedHealthAuditor()

            res1 = node._run_diagnostic_audit(force_generative=False)
            self.assertEqual(res1["model"], "gemini-decision-1")
            self.assertEqual(res1["status"], "HEALTHY")
            node.ai_auditor.audit.assert_not_called()

            res_cached = node._run_diagnostic_audit(force_generative=False)
            self.assertIs(res_cached, res1)
            self.assertEqual(node.decision_client.triage_monitoring_logs.call_count, 1)

            node.stats["total_logs"] = 2
            node.stats["errors"] = 3
            node.log_buffer.append({"level": "ERROR", "node": "ctrl", "msg": "IK divergence"})
            node.decision_client.triage_monitoring_logs.return_value = {
                "escalate_to_generative": True,
                "use_neon": True,
                "status": "CRITICAL",
                "health_score": 15,
            }
            node.ai_auditor.audit.return_value = {
                "health_score": 20,
                "status": "CRITICAL",
                "executive_summary": "IK divergence detected.",
                "anomalies": [],
                "recommendations": [],
            }
            res2 = node._run_diagnostic_audit(force_generative=False)
            self.assertEqual(res2["model"], "gemini-4-neon")
            self.assertEqual(node.ai_auditor.audit.call_args.kwargs["model_override"], "gemini-4-neon")

            node.ai_auditor.audit.reset_mock()
            node._run_diagnostic_audit(force_generative=True)
            self.assertEqual(node.ai_auditor.audit.call_args.kwargs["model_override"], "gemini-3.8-flash")

    def test_verify_tower_decision_gate_and_escalation(self):
        stubs = _ensure_ros_stubs()
        with patch.dict(sys.modules, stubs):
            grn_mod = importlib.import_module("isaac_ros2_control.gemini_robotics_node")
            node = grn_mod.GeminiRoboticsNode.__new__(grn_mod.GeminiRoboticsNode)
            node.model_name = "gemini-4-hydrogen"
            node.escalation_model = "gemini-4-neon"
            node.decision_model = "gemini-decision-1"
            node.user_goal = "Build tower"
            node.workcell_mode = 1
            node.latest_rgb = "fake-img"
            node.action_results = {}
            node.action_pub = MagicMock()
            node.active_trial_stats = node._new_trial_accumulator(
                "hydrogen_optimized", "Stage 3", "gemini-4-hydrogen", "gemini-3.8-flash"
            )
            node._wait_for_action_complete = MagicMock(return_value={"success": True, "message": "settled"})
            node._call_gemini = MagicMock(return_value='{"success": true, "issues": ""}')
            node.decision_client = MagicMock()
            node.decision_client.available = True
            node.decision_client.verify_assembly_frame.return_value = {
                "escalate": False,
                "success": True,
                "assessment": "Verified stable via gemini-decision-1",
                "quality_score": 4.8,
                "usage": {"input_tokens": 900, "output_tokens": 0, "total_tokens": 900, "cost_usd": 0.00009, "latency_ms": 42.0},
            }

            with patch.object(grn_mod.gemini_utils, "encode_image_to_bytes", return_value=b"png"), patch("time.sleep"):
                res_pass = node._fn_verify_tower()
            self.assertTrue(res_pass["success"])
            self.assertEqual(res_pass["verified_by"], "gemini-decision-1")
            node._call_gemini.assert_not_called()
            self.assertEqual(node.active_trial_stats["decision_calls"], 1)

            node.workcell_mode = 3
            node.decision_client.verify_assembly_frame.return_value = {
                "escalate": True,
                "success": False,
                "assessment": "uncertain",
                "quality_score": 2.0,
                "usage": {"input_tokens": 900, "output_tokens": 0, "total_tokens": 900, "cost_usd": 0.00009, "latency_ms": 45.0},
            }
            with patch.object(grn_mod.gemini_utils, "encode_image_to_bytes", return_value=b"png"), patch("time.sleep"):
                node._fn_verify_tower()
            self.assertEqual(node._call_gemini.call_args.kwargs["model_override"], "gemini-4-neon")
            self.assertEqual(node._call_gemini.call_args.kwargs["thinking_level"], "low")


if __name__ == "__main__":
    unittest.main()

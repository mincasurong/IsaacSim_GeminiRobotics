"""Calibrated zero-output-token Gemini Decisions API (gemini-decision-1) client.

Uses google-genai >= 3.2 `client.decisions.create(..., api_version="v1beta")` when available,
and falls back to stdlib HTTPS POST against `https://generativelanguage.googleapis.com/v1beta/decisions`
so WSL2 ROS 2 environments work regardless of SDK version.
"""
from __future__ import annotations

import base64
import json
import time
import urllib.error
import urllib.request
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Union

DECISIONS_ENDPOINT = "https://generativelanguage.googleapis.com/v1beta/decisions"
DECISION_INPUT_PRICE_PER_1M = 0.10


@dataclass
class DecisionResult:
    answers: Dict[str, Dict[str, Any]]
    input_tokens: int
    cost_usd: float
    latency_ms: float
    transport: str

    def to_usage_dict(self, model_name: str = "gemini-decision-1") -> Dict[str, Any]:
        return {
            "model": model_name,
            "input_tokens": self.input_tokens,
            "cached_tokens": 0,
            "output_tokens": 0,
            "thinking_tokens": 0,
            "total_tokens": self.input_tokens,
            "cost_usd": self.cost_usd,
            "latency_ms": self.latency_ms,
            "transport": self.transport,
        }


def _normalize_sdk_response(resp: Any) -> Dict[str, Any]:
    if isinstance(resp, dict):
        return resp
    if hasattr(resp, "model_dump"):
        return resp.model_dump()
    return {}


class GeminiDecisionClient:
    """Thin calibrated decision gate over `gemini-decision-1`."""

    def __init__(
        self,
        api_key: str = "",
        model_name: str = "gemini-decision-1",
        client: Any = None,
        timeout_sec: float = 15.0,
    ):
        self.api_key = str(api_key or "").strip()
        self.model_name = str(model_name or "gemini-decision-1").strip()
        self.client = client
        self.timeout_sec = float(timeout_sec)

    @property
    def available(self) -> bool:
        return bool(self.api_key) or (self.client is not None and hasattr(self.client, "decisions"))

    def evaluate(
        self,
        input_blocks: Union[str, List[Dict[str, Any]]],
        questions: Dict[str, Dict[str, Any]],
    ) -> Optional[DecisionResult]:
        if not self.available or not questions:
            return None

        t0 = time.monotonic()
        raw_payload: Optional[Dict[str, Any]] = None
        transport = "none"

        if self.client is not None and hasattr(self.client, "decisions"):
            try:
                sdk_resp = self.client.decisions.create(
                    model=self.model_name,
                    api_version="v1beta",
                    input=input_blocks,
                    questions=questions,
                )
                raw_payload = _normalize_sdk_response(sdk_resp)
                transport = "sdk"
            except Exception:
                raw_payload = None

        if raw_payload is None and self.api_key:
            try:
                body = json.dumps({
                    "model": self.model_name,
                    "input": input_blocks,
                    "questions": questions,
                }).encode("utf-8")
                req = urllib.request.Request(
                    DECISIONS_ENDPOINT,
                    data=body,
                    headers={
                        "Content-Type": "application/json",
                        "x-goog-api-key": self.api_key,
                    },
                    method="POST",
                )
                with urllib.request.urlopen(req, timeout=self.timeout_sec) as resp:
                    raw_payload = json.loads(resp.read().decode("utf-8"))
                transport = "rest"
            except Exception:
                return None

        if not raw_payload or "answers" not in raw_payload:
            return None

        latency_ms = round((time.monotonic() - t0) * 1000.0, 2)
        usage = raw_payload.get("usage") or {}
        in_tokens = int(usage.get("total_input_tokens") or usage.get("total_tokens") or 0)
        cost_usd = round((in_tokens * DECISION_INPUT_PRICE_PER_1M) / 1_000_000.0, 6)
        return DecisionResult(
            answers=dict(raw_payload.get("answers") or {}),
            input_tokens=in_tokens,
            cost_usd=cost_usd,
            latency_ms=latency_ms,
            transport=transport,
        )

    def verify_assembly_frame(
        self,
        image_bytes: bytes,
        context_text: str = "",
        pass_confidence: float = 0.85,
        fail_confidence: float = 0.75,
    ) -> Optional[Dict[str, Any]]:
        if not image_bytes or not self.available:
            return None

        b64_img = base64.b64encode(image_bytes).decode("ascii")
        input_blocks: List[Dict[str, Any]] = [
            {"type": "image", "data": b64_img, "mime_type": "image/png"},
            {
                "type": "text",
                "text": context_text or "Overhead workcell camera view of the central manipulation table.",
            },
        ]
        questions = {
            "assembly_stable": {
                "type": "noul",
                "instructions": "Is the central table tower or folded garment physically stable with no fallen, collapsed, or off-table parts?",
                "criteria": {
                    "true_description": "Blocks or garments rest cleanly on the table/stack without tipping, dropping, or tangling.",
                    "false_description": "Visible collapse, dropped block, overhanging tilt, or tangled/off-table garment.",
                },
            },
            "visual_state": {
                "type": "choice",
                "instructions": "Classify the physical state of the assembly on the central table.",
                "criteria": {
                    "nominal": "Centered, aligned, and physically stable",
                    "minor_misalignment_or_wrinkle": "Stable but visibly off-center, slightly tilted, or wrinkled",
                    "dropped_or_collapsed": "Fallen, knocked over, or severely displaced",
                    "arm_obstruction": "Robot arm occludes the assembly making inspection uncertain",
                },
            },
            "quality_rubric": {
                "type": "score",
                "instructions": "Rate physical placement alignment or garment fold neatness from 0 (worst) to 4 (best).",
                "criteria": [
                    "Collapsed, dropped, or severely tangled",
                    "Major tilt, overhang, or incomplete fold",
                    "Functional but visibly misaligned or wrinkled",
                    "Clean alignment or fold within tolerance",
                    "Centered, flush, and structurally crisp",
                ],
            },
        }

        res = self.evaluate(input_blocks, questions)
        if res is None:
            return None

        stable_ans = res.answers.get("assembly_stable") or {}
        state_ans = res.answers.get("visual_state") or {}
        score_ans = res.answers.get("quality_rubric") or {}

        stable_prob = float(stable_ans.get("noul", 0.0))
        stable_conf = float(stable_ans.get("confidence", 0.0))
        visual_state = str(state_ans.get("choice", "arm_obstruction"))
        state_conf = float(state_ans.get("confidence", 0.0))
        quality_score = round(float(score_ans.get("score", 2.0)) + 1.0, 2)

        confident_pass = (
            stable_prob >= 0.5
            and stable_conf >= pass_confidence
            and visual_state == "nominal"
            and state_conf >= fail_confidence
        )
        confident_fail = (stable_prob < 0.5 and stable_conf >= fail_confidence) or (
            visual_state == "dropped_or_collapsed" and state_conf >= fail_confidence
        )
        escalate = not confident_pass

        issues = ""
        if not confident_pass:
            issues = (
                f"Decision gate flagged visual_state={visual_state} "
                f"(P(stable)={stable_prob:.2f}, conf={stable_conf:.2f}, quality={quality_score}/5)."
            )

        return {
            "escalate": escalate,
            "confident_fail": confident_fail,
            "success": confident_pass,
            "visual_state": visual_state,
            "stable_prob": round(stable_prob, 4),
            "confidence": round(stable_conf, 4),
            "quality_score": quality_score,
            "issues": issues,
            "assessment": (
                f"Verified stable via {self.model_name} "
                f"(state={visual_state}, conf={stable_conf:.2f}, quality={quality_score}/5)."
                if confident_pass
                else issues
            ),
            "usage": res.to_usage_dict(self.model_name),
        }

    def triage_monitoring_logs(
        self,
        log_text: str,
        telemetry_summary: str = "",
        escalate_confidence: float = 0.80,
        attention_prob_threshold: float = 0.35,
    ) -> Optional[Dict[str, Any]]:
        if not self.available or not (log_text or telemetry_summary):
            return None

        combined = f"{telemetry_summary}\n\nRecent ROS 2 Logs:\n{log_text}".strip()
        questions = {
            "needs_attention": {
                "type": "noul",
                "instructions": "Do these logs indicate recurring ghost grasps, TF_OLD_DATA desync, central mutex deadlock, IK divergence, or FastDDS disconnects requiring intervention?",
                "criteria": {
                    "true_description": "Active errors, repeated pick failures, guardrail bursts, timeouts, or DDS/TF faults.",
                    "false_description": "Normal nominal workcell execution with no recurring failures.",
                },
            },
            "health_status": {
                "type": "choice",
                "instructions": "Classify overall multi-robot workcell health.",
                "criteria": {
                    "HEALTHY": "Nominal operation with no material faults",
                    "DEGRADED": "Occasional retries, warnings, or minor throughput loss",
                    "ANOMALOUS": "Repeated guardrail denies, grasp failures, or timing stalls",
                    "CRITICAL": "Safety halt, controller crash, IK divergence, or TF/DDS loss",
                },
            },
            "health_band": {
                "type": "score",
                "instructions": "Score overall workcell reliability from 0 (critical) to 4 (optimal).",
                "criteria": [
                    "Critical failure or crash",
                    "Severe recurring anomalies",
                    "Degraded throughput or frequent warnings",
                    "Healthy with minor isolated notices",
                    "Optimal nominal operation",
                ],
            },
        }

        res = self.evaluate([{"type": "text", "text": combined}], questions)
        if res is None:
            return None

        attn_ans = res.answers.get("needs_attention") or {}
        status_ans = res.answers.get("health_status") or {}
        band_ans = res.answers.get("health_band") or {}

        attn_prob = float(attn_ans.get("noul", 0.5))
        attn_conf = float(attn_ans.get("confidence", 0.0))
        status = str(status_ans.get("choice", "DEGRADED"))
        status_conf = float(status_ans.get("confidence", 0.0))
        band_score = float(band_ans.get("score", 3.0))
        health_score = int(round(max(0.0, min(100.0, (band_score / 4.0) * 100.0))))

        escalate = (
            status != "HEALTHY"
            or attn_prob >= attention_prob_threshold
            or status_conf < escalate_confidence
            or attn_conf < escalate_confidence
        )
        return {
            "escalate_to_generative": escalate,
            "use_neon": status == "CRITICAL",
            "status": status,
            "health_score": health_score,
            "needs_attention_prob": round(attn_prob, 4),
            "confidence": round(min(attn_conf, status_conf), 4),
            "usage": res.to_usage_dict(self.model_name),
        }

    def classify_workflow_complexity(
        self,
        prompt: str,
        mode: int = 1,
        neon_confidence: float = 0.70,
    ) -> Optional[Dict[str, Any]]:
        if not self.available or not prompt:
            return None

        questions = {
            "complexity": {
                "type": "choice",
                "instructions": "Classify the spatial and multi-arm planning complexity of this robot workflow prompt.",
                "criteria": {
                    "canonical_template": "Standard single-workcell tower build, conveyor pick/place, or canonical fold sequence",
                    "custom_single_arm": "Custom coordinate placement or single-arm ordering without tight bimanual coupling",
                    "complex_bimanual_deformable": "Novel multi-stage bimanual handover, deformable tension folding, or multi-constraint recovery",
                },
            }
        }
        res = self.evaluate(
            [{"type": "text", "text": f"Operating Mode: {mode}\nUser Prompt: {prompt}"}],
            questions,
        )
        if res is None:
            return None

        ans = res.answers.get("complexity") or {}
        choice = str(ans.get("choice", "canonical_template"))
        conf = float(ans.get("confidence", 0.0))
        use_neon = choice == "complex_bimanual_deformable" and conf >= neon_confidence
        return {
            "complexity": choice,
            "confidence": round(conf, 4),
            "use_neon": use_neon,
            "usage": res.to_usage_dict(self.model_name),
        }

    def classify_video_phase(
        self,
        frame_or_text: Union[bytes, str],
        metadata_text: str = "",
        keep_confidence: float = 0.70,
    ) -> Optional[Dict[str, Any]]:
        if not self.available:
            return None

        input_blocks: List[Dict[str, Any]] = []
        if isinstance(frame_or_text, (bytes, bytearray)):
            input_blocks.append({
                "type": "image",
                "data": base64.b64encode(bytes(frame_or_text)).decode("ascii"),
                "mime_type": "image/png",
            })
            if metadata_text:
                input_blocks.append({"type": "text", "text": metadata_text})
        else:
            combined = f"{frame_or_text}\n{metadata_text}".strip()
            input_blocks.append({"type": "text", "text": combined})

        questions = {
            "event_phase": {
                "type": "choice",
                "instructions": "Classify the manipulation phase shown in this video frame or event snippet.",
                "criteria": {
                    "idle_no_action": "No manipulation, static pause, or redundant transition frame",
                    "grasp_start": "Hand or gripper initiating contact/grasp on an object or tool",
                    "transport_or_pour": "Carrying, chopping, pouring, or active bimanual transfer",
                    "place_or_fold": "Placing, stacking, inserting, or folding an object/garment",
                    "fault_or_drop": "Slip, drop, collision, or unexpected perturbation",
                },
            }
        }
        res = self.evaluate(input_blocks, questions)
        if res is None:
            return None

        ans = res.answers.get("event_phase") or {}
        phase = str(ans.get("choice", "transport_or_pour"))
        conf = float(ans.get("confidence", 0.0))
        keep = not (phase == "idle_no_action" and conf >= keep_confidence)
        return {
            "keep": keep,
            "phase": phase,
            "confidence": round(conf, 4),
            "usage": res.to_usage_dict(self.model_name),
        }

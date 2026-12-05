# Gemini 4 & Decisions API Optimization Audit (`IsaacSim_Gemini`)

**Scope:** `wsl_ws/src/isaac_ros2_control/`, `private/research/{src,ros2_nodes,stamp}/`, `gemini_web_gui/`, `fast_sim_web/`  
**Mode:** Read-only architecture audit (revised for the 4-model lineup: **`gemini-robotics-er-2-preview`**, **`gemini-3.8-flash`**, **`gemini-4-hydrogen`**, **`gemini-4-neon`**, plus **`gemini-decision-1`** — removing `gemini-3.5-flash-lite` and `gemini-4-argon` from the task planner)

---

## 1. Current Gemini Usage Inventory & Bottlenecks

### 1.1 SDK & Runtime Environment Drift
| Surface | Location | Current State | Impact / Blocker |
| :--- | :--- | :--- | :--- |
| Windows host Python | system env | `google-genai==3.3.0` | Native Decisions API (`>= 3.2`) ready. Live `models.list()` confirms `gemini-3.8-flash`, `gemini-4-hydrogen`, `gemini-4-neon`. |
| WSL2 ROS 2 Jazzy Python | `Ubuntu-24.04` | `google-genai==2.18.1` | Below `3.2`; lacks native Decisions SDK bindings. Upgrade via `pip install --break-system-packages -U "google-genai>=3.2"` or call `POST /v1beta/decisions` via stdlib `urllib`/`httpx`. |
| STAMP Docker lockfile | `private/research/stamp/env/wsl2_requirements.lock.txt:4` | `google-genai==1.2.0` | Severely outdated; lacks Gemini 4 `thinking_level` and Decisions API support. |
| Web GUIs | `gemini_web_gui/package.json`, `fast_sim_web/package.json` | No `@google/genai` | `gemini_web_gui/server.cjs:182,221,250` spawns a cold Python subprocess per HTTP request. `fast_sim_web` has zero LLM calls. |

### 1.2 Active Gemini API Call Sites
| File:Line | Symbol | Current Model & Config | Bottleneck / Defect |
| :--- | :--- | :--- | :--- |
| `wsl_ws/.../gemini_robotics_node.py:333` | `_call_gemini()` | `self.model_name` (`gemini-4-hydrogen`), `temperature=1.0`, legacy `thinking_budget` | Called by `_fn_verify_tower` (`:1564`, `thinking_budget=512`), `_describe_scene_cb` (`:456`, `thinking_budget=512`), and `_fn_detect_objects` (`:1364`, `thinking_budget=0`). Every 3 placements (`:1170`), `_fn_verify_tower` pays full VLM generation + 512 thinking tokens (~4–9 s) for a binary stability check. |
| `wsl_ws/.../gemini_robotics_node.py:800` | `_brainstorm_spatial_plan()` | `gemini-4-hydrogen` (`thinking_budget=256`, streaming) | Turn-0 strategy uses legacy `thinking_budget` instead of Gemini 4 `thinking_level`; does not escalate Mode 3 deformable/bimanual failures to `gemini-4-neon`. |
| `wsl_ws/.../gemini_robotics_node.py:983` | `_run_agentic_task()` | `gemini-3.5-flash-lite` (turns 1..N) -> `gemini-4-hydrogen` (`thinking_budget=256`) on reject/fail (`:1013,1073,1079`) | Uses `flash-lite` for tool execution and lacks a `gemini-4-neon` escalation tier for repeated verifier rejections or Tier-2 deadlocks. |
| `wsl_ws/.../monitoring_agent_node.py:92` | `GeminiHealthAuditor.audit()` | `gemini-3.5-flash-lite` + `thinking_budget=256` (`:98`) on a 25 s timer (`:229`) | **High waste & bug:** Fires a generative JSON call every 25 s (~144 calls/hr) even when logs are 100% healthy, and passes `thinking_budget=256` to `flash-lite`. |
| `wsl_ws/.../workflow_generator.py:391` | `WorkflowGeneratorEngine.generate_workflow()` | `gemini-4-hydrogen` (`thinking_budget=256`, `response_schema`) | Uses legacy `thinking_budget`; routes both simple Mode 1 prompts and complex Mode 3 deformable prompts to the same tier. |
| `wsl_ws/.../model_comparator.py:30-36,177` | `MODEL_PRICING_PER_1M`, `run_ab_comparison()` | Hardcoded pricing & 3-stage benchmark | **Stale billing telemetry:** `gemini-4-hydrogen` is priced at `$0.75/$3.75` instead of verified `$1.50/$7.50` (2x under-count). `gemini-4-neon`, `gemini-3.8-flash`, and `gemini-decision-1` are missing. |
| `private/research/ros2_nodes/feedback_evolution_engine.py:55,115` | `FeedbackEvolutionEngine.evaluate_feedback()` | `gemini-3.5-flash-lite` (`PLANNER_MODEL`), JSON output | Under-powered model for deep robotics root-cause engineering (`hover_height`, `damping_lambda`, skill invariants). Prompt at `:88` still cites legacy "Gemini Robotics ER2 VLA". |
| `private/research/stamp/stamp_planner/__init__.py:184,190` | `GeminiHydrogenPlanner._call_live_gemini_api()` | `gemini-4-hydrogen`, `response_schema=TaskDAG`, no `thinking_level` | Creates a new `genai.Client()` per call (`:184`). Uses the same model on attempt 1 and on post-gate write-back repair retries (`attempts > 1` in `stamp_feedback/__init__.py:97`). |
| `private/research/src/planner/model_router.py:44-45,72-104` | `HeterogeneousModelRouter.route_turn()` | 2-tier (`gemini-3.5-flash-lite` vs `gemini-4-hydrogen`) | Still defaults fast tier to `flash-lite`, has no `gemini-4-neon` escalation for Tier-2 collapse / repeated gate rejections, and uses hardcoded latency/token estimates (`:101-102`). |

---

## 2. Concrete `gemini-decision-1` Opportunities

`gemini-decision-1` (`POST https://generativelanguage.googleapis.com/v1beta/decisions`, `$0.10 / 1M` input tokens, `0` output tokens, single calibrated forward pass) delivers clear ROI wherever the system currently spends generative output + thinking tokens merely to produce a yes/no, categorical, or rubric judgment over camera frames or log windows.

### 2.1 Overhead Visual Stability & Fold-Quality Verification Gate (`gemini_robotics_node.py:1170,1545-1575`)
- **Current:** `_fn_verify_tower()` calls `gemini-4-hydrogen` (`thinking_budget=512`) every 3 placements to output `{"success", "issues", "assessment"}`.
- **Proposed `gemini-decision-1` pass** (overhead RGB image + 2-line task context):
  ```json
  {
    "model": "gemini-decision-1",
    "questions": [
      {
        "id": "assembly_stable",
        "type": "noul",
        "prompt": "Is the central table tower or folded garment physically stable with no fallen, collapsed, or off-table items?"
      },
      {
        "id": "visual_state",
        "type": "choice",
        "choices": ["nominal", "minor_misalignment_or_wrinkle", "dropped_or_collapsed", "arm_obstruction"],
        "prompt": "Classify the physical state of the target assembly in the overhead camera view."
      },
      {
        "id": "quality_rubric",
        "type": "score",
        "levels": [
          {"score": 1, "description": "Collapsed, dropped, or severely tangled"},
          {"score": 2, "description": "Major tilt/overhang or incomplete fold"},
          {"score": 3, "description": "Functional but visibly misaligned or wrinkled"},
          {"score": 4, "description": "Clean alignment / fold within tolerance"},
          {"score": 5, "description": "Centered, flush, and structurally crisp"}
        ]
      }
    ]
  }
  ```
- **Decision Policy & Thresholds:**
  - `assembly_stable == true` AND `confidence >= 0.85` AND `visual_state == "nominal"` -> return `{"success": True, "issues": "", "quality_score": score}` immediately (**0 output tokens**, ~10–15x cheaper, sub-second).
  - `assembly_stable == false` (`confidence >= 0.75`) OR `confidence < 0.85` (ambiguous/occluded frame) -> escalate to generative VLM (`gemini-4-hydrogen` at `thinking_level="low"`, or `gemini-4-neon` on Mode 3 fault) to diagnose `issues` and feed `[SYSTEM WARNING]` back into `_run_agentic_task`.

### 2.2 Event-Driven Monitoring Anomaly Triage (`monitoring_agent_node.py:92-105,356-396`)
- **Current:** Fires `gemini-3.5-flash-lite` + `thinking_budget=256` every 25 s unconditionally, even when `errors == 0` and `guardrail_denies == 0`.
- **Proposed 2-Stage Pipeline:**
  1. If zero new logs arrived since the previous tick -> skip API completely.
  2. Run a `gemini-decision-1` triage pass on the latest 25 `/rosout` lines + `stats` JSON:
     - `needs_attention` (`noul`): *"Do these logs indicate recurring ghost grasps, TF_OLD_DATA desync, central mutex deadlock, IK divergence, or FastDDS packet drops?"*
     - `health_status` (`choice`): `["HEALTHY", "DEGRADED", "ANOMALOUS", "CRITICAL"]`
     - `health_band` (`score`, levels `1..5` mapped to `20..100`)
  3. **Escalation Threshold:** Only invoke generative `GeminiHealthAuditor` (**`gemini-3.8-flash`** for `DEGRADED`/`ANOMALOUS`, **`gemini-4-neon`** for `CRITICAL` or explicit `/gemini/summarize_logs`) when `health_status != "HEALTHY"` OR `needs_attention_prob >= 0.35` OR `confidence < 0.80`.
- **Expected Gain:** ~80–90% fewer generative monitoring calls during normal runs while upgrading anomaly summaries from `flash-lite` to `gemini-3.8-flash` / `gemini-4-neon`.

### 2.3 Video Keyframe Segmentation & Workflow Complexity Routing (`stamp/video_ingestion.py:114+`, `workflow_generator.py:310`)
- **`stamp/video_ingestion.py` (`MultimodalVideoIngestor`):** Score sampled video frames with `gemini-decision-1` (`choice`: `["idle_no_action", "grasp_start", "transport_or_pour", "place_or_fold", "fault_or_drop"]`), retaining frames where `event_phase != "idle_no_action"` AND `confidence >= 0.70`. Cuts video input tokens sent to `stamp_planner` by 50–75%.
- **`workflow_generator.py:310`:** Optional `choice` classifier (`["canonical_template", "custom_single_arm", "complex_bimanual_deformable"]`, threshold `>= 0.80`) to route standard prompts to `gemini-4-hydrogen (low)` and complex Mode 3 deformable/bimanual prompts directly to `gemini-4-neon (high)`.

---

## 3. Concrete 4-Model Lineup (`Robotics ER2`, `3.8 Flash`, `Hydrogen`, `Neon`) + `gemini-decision-1`

Retire `gemini-3.5-flash-lite` and `gemini-4-argon` from the task planner and standardize all nodes on the 4 target generative models + `gemini-decision-1`:

| Role / Workload | Exact Target File:Line | Current Model | Target Model & Thinking | Rationale |
| :--- | :--- | :--- | :--- | :--- |
| Visual stability check, periodic log triage, video keyframe filter | `gemini_robotics_node.py:1564`, `monitoring_agent_node.py:92`, `stamp/video_ingestion.py:114` | `hydrogen` (`512`) / `flash-lite` (`256`) | **`gemini-decision-1`** (`$0.10/1M`, `0` out) | Single forward pass with calibrated confidence; eliminates output-token cost and 4–9 s waits on nominal checks. |
| Embodied spatial pointing & robotics VLA baseline / specialist track | `gemini_robotics_node.py:612,726,1364`, `model_comparator.py:132`, `gemini_web_gui/src/App.tsx:551` | `gemini-robotics-er-2-preview` (comparison mode) / `hydrogen` (`_fn_detect_objects`) | **`gemini-robotics-er-2-preview`** (`Robotics ER2`) | Purpose-built for embodied 2D `[y, x]` (0–1000) spatial pointing (`DETECT_BLOCKS_PROMPT`) and retained as the dedicated embodied VLA track & benchmark baseline. |
| Fast grounded step execution (Turns 1..N, 0 rejections) & non-critical log summaries | `gemini_robotics_node.py:131,941`, `monitoring_agent_node.py:92`, `model_router.py:45`, `gemini_config.py:54,60` | `gemini-3.5-flash-lite` | **`gemini-3.8-flash`** (fast, no heavy thinking) | Stronger multimodal/tool-calling reliability than `3.5-flash-lite` on multi-arm turn execution while staying fast and low-cost. |
| Primary Task & Motion Planner: Turn-0 strategy, Visual Flow DAG generation, first-pass `stamp_planner`, single-fault retry | `gemini_robotics_node.py:800,941`, `workflow_generator.py:391`, `stamp_planner/__init__.py:190` | `gemini-4-hydrogen` (`thinking_budget=256`) | **`gemini-4-hydrogen`** (`$1.50/$7.50`, `4.1s`, `thinking_level="low"`/`"medium"`) | Fast parallel multimodal/tool planning sweet spot; migrates off legacy `thinking_budget`. |
| Hard TAMP escalation (`attempts >= 2`, Tier-2 collapse, Mode 3 deformable deadlocks) & engineering root-cause feedback patches | `model_router.py:44-99`, `gemini_robotics_node.py:941,1013`, `stamp_planner/__init__.py:190`, `feedback_evolution_engine.py:55,115` | `gemini-4-hydrogen` / `gemini-3.5-flash-lite` | **`gemini-4-neon`** (`$3.00/$15.00`, `6.8s`, `5M TPM`, `thinking_level="high"`) | Interactive analytical & engineering reasoning on Neon's dedicated 5M TPM pool; handles constrained write-back repairs and controller parameter tuning (`hover_height`, `damping_lambda`, skill rules) without needing Argon. |

---

## 4. Where NOT to Add AI (Keep Deterministic / Static)

1. **Deterministic Safety Gates (`private/research/src/shield/pre_flight_gate.py:72-520`, `wsl_ws/.../rule_based_verifier.py`, `private/research/stamp/stamp_gate/moveit_guard.py`)**:
   - Reach bounds `[0.15, 0.85]m`, 7-DOF DLS IK residual `<= 15mm`, CoM overhang `>= 5mm`, 5-sphere Swept-Volume AABB, and Mode 3 `tension_offset` `[0.0, 0.060]m` are exact sub-millisecond physics invariants. Never replace deterministic kinematics/collision checks with probabilistic `gemini-decision-1` verdicts.
2. **Tier-1 Pose-Slip Fault Classification & 0-Token Subgraph Patching (`private/research/src/recovery/fault_classifier.py:43-114`, `subgraph_patcher.py`)**:
   - Exact `/tf` Euclidean displacement (`3mm < disp < 50mm`) classifies Tier-1 vs Tier-2 in `< 1 ms` and splices a 3-node recovery subgraph at **0 tokens**.
3. **50 Hz Control Loop & Central Mutex (`multi_robot_controller.py`, `conveyor_dual_controller.py`, `rcpsp_wavefront.py`)**:
   - Hard real-time IK servoing, quintic smoothstep bimanual interpolation, and `center_occupied_by` arbitration must remain 100% deterministic.
4. **Standalone Cloud Run Lite-Sim (`fast_sim_web/src/engine/{workcellPlanner,fr3Kinematics}.ts`, `fast_sim_web/server.cjs`)**:
   - Built for `181 ms` cold load, zero API keys, and zero per-visitor LLM billing on public Cloud Run (`asia-northeast3`). Do not inject live LLM or Decisions API calls into playback or planner ticks.
5. **Visual Flow DAG Execution (`gemini_web_gui/src/components/VisualWorkflowBuilder.tsx`)**:
   - Execution over `rosbridge_websocket` (`ws://localhost:9090`) is intentionally **0-token deterministic replay**. Keep Gemini strictly in DAG authoring (`/api/workflow/generate`).
6. **Sim-Only Periodic Object Detection (`gemini_robotics_node.py:467,1357`)**:
   - When `/tf` already provides exact 3D prim poses (`_query_block_positions`), keep VLM/Robotics-ER2 pointing on-demand for sim-to-real vision evaluation rather than polling continuously.

---

## 5. Top 3 Prioritized PR-Sized Upgrades

### PR 1 — Shared `gemini-decision-1` Client + Visual Verification & Monitoring Triage Gate
- **Effort:** Small–Medium (~1 day)
- **Expected Gain:**
  - **Latency:** `_fn_verify_tower` drops from **~4.5–9.0 s** (`hydrogen` + 512 thinking) to **< 1.0 s** on nominal frames.
  - **Cost:** **~90% cheaper** visual stability checks (`$0.10/1M` input, `0` output tokens) and **~80–90% fewer** periodic `MonitoringAgentNode` generative calls; fixes the `flash-lite` + `thinking_budget=256` bug at `monitoring_agent_node.py:98` and upgrades non-healthy summaries to **`gemini-3.8-flash`** (with **`gemini-4-neon`** for `CRITICAL`).
- **Exact Files to Touch:**
  - *New:* `wsl_ws/src/isaac_ros2_control/isaac_ros2_control/gemini_decisions.py` (`google-genai >= 3.2` + stdlib HTTPS fallback to `POST /v1beta/decisions`).
  - `wsl_ws/src/isaac_ros2_control/isaac_ros2_control/gemini_robotics_node.py` (`_fn_verify_tower` at `:1545-1575`).
  - `wsl_ws/src/isaac_ros2_control/isaac_ros2_control/monitoring_agent_node.py` (`:74-106,356-396`).
  - `private/research/stamp/env/wsl2_requirements.lock.txt:4` + `wsl_ws/src/isaac_ros2_control/test/test_gemini_decisions.py`.

### PR 2 — Task Planner Migration to `3.8 Flash` -> `Hydrogen` -> `Neon` (+ `Robotics ER2` Track) & Pricing / `thinking_level` Fix
- **Effort:** Medium (~1 day)
- **Expected Gain:**
  - **Reliability & Recovery:** Replaces `gemini-3.5-flash-lite` step execution with **`gemini-3.8-flash`**, keeps **`gemini-4-hydrogen`** (`thinking_level="low"/"medium"`) as primary Turn-0 / DAG planner, escalates repeated rejections, Tier-2 collapses, and STAMP write-back retries (`attempts >= 2`) to **`gemini-4-neon`** (`thinking_level="high"`, 5M TPM), and preserves **`gemini-robotics-er-2-preview`** (`Robotics ER2`) as the embodied pointing / baseline track.
  - **Telemetry Accuracy:** Fixes `model_comparator.py:30-36` (`gemini-4-hydrogen` `$1.50/$7.50`, adds `gemini-4-neon` `$3.00/$15.00`, `gemini-3.8-flash`, and `gemini-decision-1`), migrates deprecated `thinking_budget` -> `thinking_level`, and caches `genai.Client` in `stamp_planner/__init__.py:184`.
- **Exact Files to Touch:**
  - `wsl_ws/src/isaac_ros2_control/isaac_ros2_control/gemini_config.py` (`PLANNER_MODEL` default -> `gemini-3.8-flash`, `MONITORING_MODEL` -> `gemini-3.8-flash`, `ROBOTICS_MODEL` -> `gemini-4-hydrogen`, add `ESCALATION_MODEL` -> `gemini-4-neon`, `EMBODIED_MODEL` -> `gemini-robotics-er-2-preview`, `DECISION_MODEL` -> `gemini-decision-1`).
  - `wsl_ws/src/isaac_ros2_control/isaac_ros2_control/model_comparator.py` (`:30-46,130-290`).
  - `wsl_ws/src/isaac_ros2_control/isaac_ros2_control/gemini_robotics_node.py` (`:131,328,610-650,725-740,846,941-988`).
  - `private/research/src/planner/model_router.py` (`:37-105`, 3-tier `3.8-flash` / `hydrogen` / `neon` routing).
  - `private/research/stamp/stamp_planner/__init__.py` (`:20-21,180-200`, attempt 1 `hydrogen`, write-back retry `neon (high)`, cached client).
  - `gemini_web_gui/src/App.tsx`, `gemini_web_gui/src/components/AgentWorkflowGraph.tsx`, `.env.example`, `private/.env`, `architecture.xml`.

### PR 3 — `gemini-4-neon` Engineering Feedback Diagnosis + `gemini-decision-1` Video Keyframe Filter & DAG Routing
- **Effort:** Small (~0.5 day)
- **Expected Gain:**
  - **Engineering Patch Quality:** Upgrades `feedback_evolution_engine.py:55,115` from `gemini-3.5-flash-lite` to **`gemini-4-neon`** (`thinking_level="high"`), producing materially stronger kinematics/control parameter patches (`hover_height`, `damping_lambda`, skill invariants) on `/api/feedback`.
  - **Video Token Savings & DAG Speed:** Filters idle frames in `stamp/video_ingestion.py:114+` via `gemini-decision-1` (**50–75%** fewer video input tokens), and upgrades `workflow_generator.py:307-396` to `thinking_level` (`gemini-4-hydrogen` at `low` for standard modes, `gemini-4-neon` at `high` for complex Mode 3 deformable prompts).
- **Exact Files to Touch:**
  - `private/research/ros2_nodes/feedback_evolution_engine.py` (`:55,88,115-122`).
  - `private/research/stamp/video_ingestion.py` (`:114+`).
  - `wsl_ws/src/isaac_ros2_control/isaac_ros2_control/workflow_generator.py` (`:307-396`).

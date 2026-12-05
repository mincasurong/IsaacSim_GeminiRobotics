"""Load Gemini Robotics API configuration from private/.env or environment variables."""
import os
from pathlib import Path
from typing import Any, Optional


def load_env(env_path=None):
    if env_path is None:
        cur = Path(__file__).resolve()
        candidates = [p / "private" / ".env" for p in cur.parents]
        for fallback in (
            Path.home() / "catkin_ws" / "private" / ".env",
            Path.home() / ".gemini_robotics" / ".env",
            Path("/mnt/d/git/IsaacSim_Gemini/private/.env"),
        ):
            if fallback not in candidates:
                candidates.append(fallback)

        for c in candidates:
            try:
                if c.exists():
                    env_path = c
                    break
            except Exception:
                pass

    config = {}
    if env_path and Path(env_path).exists():
        with open(env_path, encoding='utf-8-sig') as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith('#'):
                    continue
                key, _, value = line.partition('=')
                config[key.strip()] = value.strip()

    return config


def get_api_key(env_path=None):
    """Retrieve the Gemini API key from .env file or environment."""
    config = load_env(env_path)
    return config.get('LLM_API_KEY') or config.get('GEMINI_API_KEY') or os.environ.get('GEMINI_API_KEY', '')


def get_model_name(env_path=None):
    """Get the primary Gemini Robotics task planner model name."""
    config = load_env(env_path)
    return config.get('ROBOTICS_MODEL') or os.environ.get('ROBOTICS_MODEL', 'gemini-4-hydrogen')


def get_planner_model(env_path=None):
    """Get the fast step-executor model name."""
    config = load_env(env_path)
    return config.get('PLANNER_MODEL') or os.environ.get('PLANNER_MODEL', 'gemini-3.8-flash')


def get_escalation_model(env_path=None):
    """Get the high-reasoning escalation and engineering model name."""
    config = load_env(env_path)
    return config.get('ESCALATION_MODEL') or os.environ.get('ESCALATION_MODEL', 'gemini-4-neon')


def get_embodied_model(env_path=None):
    """Get the Robotics ER2 embodied perception / spatial pointing model name."""
    config = load_env(env_path)
    return config.get('EMBODIED_MODEL') or os.environ.get('EMBODIED_MODEL', 'gemini-robotics-er-2-preview')


def get_monitoring_model(env_path=None):
    """Get the model name for monitoring and log summarization tasks."""
    config = load_env(env_path)
    return config.get('MONITORING_MODEL') or os.environ.get('MONITORING_MODEL', 'gemini-3.8-flash')


def get_decision_model(env_path=None):
    """Get the zero-output-token Decisions API model name."""
    config = load_env(env_path)
    return config.get('DECISION_MODEL') or os.environ.get('DECISION_MODEL', 'gemini-decision-1')


def get_execution_mode(env_path=None):
    """Get execution mode: 'visual_flow' (deterministic task blocks) or 'vla' (Gemini autonomous)."""
    config = load_env(env_path)
    return config.get('EXECUTION_MODE', os.environ.get('EXECUTION_MODE', 'visual_flow')).lower().strip()


def build_thinking_config(genai_types: Any, model_name: str, level: Optional[str] = None) -> Any:
    """Build a model-appropriate ThinkingConfig using Gemini 4 thinking_level when supported."""
    if genai_types is None or not level:
        return None
    norm_level = str(level).strip().lower()
    if norm_level in ("none", "off", "0", "disabled"):
        return None

    model_l = str(model_name or "").lower()
    if "flash-lite" in model_l or "decision" in model_l:
        return None

    if "robotics-er" in model_l:
        budget_map = {"minimal": 128, "low": 256, "medium": 512, "high": 1024, "xhigh": 1024}
        return genai_types.ThinkingConfig(thinking_budget=budget_map.get(norm_level, 512))

    level_enum = getattr(genai_types, "ThinkingLevel", None)
    if level_enum is not None:
        enum_val = getattr(level_enum, norm_level.upper(), None)
        if enum_val is not None:
            return genai_types.ThinkingConfig(thinking_level=enum_val)

    budget_fallback = {"minimal": 128, "low": 256, "medium": 512, "high": 1024, "xhigh": 2048}
    return genai_types.ThinkingConfig(thinking_budget=budget_fallback.get(norm_level, 256))

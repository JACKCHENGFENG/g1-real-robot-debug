"""Configuration loading for the G1 agent layer.

Paths are resolved relative to the workspace root (overridable with
``G1_WS``).  The default file is ``config/agent.yaml`` next to this module;
``G1_AGENT_CONFIG`` or ``AgentConfig.load(path=...)`` can select another one.
Secrets are deliberately not stored here: the LLM section names environment
variables instead.
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

import yaml

PKG = Path(__file__).resolve().parent
MODES = ("read_only", "motion")


def workspace_root() -> Path:
    """Return the directory containing ``tools/fixtures``."""
    override = os.environ.get("G1_WS")
    if override:
        return Path(override).expanduser().resolve()
    candidates = (PKG, *PKG.parents, Path.cwd(), *Path.cwd().parents)
    for candidate in candidates:
        if (candidate / "tools" / "fixtures").is_dir():
            return candidate
    raise RuntimeError(
        "cannot find the workspace root (the directory containing "
        "tools/fixtures). Run from a checkout, or export G1_WS."
    )


def default_config_path() -> Path:
    """Locate ``agent.yaml`` in a source checkout or a colcon share dir."""
    candidate = PKG / "config" / "agent.yaml"
    if candidate.is_file():
        return candidate
    try:
        from ament_index_python.packages import get_package_share_directory

        candidate = Path(get_package_share_directory("g1_agent")) / "config" / "agent.yaml"
        if candidate.is_file():
            return candidate
    except Exception:  # noqa: BLE001 -- ament index is optional in source mode
        pass
    raise FileNotFoundError(
        "agent.yaml not found; pass --config PATH or install the g1_agent package"
    )


def _mapping(raw: Mapping[str, Any], key: str) -> Mapping[str, Any]:
    value = raw.get(key, {})
    if value is None:
        return {}
    if not isinstance(value, Mapping):
        raise ValueError(f"config section '{key}' must be a mapping")
    return value


def _resolve(base: Path, value: Any, key: str) -> Path:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{key} must be a non-empty path string")
    path = Path(value).expanduser()
    if not path.is_absolute():
        path = base / path
    return path.resolve()


def _positive_int(value: Any, key: str) -> int:
    if isinstance(value, bool):
        raise ValueError(f"{key} must be a positive integer")
    try:
        number = int(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{key} must be a positive integer") from exc
    if number <= 0:
        raise ValueError(f"{key} must be a positive integer")
    return number


def _positive_float(value: Any, key: str) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{key} must be a positive number")
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{key} must be a positive number") from exc
    if number <= 0:
        raise ValueError(f"{key} must be a positive number")
    return number


def _str_list(value: Any, key: str) -> tuple[str, ...]:
    if value is None:
        return ()
    if isinstance(value, str) or not isinstance(value, (list, tuple)):
        raise ValueError(f"{key} must be a list of strings")
    items = tuple(value)
    if any(not isinstance(item, str) or not item.strip() for item in items):
        raise ValueError(f"{key} must contain only non-empty strings")
    return items


@dataclass(frozen=True)
class AgentConfig:
    workspace: Path
    fixtures_dir: Path
    log_dir: Path
    mode: str = "read_only"
    max_steps: int = 8
    max_tool_output_chars: int = 16000
    world_stale_after_s: float = 300.0
    world_source: str = "fixture"
    live_scene_url: str | None = None
    live_ros_timeout_s: float = 2.0
    live_scene_timeout_s: float = 5.0
    live_scene_frames: int = 2
    plan_start_tolerance_rad: float = 0.05
    motion_allowlist: tuple[str, ...] = ()
    approved_tools: tuple[str, ...] = ()
    llm_base_url_env: str = "G1_AGENT_LLM_BASE_URL"
    llm_api_key_env: str = "G1_AGENT_LLM_API_KEY"
    llm_model_env: str = "G1_AGENT_LLM_MODEL"
    llm_timeout_s: float = 120.0
    config_path: Path | None = None

    @classmethod
    def load(
        cls,
        path: Path | str | None = None,
        *,
        workspace: Path | str | None = None,
    ) -> "AgentConfig":
        ws = Path(workspace).expanduser().resolve() if workspace else workspace_root()
        if path is None:
            env_path = os.environ.get("G1_AGENT_CONFIG")
            config_path = Path(env_path).expanduser().resolve() if env_path else default_config_path()
        else:
            config_path = Path(path).expanduser().resolve()

        try:
            raw = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
        except FileNotFoundError as exc:
            raise FileNotFoundError(f"agent config not found: {config_path}") from exc
        if not isinstance(raw, Mapping):
            raise ValueError(f"{config_path} must contain a YAML mapping")

        agent = _mapping(raw, "agent")
        world = _mapping(raw, "world")
        safety = _mapping(raw, "safety")
        llm = _mapping(raw, "llm")

        mode = str(safety.get("mode", "read_only"))
        if mode not in MODES:
            raise ValueError(f"safety.mode must be one of {MODES}, got {mode!r}")

        motion_allowlist = _str_list(
            safety.get("motion_allowlist", []), "safety.motion_allowlist"
        )
        approved_tools = _str_list(
            safety.get("approved_tools", []), "safety.approved_tools"
        )
        unknown_approvals = sorted(set(approved_tools) - set(motion_allowlist))
        if unknown_approvals:
            raise ValueError(
                "safety.approved_tools must be a subset of safety.motion_allowlist; "
                f"not in allowlist: {unknown_approvals}"
            )

        fixtures_dir = _resolve(
            ws, world.get("fixtures_dir", "tools/fixtures"), "world.fixtures_dir"
        )
        world_source = str(world.get("source", "fixture")).strip()
        if world_source not in ("fixture", "live"):
            raise ValueError(
                "world.source must be 'fixture' or 'live', "
                f"got {world_source!r}"
            )
        live = _mapping(world, "live")
        raw_scene_url = live.get("scene_url")
        live_scene_url: str | None = None
        if raw_scene_url is not None:
            if not isinstance(raw_scene_url, str) or not raw_scene_url.strip():
                raise ValueError(
                    "world.live.scene_url must be a non-empty string or null"
                )
            live_scene_url = raw_scene_url.strip()
        live_scene_frames = _positive_int(
            live.get("scene_frames", 2), "world.live.scene_frames"
        )
        if live_scene_frames > 5:
            raise ValueError("world.live.scene_frames must be between 1 and 5")
        log_dir = _resolve(
            ws, agent.get("log_dir", "log/g1_agent"), "agent.log_dir"
        )

        for key in ("base_url_env", "api_key_env", "model_env"):
            value = llm.get(key)
            if value is not None and (not isinstance(value, str) or not value.strip()):
                raise ValueError(f"llm.{key} must be a non-empty string")

        return cls(
            workspace=ws,
            fixtures_dir=fixtures_dir,
            log_dir=log_dir,
            mode=mode,
            max_steps=_positive_int(agent.get("max_steps", 8), "agent.max_steps"),
            max_tool_output_chars=_positive_int(
                agent.get("max_tool_output_chars", 16000),
                "agent.max_tool_output_chars",
            ),
            world_stale_after_s=_positive_float(
                world.get("stale_after_s", 300), "world.stale_after_s"
            ),
            world_source=world_source,
            live_scene_url=live_scene_url,
            live_ros_timeout_s=_positive_float(
                live.get("ros_timeout_s", 2.0),
                "world.live.ros_timeout_s",
            ),
            live_scene_timeout_s=_positive_float(
                live.get("scene_timeout_s", 5.0),
                "world.live.scene_timeout_s",
            ),
            live_scene_frames=live_scene_frames,
            plan_start_tolerance_rad=_positive_float(
                world.get("plan_start_tolerance_rad", 0.05),
                "world.plan_start_tolerance_rad",
            ),
            motion_allowlist=motion_allowlist,
            approved_tools=approved_tools,
            llm_base_url_env=str(
                llm.get("base_url_env", "G1_AGENT_LLM_BASE_URL")
            ),
            llm_api_key_env=str(
                llm.get("api_key_env", "G1_AGENT_LLM_API_KEY")
            ),
            llm_model_env=str(llm.get("model_env", "G1_AGENT_LLM_MODEL")),
            llm_timeout_s=_positive_float(
                llm.get("timeout_s", 120), "llm.timeout_s"
            ),
            config_path=config_path,
        )

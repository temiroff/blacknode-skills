"""Background leader/follower teleoperation service shared by the ROS 2 follow adapter.

Owns the persistent leader-pose-to-follower-pose streaming loop started by
``ROS2LeaderFollower``. The node module stays a thin dispatcher; this module
owns run state, the worker thread, and lifecycle (start/stop/status) so it
can be reached from Stop All without importing node-decorated code.
"""
from __future__ import annotations

import base64
import html
import json
import math
import re
import threading
import time
from typing import Any

from blacknode.pkg.blacknode_motion.arm import arm_controller
from blacknode.pkg.blacknode_ros2 import ros2_native_runtime as nr
from blacknode.pkg.blacknode_ros2 import rosbridge_runtime as rb
from blacknode.pkg.blacknode_ros2 import sample_stream
from blacknode.pkg.blacknode_skills.follow import leader_subscription_runtime

_leader_follower_lock = threading.Lock()
_leader_follower_runs: dict[str, dict[str, Any]] = {}
_TORQUE_CONTROL_RETRY_SECONDS = 0.5
_CONTROL_RETRY_SECONDS = 5.0
_CONTROL_SEGMENT_RE = re.compile(r"[^a-zA-Z0-9_]+")
_CONTROL_TOPIC_RE = re.compile(
    r"/blacknode/leader_follower/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*"
)


def _finite_float(value: Any) -> float | None:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


def _resolve_transport(ctx: dict) -> str:
    requested = str(ctx.get("transport") or "auto").strip().lower()
    if requested in {"native", "rosbridge"}:
        return requested
    native_ok, _ = nr.available()
    return "native" if native_ok else "rosbridge"


def leader_follower_control_topic(run_id: str, requested: str = "") -> str:
    explicit = str(requested or "").strip()
    if _CONTROL_TOPIC_RE.fullmatch(explicit):
        return explicit
    segment = _CONTROL_SEGMENT_RE.sub("_", str(run_id or "leader_follower")).strip("_")
    return f"/blacknode/leader_follower/{segment or 'leader_follower'}/control"


def _release_control_session(item: dict[str, Any]) -> None:
    session = item.get("control_session")
    transport = str(item.get("control_transport") or "")
    runtime = nr if transport == "native" else rb
    try:
        runtime.release_string_subscription(session)
    except Exception:
        pass
    item["control_session"] = None
    item["control_signature"] = None
    item["control_transport"] = None


def _apply_control_message(
    run_id: str,
    item: dict[str, Any],
    message: str,
) -> bool:
    try:
        payload = json.loads(message)
    except (TypeError, ValueError):
        return False
    armed = payload.get("armed") if isinstance(payload, dict) else None
    if not isinstance(armed, bool):
        return False
    with _leader_follower_lock:
        if _leader_follower_runs.get(run_id) is not item:
            return False
        item["ctx"]["armed"] = armed
        item["last_control"] = {
            "armed": armed,
            "received_at": time.time(),
        }
    return True


def _ensure_control_session(
    run_id: str,
    item: dict[str, Any],
    ctx: dict[str, Any],
) -> None:
    transport = _resolve_transport(ctx)
    topic = leader_follower_control_topic(run_id, str(ctx.get("control_topic") or ""))
    host = str(ctx.get("host") or "127.0.0.1")
    port = int(ctx.get("port") or 9090)
    follower_host, follower_port = _endpoint(ctx, "follower", host, port)
    signature = (
        (follower_host, follower_port, topic)
        if transport == "rosbridge"
        else (topic,)
    )
    if (
        item.get("control_session") is not None
        and item.get("control_signature") == signature
        and item.get("control_transport") == transport
    ):
        return
    now = time.monotonic()
    if now < float(item.get("control_retry_at") or 0.0):
        return
    _release_control_session(item)
    callback = lambda message: _apply_control_message(run_id, item, message)
    try:
        if transport == "native":
            item["control_session"] = nr.acquire_string_subscription(
                topic,
                callback,
                node_name=f"blacknode_{run_id}_control",
            )
        else:
            item["control_session"] = rb.acquire_string_subscription(
                follower_host,
                follower_port,
                topic,
                callback,
                timeout=min(2.0, float(ctx.get("timeout") or 10.0)),
            )
    except Exception as exc:
        item["control_error"] = str(exc)
        item["control_retry_at"] = now + _CONTROL_RETRY_SECONDS
        return
    item["control_signature"] = signature
    item["control_transport"] = transport
    item["control_topic"] = topic
    item["control_error"] = ""
    item["control_retry_at"] = 0.0


def _release_role_session(
    item: dict[str, Any],
    role: str,
    *,
    discard: bool = False,
) -> None:
    session = item.get(f"{role}_session")
    transport = str(item.get(f"{role}_transport") or "")
    runtime = nr if transport == "native" else rb
    runtime.release_joint_stream(session, discard=discard)
    item[f"{role}_session"] = None
    item[f"{role}_signature"] = None
    item[f"{role}_transport"] = None


def _request_follower_torque(
    item: dict[str, Any],
    enabled: bool,
    *,
    force: bool = False,
) -> dict[str, Any]:
    """Explicitly hold or release only the follower for an armed-state change."""
    control = item.get("follower_control")
    if not isinstance(control, dict):
        return {"ok": False, "error": "follower control endpoint is not ready"}
    now = time.monotonic()
    previous = item.get("follower_torque_request")
    if (
        not force
        and isinstance(previous, dict)
        and previous.get("enabled") is enabled
        and now - float(previous.get("sent_at") or 0.0) < _TORQUE_CONTROL_RETRY_SECONDS
    ):
        return {"ok": True, "pending": True}
    action = "exit_teach" if enabled else "enter_teach"
    payload = json.dumps({"action": action})
    transport = str(control.get("transport") or "")
    if transport == "native":
        result = nr.publish_string(
            str(control.get("topic") or "/follower/robot_control"),
            payload,
            2.0,
        )
    else:
        result = rb.publish_string(
            str(control.get("host") or "127.0.0.1"),
            int(control.get("port") or 9090),
            str(control.get("topic") or "/follower/robot_control"),
            payload,
            2.0,
        )
    item["follower_torque_request"] = {
        "enabled": enabled,
        "sent_at": now,
        "ok": bool(result.get("ok")),
    }
    return result


def _driver_is_calibrated(driver: dict[str, Any]) -> bool:
    profile = driver.get("profile") if isinstance(driver.get("profile"), dict) else {}
    calibration = (
        profile.get("calibration")
        if isinstance(profile.get("calibration"), dict)
        else {}
    )
    return bool(driver.get("calibration_path") or calibration)


def _endpoint(
    ctx: dict[str, Any],
    role: str,
    fallback_host: str,
    fallback_port: int,
) -> tuple[str, int]:
    host = str(ctx.get(f"{role}_host") or fallback_host)
    requested_port = int(ctx.get(f"{role}_port") or 0)
    return host, requested_port or fallback_port


def _svg_text(value: Any, limit: int = 90) -> str:
    text = " ".join(str(value or "").split())
    if len(text) > limit:
        text = text[: limit - 3] + "..."
    return html.escape(text)


def _svg_data(svg: str) -> str:
    encoded = base64.b64encode(svg.encode("utf-8")).decode("ascii")
    return f"data:image/svg+xml;base64,{encoded}"


def _leader_follower_result(
    *, running: bool = False, armed: bool = False, live: bool = False,
    commanded: bool = False, leader_pose: dict[str, float] | None = None,
    follower_pose: dict[str, float] | None = None, target: dict[str, float] | None = None,
    clamped: list[str] | None = None, report: str = "",
) -> dict[str, Any]:
    leader_pose = dict(leader_pose or {})
    follower_pose = dict(follower_pose or {})
    target = dict(target or {})
    clamped = list(clamped or [])
    state = (
        "FOLLOWER ARMED / FOLLOWING"
        if armed and commanded
        else "FOLLOWER ARMED / WAITING"
        if armed
        else "FOLLOWER DISARMED"
    )
    accent = "#22c55e" if armed and live else "#f59e0b"
    names = list(target or leader_pose)
    display_names = names
    row_start = 179
    row_gap = 38
    table_height = 63 + max(1, len(display_names)) * row_gap
    svg_height = 108 + table_height + 16
    rows = []
    for index, name in enumerate(display_names):
        y = row_start + index * row_gap
        leader_value = leader_pose.get(name)
        follower_value = follower_pose.get(name)
        target_value = target.get(name)
        rows.append(
            f'<text x="48" y="{y}" fill="#cbd5e1" font-family="monospace" font-size="14">{_svg_text(name, 20)}</text>'
            f'<text x="360" y="{y}" text-anchor="end" fill="#f8fafc" font-family="monospace" font-size="14">{leader_value:.2f}°</text>'
            f'<text x="570" y="{y}" text-anchor="end" fill="#f8fafc" font-family="monospace" font-size="14">{target_value:.2f}°</text>'
            f'<text x="780" y="{y}" text-anchor="end" fill="#f8fafc" font-family="monospace" font-size="14">{follower_value:.2f}°</text>'
        )
    svg = f'''<svg xmlns="http://www.w3.org/2000/svg" width="840" height="{svg_height}" viewBox="0 0 840 {svg_height}">
<rect width="840" height="{svg_height}" rx="18" fill="#0b1020"/>
<rect x="20" y="16" width="800" height="78" rx="16" fill="#172033" stroke="{accent}" stroke-width="2"/>
<text x="44" y="64" fill="#f8fafc" font-family="Arial,sans-serif" font-size="22" font-weight="800">LEADER → FOLLOWER</text>
<rect x="540" y="31" width="256" height="48" rx="24" fill="{accent}"/>
<text x="668" y="61" text-anchor="middle" fill="#07111f" font-family="Arial,sans-serif" font-size="13" font-weight="900">{state}</text>
<rect x="20" y="108" width="800" height="{table_height}" rx="16" fill="#172033"/>
<text x="44" y="138" fill="#93a4b8" font-family="Arial,sans-serif" font-size="13" font-weight="700">JOINT</text>
<text x="360" y="138" text-anchor="end" fill="#93a4b8" font-family="Arial,sans-serif" font-size="13" font-weight="700">LEADER</text>
<text x="570" y="138" text-anchor="end" fill="#93a4b8" font-family="Arial,sans-serif" font-size="13" font-weight="700">SAFE TARGET</text>
<text x="796" y="138" text-anchor="end" fill="#93a4b8" font-family="Arial,sans-serif" font-size="13" font-weight="700">FOLLOWER</text>
<line x1="44" y1="151" x2="796" y2="151" stroke="#334155"/>
{''.join(rows) if rows else '<text x="44" y="179" fill="#f59e0b" font-family="Arial,sans-serif" font-size="16">Waiting for both robot joint streams…</text>'}
</svg>'''
    summary = {
        "running": running, "live": live, "armed": armed, "commanded": commanded,
        "armed_role": "follower",
        "leader_pose": leader_pose, "follower_pose": follower_pose, "target": target,
        "joints": names, "clamped": clamped, "report": report,
    }
    return {
        **summary,
        "joint_count": len(names),
        "dashboard": _svg_data(svg),
        "summary": summary,
    }


def _stop_leader_follower(run_id: str) -> bool:
    with _leader_follower_lock:
        item = _leader_follower_runs.get(run_id)
    if item is None:
        return False
    try:
        _request_follower_torque(item, False, force=True)
    except Exception:
        # Driver shutdown also releases torque; this is a best-effort early
        # release while its control transport is still available.
        pass
    with _leader_follower_lock:
        _leader_follower_runs.pop(run_id, None)
    sample_stream.unregister(run_id)
    item["stop"].set()
    _release_control_session(item)
    thread = item.get("thread")
    if thread is not None and thread is not threading.current_thread():
        thread.join(timeout=2.0)
    arm_controller.release_motion_owner(f"skill:follow:{run_id}")
    return True


def stop_leader_follower_services() -> dict[str, Any]:
    with _leader_follower_lock:
        run_ids = list(_leader_follower_runs)
    stopped = sum(1 for run_id in run_ids if _stop_leader_follower(run_id))
    subscriptions = leader_subscription_runtime.stop_leader_subscription_services()
    total = stopped + int(subscriptions.get("stopped") or 0)
    return {
        "ok": True,
        "stopped": total,
        "report": (
            f"stopped {stopped} follower publisher(s) and "
            f"{subscriptions.get('stopped', 0)} leader subscription(s)"
        ),
    }


def update_leader_follower_config(run_id: str, values: dict[str, Any]) -> dict[str, Any]:
    with _leader_follower_lock:
        item = _leader_follower_runs.get(run_id)
        if item is None:
            return {"ok": False, "report": f"leader-follower '{run_id}' is not running"}
        item["ctx"].update(values)
    return {"ok": True, "report": f"updated leader-follower '{run_id}'"}


def control_leader_follower(run_id: str, action: str) -> dict[str, Any]:
    """Safely change authorization on an already-running follower service."""
    requested = str(action or "").strip().lower()
    if requested not in {"arm", "disarm", "status"}:
        return {
            "ok": False,
            "report": "leader-follower control supports arm, disarm, or status",
        }
    with _leader_follower_lock:
        item = _leader_follower_runs.get(run_id)
        if item is None or item.get("thread") is None or not item["thread"].is_alive():
            return {
                "ok": False,
                "report": (
                    f"leader-follower '{run_id}' is not live; press Start live "
                    "before changing follower motion"
                ),
            }
        latest = dict(item.get("last") or {})
        if requested == "arm":
            report = str(latest.get("report") or "").strip()
            if not bool(latest.get("live")) or report.upper().startswith("BLOCKED:"):
                return {
                    "ok": False,
                    "running": True,
                    "live": bool(latest.get("live")),
                    "armed": False,
                    "report": report or "Wait for both robot streams to become live before arming the follower.",
                }
            item["ctx"]["armed"] = True
        elif requested == "disarm":
            item["ctx"]["armed"] = False
        armed = bool(item.get("ctx", {}).get("armed", False))
        running = True
        live = bool(latest.get("live"))
    if requested == "disarm":
        try:
            _request_follower_torque(item, False, force=True)
        except Exception:
            # The worker and driver shutdown paths independently keep retrying
            # the safer transition and verify the reported torque state.
            pass
    return {
        "ok": True,
        "running": running,
        "live": live,
        "armed": armed,
        "report": (
            "Follower motion authorized; waiting for torque confirmation."
            if requested == "arm"
            else "Follower motion disarmed; torque release requested."
            if requested == "disarm"
            else str(latest.get("report") or "Leader-follower service is live.")
        ),
    }


def leader_follower_runtime_status() -> list[dict[str, Any]]:
    with _leader_follower_lock:
        return [
            {
                "run_id": run_id,
                "armed": bool(item.get("ctx", {}).get("armed", False)),
                "loop_hz": float(item.get("ctx", {}).get("loop_hz") or 60.0),
                "sample_stream": dict(item.get("sample_stream") or {}),
                "control_topic": str(item.get("control_topic") or ""),
                "control_error": str(item.get("control_error") or ""),
                "report": str(item.get("last", {}).get("report") or ""),
            }
            for run_id, item in _leader_follower_runs.items()
            if item.get("thread") is not None and item["thread"].is_alive()
        ]


def monitor_entries() -> list[dict[str, Any]]:
    """Entries for the live-node-monitor panel: one per active leader-follower run."""
    with _leader_follower_lock:
        return [
            {
                "run_id": run_id,
                "node_id": str(item.get("ctx", {}).get("__node_id__") or ""),
                "node_type": "ROS2LeaderFollower",
                "outputs": dict(item.get("last") or {}),
                "updated_at": item.get("updated_at"),
                "error": "",
            }
            for run_id, item in _leader_follower_runs.items()
        ]


def _leader_follower_step(item: dict[str, Any], ctx: dict[str, Any]) -> dict[str, Any]:
    armed = bool(ctx.get("armed", False))
    leader_subscription = (
        ctx.get("leader_subscription")
        if isinstance(ctx.get("leader_subscription"), dict)
        else {}
    )
    split_transport = bool(leader_subscription)
    subscription_sample = (
        leader_subscription_runtime.subscription_snapshot(leader_subscription)
        if split_transport
        else {}
    )
    leader = ctx.get("leader_robot") if isinstance(ctx.get("leader_robot"), dict) else {}
    follower = ctx.get("follower_robot") if isinstance(ctx.get("follower_robot"), dict) else {}
    leader_driver = leader.get("driver") if isinstance(leader.get("driver"), dict) else {}
    follower_driver = follower.get("driver") if isinstance(follower.get("driver"), dict) else {}
    leader_id = str(
        subscription_sample.get("hardware_id")
        or leader_driver.get("hardware_id")
        or ""
    )
    follower_id = str(follower_driver.get("hardware_id") or "")
    remote_leader = split_transport or not bool(leader)
    if split_transport and not subscription_sample:
        return _leader_follower_result(
            running=True,
            armed=armed,
            report="WAITING: leader ROS 2 subscription is not running; commands suppressed.",
        )
    if not follower_id:
        return _leader_follower_result(
            running=True,
            armed=armed,
            report="BLOCKED: the follower needs a USB hardware identity.",
        )
    if not remote_leader and not leader_id:
        return _leader_follower_result(
            running=True,
            armed=armed,
            report="BLOCKED: the leader needs a USB hardware identity.",
        )
    if leader_id and follower_id and leader_id == follower_id:
        return _leader_follower_result(running=True, armed=armed, report="BLOCKED: leader and follower resolve to the same USB device.")
    if bool(ctx.get("require_calibration", True)) and (
        (not remote_leader and not _driver_is_calibrated(leader_driver))
        or not _driver_is_calibrated(follower_driver)
    ):
        return _leader_follower_result(running=True, armed=armed, report="BLOCKED: save hardware calibration for both leader and follower.")
    transport = _resolve_transport(ctx)

    host = str(ctx.get("host") or leader.get("host") or follower.get("host") or "127.0.0.1")
    port = int(ctx.get("port") or leader.get("port") or follower.get("port") or 9090)
    leader_host, leader_port = _endpoint(ctx, "leader", host, port)
    follower_host, follower_port = _endpoint(ctx, "follower", host, port)
    placement = str(ctx.get("placement") or "same_device").strip().lower()
    if (
        transport == "rosbridge"
        and placement == "separate_devices"
        and leader_host.strip().lower() in {"127.0.0.1", "localhost", "::1"}
    ):
        return _leader_follower_result(
            running=True,
            armed=armed,
            report=(
                "BLOCKED: separate_devices needs leader_host set to the leader "
                "computer's LAN IP or hostname."
            ),
        )
    leader_topics = (
        str(
            subscription_sample.get("state_topic")
            or leader_subscription.get("state_topic")
            or leader.get("state_topic")
            or "/leader/joint_states"
        ),
        str(leader.get("command_topic") or "/leader/joint_commands"),
        str(
            subscription_sample.get("config_topic")
            or leader_subscription.get("config_topic")
            or leader.get("config_topic")
            or "/leader/joint_config"
        ),
    )
    follower_topics = (
        str(follower.get("state_topic") or "/follower/joint_states"),
        str(follower.get("command_topic") or "/follower/joint_commands"),
        str(follower.get("config_topic") or "/follower/joint_config"),
    )
    leader_control_topic = str(
        leader.get("control_topic")
        or ctx.get("leader_control_topic")
        or "/leader/robot_control"
    )
    follower_control_topic = str(
        follower.get("control_topic")
        or ctx.get("follower_control_topic")
        or "/follower/robot_control"
    )
    control_endpoint_collides = (
        not remote_leader
        and leader_control_topic == follower_control_topic
        and (
            transport == "native"
            or (
                leader_host.strip().casefold() == follower_host.strip().casefold()
                and leader_port == follower_port
            )
        )
    )
    if control_endpoint_collides:
        item["follower_control"] = None
        return _leader_follower_result(
            running=True,
            armed=False,
            report=(
                "BLOCKED: follower torque control resolves to the leader control "
                "endpoint; commands suppressed. Assign distinct leader and follower "
                "control topics before arming."
            ),
        )
    item["follower_control"] = {
        "transport": transport,
        "host": follower_host,
        "port": follower_port,
        "topic": follower_control_topic,
    }
    leader_signature = (
        (leader_host, leader_port, *leader_topics)
        if transport == "rosbridge"
        else leader_topics
    )
    follower_signature = (
        (follower_host, follower_port, *follower_topics)
        if transport == "rosbridge"
        else follower_topics
    )
    session_runtime = nr if transport == "native" else rb
    role_signatures = [("follower", follower_signature)]
    if not split_transport:
        role_signatures.insert(0, ("leader", leader_signature))
    for role, signature in role_signatures:
        if (
            item.get(f"{role}_signature") != signature
            or item.get(f"{role}_transport") != transport
        ):
            _release_role_session(item, role, discard=True)
            if transport == "native":
                state_topic, command_topic, config_topic = signature
                item[f"{role}_session"] = nr.acquire_joint_stream(
                    state_topic,
                    "" if role == "leader" else command_topic,
                    config_topic,
                    timeout=min(2.0, float(ctx.get("timeout") or 10.0)),
                    node_name=f"blacknode_{str(ctx.get('run_id') or 'leader_follower')}_{role}",
                )
            else:
                session_host, session_port, state_topic, command_topic, config_topic = signature
                item[f"{role}_session"] = rb.acquire_joint_stream(
                    session_host,
                    session_port,
                    state_topic,
                    "" if role == "leader" else command_topic,
                    config_topic,
                    timeout=min(2.0, float(ctx.get("timeout") or 10.0)),
                )
            item[f"{role}_signature"] = signature
            item[f"{role}_transport"] = transport
    follower_session = item["follower_session"]
    leader_session = item.get("leader_session")
    if split_transport:
        leader_pose_rad = dict(subscription_sample.get("pose") or {})
        leader_config = dict(subscription_sample.get("config") or {})
        leader_age_value = subscription_sample.get("age")
        leader_age = (
            float(leader_age_value)
            if leader_age_value is not None
            else float("inf")
        )
    else:
        leader_pose_rad, leader_config, leader_age = leader_session.snapshot()
    follower_pose_rad, follower_config, follower_age = follower_session.snapshot()
    if not split_transport and not leader_pose_rad:
        leader_session.wait_for_pose(1.0)
        leader_pose_rad, leader_config, leader_age = leader_session.snapshot()
    if not follower_pose_rad:
        follower_session.wait_for_pose(1.0)
        follower_pose_rad, follower_config, follower_age = follower_session.snapshot()
    stale_after = max(0.25, float(ctx.get("stale_after") or 0.75))
    stream_issues: list[str] = []
    streams = [
        ("leader", leader_session, leader_pose_rad, leader_age),
        ("follower", follower_session, follower_pose_rad, follower_age),
    ]
    for role, session, pose, age in streams:
        if pose and age <= stale_after:
            continue
        issue = "missing" if not pose else f"stale ({age:.2f}s > {stale_after:.2f}s)"
        stream_issues.append(f"{role} {issue}")
        if role == "follower" or not split_transport:
            _release_role_session(item, role, discard=True)
        item[f"{role}_session_resets"] = int(item.get(f"{role}_session_resets") or 0) + 1
    if stream_issues:
        return _leader_follower_result(
            running=True,
            armed=armed,
            report=(
                f"WAITING: {', '.join(stream_issues)} joint stream; resetting subscription; "
                "commands suppressed."
            ),
        )
    if not split_transport and not leader_config:
        leader_config = leader_session.wait_for_config(0.5)
    if not follower_config:
        follower_config = follower_session.wait_for_config(0.5)

    joint_map = ctx.get("joint_map") if isinstance(ctx.get("joint_map"), dict) else {}
    mapping = {str(src): str(dst) for src, dst in joint_map.items()} if joint_map else {
        name: name for name in leader_pose_rad if name in follower_pose_rad
    }

    requested_normalized = ctx.get("normalized_joints")
    normalized_joints = {
        str(name).strip()
        for name in requested_normalized
        if str(name).strip()
    } if isinstance(requested_normalized, (list, tuple, set)) else set()
    leader_limits = session_runtime.limits_radians(leader_config)
    limits = session_runtime.limits_radians(follower_config)
    normalized_issues: list[str] = []
    for source, destination in mapping.items():
        if source not in normalized_joints:
            continue
        if source not in leader_limits:
            normalized_issues.append(f"leader {source} has no calibrated safe range")
        if destination not in limits:
            normalized_issues.append(f"follower {destination} has no calibrated safe range")
    if normalized_issues:
        return _leader_follower_result(
            running=True,
            armed=armed,
            live=True,
            report=(
                "BLOCKED: calibration-normalized mapping requires complete ranges: "
                + "; ".join(normalized_issues)
            ),
        )

    follower_torque = follower_config.get("torque_enabled")
    if follower_torque is not None and bool(follower_torque) != armed:
        last_error = str(follower_config.get("last_error") or "").strip()
        if last_error:
            return _leader_follower_result(
                running=True,
                armed=armed,
                live=True,
                report=f"BLOCKED: follower torque control failed: {last_error}",
            )
        requested = _request_follower_torque(item, armed)
        if not requested.get("ok"):
            return _leader_follower_result(
                running=True,
                armed=armed,
                live=True,
                report=(
                    "BLOCKED: follower torque command was not delivered: "
                    f"{requested.get('error') or 'unknown transport error'}"
                ),
            )
        return _leader_follower_result(
            running=True,
            armed=armed,
            live=True,
            report=(
                "ARMING: follower hold requested at its current pose; waiting "
                "for torque confirmation."
                if armed
                else "DISARMING: follower torque release requested; waiting for confirmation."
            ),
        )
    item["follower_torque_request"] = None

    units = "degrees"
    leader_pose = {name: math.degrees(value) for name, value in leader_pose_rad.items()}
    follower_pose = {name: math.degrees(value) for name, value in follower_pose_rad.items()}
    scales = ctx.get("scale") if isinstance(ctx.get("scale"), dict) else {}
    offsets = ctx.get("offset_deg") if isinstance(ctx.get("offset_deg"), dict) else {}
    target_rad = dict(follower_pose_rad)
    target: dict[str, float] = {}
    leader_display: dict[str, float] = {}
    follower_display: dict[str, float] = {}
    clamped: list[str] = []
    normalized_applied: list[str] = []
    tracking_mode = str(ctx.get("tracking_mode") or "direct").strip().lower()
    if tracking_mode not in {"bounded", "direct"}:
        tracking_mode = "bounded"
    max_step_value = _finite_float(ctx.get("max_step_deg"))
    deadband_value = _finite_float(ctx.get("deadband_deg"))
    max_step = math.radians(max(0.05, 2.0 if max_step_value is None else max_step_value))
    deadband = math.radians(max(0.0, 0.0 if deadband_value is None else deadband_value))
    for source, destination in mapping.items():
        if source not in leader_pose_rad or destination not in follower_pose_rad:
            continue
        scale = _finite_float(scales.get(source))
        offset = _finite_float(offsets.get(source))
        mapped_source = leader_pose_rad[source]
        if source in normalized_joints:
            leader_lower, leader_upper = leader_limits[source]
            follower_lower, follower_upper = limits[destination]
            leader_span = leader_upper - leader_lower
            follower_span = follower_upper - follower_lower
            if leader_span <= 1e-9 or follower_span <= 1e-9:
                return _leader_follower_result(
                    running=True,
                    armed=armed,
                    live=True,
                    report=(
                        "BLOCKED: calibration-normalized mapping requires non-zero "
                        f"ranges for {source} -> {destination}."
                    ),
                )
            raw_fraction = (leader_pose_rad[source] - leader_lower) / leader_span
            fraction = min(1.0, max(0.0, raw_fraction))
            if abs(fraction - raw_fraction) > 1e-9 and destination not in clamped:
                clamped.append(destination)
            mapped_source = follower_lower + fraction * follower_span
            normalized_applied.append(destination)
        desired = mapped_source * (1.0 if scale is None else scale) + math.radians(0.0 if offset is None else offset)
        bounded = desired if tracking_mode == "direct" else min(
            follower_pose_rad[destination] + max_step,
            max(follower_pose_rad[destination] - max_step, desired),
        )
        if destination in limits:
            lower, upper = limits[destination]
            limited = min(upper, max(lower, bounded))
            if abs(limited - desired) > 1e-9 and destination not in clamped:
                clamped.append(destination)
            bounded = limited
        target_rad[destination] = bounded
        leader_display[destination] = math.degrees(leader_pose_rad[source])
        follower_display[destination] = math.degrees(follower_pose_rad[destination])
        target[destination] = math.degrees(bounded)
    if not target:
        return _leader_follower_result(running=True, armed=armed, live=True, report="BLOCKED: leader and follower have no mapped joint names.")
    if bool(ctx.get("require_leader_released", True)) and leader_config.get("torque_enabled") is not False:
        return _leader_follower_result(running=True, armed=armed, live=True, leader_pose=leader_display, follower_pose=follower_display, target=target, report="BLOCKED: release leader torque before following.")
    if armed and (not follower_config or follower_config.get("commands_allowed") is False or any(name not in limits for name in target)):
        return _leader_follower_result(running=True, armed=armed, live=True, leader_pose=leader_display, follower_pose=follower_display, target=target, report="BLOCKED: follower safety config/limits are incomplete.")
    commanded = armed and any(abs(target_rad[name] - follower_pose_rad[name]) > deadband for name in target)
    if commanded:
        result = arm_controller.execute_joint_target(
            lambda safe_target: follower_session.publish(safe_target),
            resource=follower_id,
            owner=f"skill:follow:{ctx.get('run_id') or 'leader_follower'}",
            current=follower_pose_rad,
            target=target_rad,
            limits=limits,
            armed=armed,
            feedback_age=max(0.0, follower_age),
            stale_after=max(0.1, float(ctx.get("stale_after") or 0.75)),
            interval=1.0 / max(1.0, float(ctx.get("loop_hz") or 60.0)),
        )
        if not result.get("ok"):
            return _leader_follower_result(
                running=True,
                armed=armed,
                live=True,
                leader_pose=leader_display,
                follower_pose=follower_display,
                target=target,
                report=(
                    "BLOCKED by motion/arm: "
                    f"{result.get('error', 'command rejected')}"
                ),
            )
    sequence = int(item.get("sample_sequence") or 0) + 1
    captured_at_ns = time.time_ns()
    leader_sample = {
        destination: float(leader_pose_rad[source])
        for source, destination in mapping.items()
        if destination in target and source in leader_pose_rad
    }
    item["sample_sequence"] = sequence
    item["sample"] = {
        "kind": "blacknode.teleoperation-sample",
        "schema_version": 1,
        "sequence": sequence,
        "captured_at_ns": captured_at_ns,
        "monotonic_ns": time.monotonic_ns(),
        "leader_source_at_ns": captured_at_ns - int(max(0.0, leader_age) * 1_000_000_000),
        "observation_source_at_ns": captured_at_ns - int(max(0.0, follower_age) * 1_000_000_000),
        "joint_names": list(target),
        "leader": leader_sample,
        "observation": {name: float(follower_pose_rad[name]) for name in target},
        "action": {name: float(target_rad[name]) for name in target},
        "units": "radians",
        "armed": armed,
        "live": True,
        "commanded": commanded,
        "clamped": list(clamped),
        "normalized_joints": list(dict.fromkeys(normalized_applied)),
        "leader_hardware_id": (
            leader_id
            or (
                f"remote:{leader_host}:{leader_port}"
                if transport == "rosbridge"
                else f"remote:native:{leader_topics[0]}"
            )
        ),
        "follower_hardware_id": follower_id,
        "leader_calibration_path": str(
            subscription_sample.get("calibration_path")
            or leader_driver.get("calibration_path")
            or ""
        ),
        "follower_calibration_path": str(follower_driver.get("calibration_path") or ""),
    }
    report = (
        (
            f"Calibration-normalized {len(set(normalized_applied))} range joint(s); "
            f"direct-following {len(target)} joint(s) from the live leader pose."
        ) if commanded and tracking_mode == "direct" and normalized_applied
        else f"Direct-following {len(target)} joint(s) from the live leader pose." if commanded and tracking_mode == "direct"
        else f"Following {len(target)} joint(s) at bounded targets." if commanded
        else f"Previewing {len(target)} mapped joint(s); set armed=true to move follower." if not armed
        else "Leader and follower are within the deadband."
    )
    return _leader_follower_result(
        running=True, armed=armed, live=True, commanded=commanded,
        leader_pose=leader_display, follower_pose=follower_display, target=target,
        clamped=clamped, report=report,
    )


def _leader_follower_worker(run_id: str, item: dict[str, Any]) -> None:
    try:
        while not item["stop"].is_set():
            with _leader_follower_lock:
                if _leader_follower_runs.get(run_id) is not item:
                    return
                ctx = dict(item["ctx"])
            try:
                result = _leader_follower_step(item, ctx)
            except Exception as exc:
                result = _leader_follower_result(running=True, armed=bool(ctx.get("armed")), report=f"leader-follower FAILED: {exc}; commands suppressed.")
            with _leader_follower_lock:
                if _leader_follower_runs.get(run_id) is item:
                    item["last"] = result
                    item["updated_at"] = time.time()
            _ensure_control_session(run_id, item, ctx)
            hz = max(1.0, min(60.0, float(ctx.get("loop_hz") or 60.0)))
            item["stop"].wait(1.0 / hz)
    finally:
        try:
            _request_follower_torque(item, False, force=True)
        except Exception:
            pass
        if not isinstance(item.get("ctx", {}).get("leader_subscription"), dict):
            _release_role_session(item, "leader")
        _release_role_session(item, "follower")
        _release_control_session(item)


def run_leader_follower(ctx: dict) -> dict:
    """Handle the start/stop/check action dispatch for one leader-follower run."""
    action = str(ctx.get("action") or "start").strip().lower()
    run_id = str(ctx.get("run_id") or "leader_follower").strip() or "leader_follower"
    if action == "stop":
        stopped = _stop_leader_follower(run_id)
        return _leader_follower_result(report=f"leader-follower '{run_id}' {'stopped' if stopped else 'was not running'}.")
    with _leader_follower_lock:
        existing = _leader_follower_runs.get(run_id)
        if existing is not None and not existing["thread"].is_alive():
            _leader_follower_runs.pop(run_id, None)
            sample_stream.unregister(run_id)
            existing = None
    if action == "check":
        if existing is None:
            return _leader_follower_result(report=f"leader-follower '{run_id}' is not running.")
        with _leader_follower_lock:
            latest = dict(existing.get("last") or _leader_follower_result(running=True, armed=bool(ctx.get("armed"))))
            latest["sample_stream"] = dict(existing.get("sample_stream") or {})
            return latest
    if existing is not None:
        with _leader_follower_lock:
            existing["ctx"] = dict(ctx)
            latest = dict(existing.get("last") or _leader_follower_result(running=True, armed=bool(ctx.get("armed"))))
        latest["running"] = True
        latest["sample_stream"] = dict(existing.get("sample_stream") or {})
        return latest
    item: dict[str, Any] = {
        "ctx": dict(ctx), "stop": threading.Event(), "leader_session": None,
        "follower_session": None, "leader_signature": None, "follower_signature": None,
        "leader_transport": None, "follower_transport": None,
        "control_session": None, "control_signature": None,
        "control_transport": None, "control_topic": "", "control_error": "",
        "control_retry_at": 0.0,
        "last": _leader_follower_result(running=True, armed=bool(ctx.get("armed")), report="Waiting for both robots…"),
        "updated_at": time.time(),
        "sample": {}, "sample_sequence": 0,
    }
    item["sample_stream"] = sample_stream.register(run_id, lambda: dict(item.get("sample") or {}))
    thread = threading.Thread(target=_leader_follower_worker, args=(run_id, item), name=f"blacknode-leader-follower-{run_id}", daemon=True)
    item["thread"] = thread
    with _leader_follower_lock:
        _leader_follower_runs[run_id] = item
    thread.start()
    result = dict(item["last"])
    result["sample_stream"] = dict(item["sample_stream"])
    return result

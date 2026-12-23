"""Full standalone replay orchestration (REPLAY-B2)."""
from __future__ import annotations

import json
import os
import shutil
import signal
import sys
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional

from vslam_replay.bag_io import load_bag_metadata
from vslam_replay.config_loader import load_replay_config
from vslam_replay.dataset_v1 import (
    DatasetV1Error,
    load_native_replay_bundle,
    validate_native_dataset,
)
from vslam_replay.lifecycle_events import (
    LifecycleEventsError,
    parse_events_yaml,
    parse_flight_events_csv,
    validate_recorded_lifecycle_for_replay,
)
from vslam_replay.lifecycle_scheduler import validate_schedule_document
from vslam_replay.lifecycle_ros import (
    call_activate_visual,
    call_enable,
    call_reset,
    resume_bag_player,
    wait_for_clock,
    wait_for_estimator_init,
    wait_for_node,
)
from vslam_replay.localslam_launch import (
    build_localslam_launch_argv,
    init_protocol_forces_start_paused,
    init_protocol_uses_pre_resume_reset,
    launch_env,
    resolve_launch_calibration_source,
    resolve_localslam_install_setup,
)
from vslam_replay.operator_settings import (
    LifecycleSettings,
    OutputSettings,
    PlaybackSettings,
    apply_estimation_window_playback,
    bounded_experiment,
    eval_window_override,
    launch_use_sim_time,
    lifecycle_from_raw,
    lifecycle_stop_override,
    outputs_from_raw,
    playback_settings_from_raw,
)
from vslam_replay.paths import repo_root
from vslam_replay.playback_plan import build_playback_plan, ground_truth_bag_topic
from vslam_replay.plot2_launch import (
    build_plot2_launch_argv,
    build_plot_bridge_argv,
    plot2_topic_map,
    resolve_viewer,
)
from vslam_replay.post_run_analysis import analyze
from vslam_replay.report import format_human_report, write_json_report
from vslam_replay.ros_subprocess import ManagedProcess, run_ros_cli, start_logged_process
from vslam_replay.diagnostics import Finding, Severity
from vslam_replay.domain_guard import inspect_domain_occupancy
from vslam_replay.process_control import (
    descendant_pids,
    signal_pids,
    survivors_for_owned_groups,
    terminate_process_group,
)
from vslam_replay.validator import validate_dataset
from vslam_replay.synthetic_xy import AIDING_TOPIC, EVALUATION_TOPIC, native_inputs, synthetic_xy_enabled

SHUTDOWN_ORDER = (
    "lifecycle_scheduler",
    "bag_player",
    "rosbag_record",
    "recorder",
    "synthetic_xy",
    "plot_bridge",
    "plot2",
    "localslam",
)


def classify_replay_success(
    *,
    player_rc: int,
    player_wall_s: float,
    expected_play_s: float,
    consumed: int,
    est_rows: int,
) -> bool:
    """Zero player rc is not success if playback ended immediately or no estimation."""
    if player_rc != 0:
        return False
    if expected_play_s > 0 and player_wall_s < expected_play_s * 0.85:
        return False
    return consumed > 500 or est_rows > 50


@dataclass
class ReplayResult:
    success: bool
    exit_code: int
    output_dir: Path
    messages: List[str] = field(default_factory=list)
    lifecycle: Dict[str, Any] = field(default_factory=dict)
    playback_argv: List[str] = field(default_factory=list)
    domain_id: int = 0
    details: Dict[str, Any] = field(default_factory=dict)


class ReplayOrchestrator:
    def __init__(
        self,
        bag: str,
        config_path: Path,
        output_dir: Path,
        rate: Optional[float],
        domain_id: Optional[int],
        viewer: Optional[str] = None,
        dataset_root: Optional[str] = None,
    ):
        self.bag = bag
        self.dataset_root = dataset_root
        self.config_path = config_path
        self.output_dir = output_dir
        self.rate = rate
        self.domain_id = domain_id
        self.viewer = viewer
        self._repo = repo_root()
        self._processes: List[ManagedProcess] = []
        self._owned_groups: List[Dict[str, Any]] = []
        self._plot2_proc: Optional[ManagedProcess] = None
        self._session_finalized = False
        self._finalize_in_progress = False
        self._interrupt_count = 0
        self._session_domain: Optional[int] = None
        self._prev_sigint: Any = None
        self._play_env: Optional[Dict[str, str]] = None
        self._estimator_enabled = False
        self._termination: Dict[str, Any] = {
            "reason": "not_started",
            "interrupted": False,
            "survivors": [],
            "process_groups": [],
        }

    def _install_setup(self) -> Path:
        return resolve_localslam_install_setup(self._repo)

    def _env(self, domain: int, time_diag_path: Path | None = None) -> Dict[str, str]:
        env = launch_env(domain, self._install_setup())
        tool_dir = self.config_path.parent.parent
        env["PYTHONPATH"] = str(tool_dir) + (
            f":{env['PYTHONPATH']}" if env.get("PYTHONPATH") else ""
        )
        if time_diag_path is not None:
            env["LSLAM_TIME_DIAG"] = "1"
            env["LSLAM_TIME_DIAG_SUMMARY_PATH"] = str(time_diag_path)
        return env

    def _write_execution_provenance(self, extra: Optional[Dict[str, Any]] = None) -> None:
        setup = self._install_setup()
        # Prefer the shared library that component_container actually loads.
        lib_candidates = [
            setup.parent / "localslam" / "lib" / "liblocalslam_component.so",
            setup.parent.parent / "lib" / "liblocalslam_component.so",
        ]
        lib_path = next((p for p in lib_candidates if p.is_file()), None)
        payload: Dict[str, Any] = {
            "schema": "vslam_replay_localslam_execution_provenance/1",
            "repo_root": str(self._repo),
            "install_setup_bash": str(setup),
            "install_setup_exists": setup.is_file(),
            "liblocalslam_component_so": str(lib_path) if lib_path else None,
            "liblocalslam_component_mtime_s": (
                lib_path.stat().st_mtime if lib_path is not None else None
            ),
            "liblocalslam_component_size": (
                lib_path.stat().st_size if lib_path is not None else None
            ),
            "env_VSLAM_LOCALSLAM_SETUP": os.environ.get("VSLAM_LOCALSLAM_SETUP"),
            "env_UAV_LOCALSLAM_INSTALL_SETUP": os.environ.get(
                "UAV_LOCALSLAM_INSTALL_SETUP"
            ),
        }
        if extra:
            payload.update(extra)
        try:
            (self.output_dir / "localslam_execution_provenance.json").write_text(
                json.dumps(payload, indent=2),
                encoding="utf-8",
            )
        except Exception:
            pass

    def _write_termination(self) -> None:
        path = self.output_dir / "session_termination.json"
        try:
            path.write_text(json.dumps(self._termination, indent=2), encoding="utf-8")
        except Exception:
            pass

    def _stamp_session_start(self) -> None:
        stale = self.output_dir / "replay_summary.json"
        if stale.exists():
            stale.unlink()
        payload = {
            "orchestrator_pid": os.getpid(),
            "started_unix": time.time(),
        }
        (self.output_dir / "session_start.json").write_text(
            json.dumps(payload, indent=2), encoding="utf-8"
        )

    def _append_process(self, proc: ManagedProcess) -> None:
        self._processes.append(proc)
        self._owned_groups.append(
            {"name": proc.name, "pgid": proc.pgid, "root_pid": proc.pid}
        )

    def _group_specs(
        self, processes: List[ManagedProcess]
    ) -> List[tuple[int, List[int]]]:
        specs: List[tuple[int, List[int]]] = []
        for proc in processes:
            extras = list(descendant_pids(proc.pid))
            extras.append(proc.pid)
            specs.append((proc.pgid, sorted(set(extras))))
        return specs

    def _install_sigint_handler(self) -> None:
        self._interrupt_count = 0

        def _on_sigint(_signum, _frame) -> None:
            self._interrupt_count += 1
            if self._interrupt_count >= 2:
                self._cleanup_session(
                    disable_estimator=self._estimator_enabled,
                    flush_sec=0.0,
                    force=True,
                )
            raise KeyboardInterrupt

        self._prev_sigint = signal.signal(signal.SIGINT, _on_sigint)

    def _restore_sigint_handler(self) -> None:
        if self._prev_sigint is not None:
            signal.signal(signal.SIGINT, self._prev_sigint)
            self._prev_sigint = None

    def _wait_for_recorded_lifecycle(
        self,
        scheduler_proc: Optional[ManagedProcess],
        sched_path: Path,
        *,
        require_stop: bool,
        timeout_sec: float = 45.0,
    ) -> Dict[str, Any]:
        """Poll lifecycle_schedule.json until stop_slam completes or scheduler exits."""
        deadline = time.monotonic() + timeout_sec
        last: Dict[str, Any] = {}
        while time.monotonic() < deadline:
            if sched_path.exists():
                try:
                    last = json.loads(sched_path.read_text(encoding="utf-8"))
                except Exception:
                    pass
                eo = last.get("exactly_once") or {}
                if require_stop:
                    if eo.get("stop_slam_completed"):
                        return last
                elif eo.get("start_slam_completed"):
                    return last
            if scheduler_proc is not None:
                rc = scheduler_proc.poll()
                if rc is not None:
                    if rc != 0:
                        break
                    eo = last.get("exactly_once") or {}
                    if not require_stop or eo.get("stop_slam_completed"):
                        return last
            time.sleep(0.25)
        if sched_path.exists():
            try:
                return json.loads(sched_path.read_text(encoding="utf-8"))
            except Exception:
                pass
        return last

    def _probe_domain_after_cleanup(self) -> None:
        domain = self._session_domain
        if domain is None:
            return
        env = self._play_env if self._play_env is not None else self._env(domain)
        try:
            occ = inspect_domain_occupancy(
                repo_root=self._repo, env=env, timeout_sec=6.0
            )
            self._termination["domain_after_cleanup"] = {
                "ros_domain_id": domain,
                "occupied": occ.occupied,
                "conflicts": occ.conflicts,
            }
        except Exception as exc:
            self._termination["domain_after_cleanup"] = {
                "ros_domain_id": domain,
                "error": str(exc),
            }

    def _cleanup_session(
        self,
        *,
        disable_estimator: bool,
        flush_sec: float = 0.8,
        force: bool = False,
    ) -> None:
        if self._session_finalized and not force:
            return
        if self._finalize_in_progress and not force:
            return
        self._finalize_in_progress = True
        processes = list(self._processes)
        group_outcomes: List[Dict[str, Any]] = []
        try:
            by_name = {proc.name: proc for proc in processes}
            terminated: set[str] = set()

            def _term(name: str, grace: float, *, force_kill: bool = False) -> None:
                proc = by_name.get(name)
                if proc is None or name in terminated:
                    return
                proc.terminate(grace_sec=grace, force=force_kill)
                terminated.add(name)

            if not force:
                _term("lifecycle_scheduler", 3.0)
                _term("bag_player", 4.0)
                if disable_estimator and self._play_env is not None:
                    try:
                        call_enable(
                            False,
                            repo_root=self._repo,
                            env=self._play_env,
                            timeout_sec=5.0,
                        )
                    except Exception:
                        pass
                if flush_sec > 0:
                    time.sleep(flush_sec)
                for name in SHUTDOWN_ORDER:
                    _term(name, 4.0)
                for proc in reversed(processes):
                    if proc.name in terminated:
                        continue
                    proc.terminate(grace_sec=2.0)
                    terminated.add(proc.name)
            else:
                for proc in reversed(processes):
                    proc.terminate(grace_sec=1.0, force=True)

            specs = self._group_specs(processes)
            for name, pgid, root_pid in (
                (g["name"], g["pgid"], g["root_pid"]) for g in self._owned_groups
            ):
                extras = list(descendant_pids(root_pid))
                extras.append(root_pid)
                if force:
                    left = terminate_process_group(
                        pgid,
                        extra_pids=extras,
                        skip_sigint=True,
                        sigint_sec=0.0,
                        sigterm_sec=0.15,
                        sigkill_sec=0.4,
                    )
                else:
                    left = survivors_for_owned_groups([(pgid, extras)])
                    if left:
                        left = terminate_process_group(
                            pgid,
                            extra_pids=extras,
                            sigint_sec=0.3,
                            sigterm_sec=0.5,
                            sigkill_sec=0.5,
                            skip_sigint=True,
                        )
                group_outcomes.append(
                    {"name": name, "pgid": pgid, "root_pid": root_pid, "survivors": left}
                )

            survivors = survivors_for_owned_groups(specs)
            if survivors:
                signal_pids(survivors, signal.SIGKILL)
                time.sleep(0.2)
                survivors = survivors_for_owned_groups(specs)

            self._termination["survivors"] = survivors
            self._termination["process_groups"] = group_outcomes
            self._termination["force_cleanup"] = force
            self._termination["interrupt_count"] = self._interrupt_count
            self._processes.clear()
            self._plot2_proc = None
            self._probe_domain_after_cleanup()
            self._write_termination()
            if not survivors:
                self._session_finalized = True
            elif force:
                self._session_finalized = True
        finally:
            self._finalize_in_progress = False

    def _shutdown_owned(self) -> None:
        self._cleanup_session(disable_estimator=self._estimator_enabled)

    def execute(self) -> ReplayResult:
        messages: List[str] = []
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self._stamp_session_start()
        logs_dir = self.output_dir / "logs"
        traj_dir = self.output_dir / "trajectories"
        traj_dir.mkdir(parents=True, exist_ok=True)
        time_diag_path = self.output_dir / "lslam_time_diag_summary.json"
        interrupted = False

        try:
            native_package = None
            if self.dataset_root:
                bundle = load_native_replay_bundle(
                    self.dataset_root, self.config_path, bag_override=self.bag
                )
                cfg = bundle.config
                native_package = bundle.package
                est_lc = cfg.raw.setdefault("estimator", {}).setdefault("lifecycle", {})
                if est_lc.get("events_source") == "dataset" and native_package.manifest.get("events"):
                    est_lc["dataset_events_path"] = str(
                        (
                            native_package.root
                            / str(native_package.manifest["events"])
                        ).resolve()
                    )
            else:
                cfg = load_replay_config(self.config_path, bag_override=self.bag)
            win = apply_estimation_window_playback(cfg.raw, self.config_path)
            playback = playback_settings_from_raw(cfg.raw, self.rate, self.domain_id)
            if win is not None:
                messages.append(
                    f"estimation_window playback acq_s=[{win[0]:.3f}, {win[1]:.3f}]"
                )
            lifecycle = lifecycle_from_raw(cfg.raw, self.config_path)
            outputs = outputs_from_raw(cfg.raw)
            use_sim = launch_use_sim_time(cfg.raw)

            if native_package is not None:
                val = validate_native_dataset(
                    native_package, cfg, output_dir=self.output_dir
                )
            else:
                val = validate_dataset(self.bag, cfg, output_dir=self.output_dir)
            recorded_marks = None
            if lifecycle.use_recorded_schedule:
                try:
                    if lifecycle.native_events_file is not None:
                        recorded_marks = parse_events_yaml(
                            lifecycle.native_events_file,
                            interval_id=lifecycle.estimation_interval_id,
                        )
                    elif lifecycle.recorded_events_file is not None:
                        recorded_marks = parse_flight_events_csv(
                            lifecycle.recorded_events_file
                        )
                except LifecycleEventsError as e:
                    val.collector.add(
                        Finding(
                            Severity.FATAL,
                            "lifecycle.recorded_events",
                            str(e),
                        )
                    )
                if recorded_marks is not None:
                    validate_recorded_lifecycle_for_replay(
                        recorded_marks, val.clock_summary, val.collector
                    )
                    (self.output_dir / "recorded_lifecycle.json").write_text(
                        json.dumps(
                            {
                                "events_file": str(recorded_marks.events_path),
                                "start_slam_acq_s": recorded_marks.start_slam_acq_s,
                                "stop_slam_acq_s": recorded_marks.stop_slam_acq_s,
                                "start_event": recorded_marks.start_event_text,
                                "stop_event": recorded_marks.stop_event_text,
                            },
                            indent=2,
                        ),
                        encoding="utf-8",
                    )
            write_json_report(val, self.output_dir / "validation_report.json")
            messages.append(format_human_report(val).splitlines()[0])
            if val.collector.has_fatal or not val.success or not val.effective_localslam_yaml:
                self._termination["reason"] = "startup_failure"
                self._session_finalized = True
                self._write_termination()
                return ReplayResult(
                    success=False,
                    exit_code=1,
                    output_dir=self.output_dir,
                    messages=messages + ["Preflight failed; no processes started"],
                    domain_id=playback.ros_domain_id,
                )

            env_probe = self._env(playback.ros_domain_id)
            occupancy = inspect_domain_occupancy(
                repo_root=self._repo, env=env_probe, timeout_sec=8.0
            )
            if occupancy.occupied:
                self._termination["reason"] = "occupied_ros_domain"
                self._session_finalized = True
                self._write_termination()
                return ReplayResult(
                    success=False,
                    exit_code=2,
                    output_dir=self.output_dir,
                    messages=messages + [occupancy.message(playback.ros_domain_id)],
                    domain_id=playback.ros_domain_id,
                    details={"domain_conflicts": occupancy.conflicts},
                )

            effective_yaml = Path(val.effective_localslam_yaml)
            meta = load_bag_metadata(self.bag)
            start_offset_s = float(playback.playback_start_offset_s or 0.0)
            if start_offset_s <= 0.0 and playback.playback_start_acq_s is not None:
                try:
                    from vslam_replay.bag_acq_anchor import acq_to_start_offset_s

                    if native_package is not None:
                        camera_topic = cfg.streams["monocular_camera"].bag_topic
                        start_offset_s = acq_to_start_offset_s(
                            self.bag, playback.playback_start_acq_s, topic=camera_topic
                        )
                        messages.append(
                            f"Playback seek anchor: {camera_topic}, offset={start_offset_s:.6f} s"
                        )
                    else:
                        start_offset_s = acq_to_start_offset_s(
                            self.bag, playback.playback_start_acq_s
                        )
                except Exception as exc:
                    if native_package is not None:
                        return self._fail(
                            messages, f"playback_start_acq anchor failed: {exc}",
                            playback.ros_domain_id,
                        )
                    messages.append(f"playback_start_acq anchor failed: {exc}")
            ev_start, ev_stop = eval_window_override(cfg.raw)
            sched_stop = lifecycle_stop_override(cfg.raw)
            proto_early = (cfg.raw.get("replay") or {}).get("init_protocol") or {}
            # A6c reset@preroll requires the scheduler to subscribe before the
            # bag advances past reset_acq_s; force paused start when armed.
            start_paused = bool(playback.start_paused)
            if (
                native_package is not None
                and recorded_marks is not None
                and playback.playback_start_acq_s is not None
            ):
                # Give the recorded scheduler the entire preroll after the seek.
                start_paused = True
            if init_protocol_forces_start_paused(
                proto_early, playback_start_acq_s=playback.playback_start_acq_s
            ):
                start_paused = True
            pre_resume_reset = init_protocol_uses_pre_resume_reset(
                proto_early,
                start_paused=start_paused,
                playback_start_acq_s=playback.playback_start_acq_s,
            )
            plan = build_playback_plan(
                cfg,
                meta,
                Path(self.bag),
                rate=playback.rate,
                publish_clock=playback.publish_clock,
                start_paused=start_paused,
                extra_bag_topics=playback.extra_bag_topics,
                start_offset_s=start_offset_s,
            )
            (self.output_dir / "playback_plan.json").write_text(
                json.dumps(
                    {
                        "argv": plan.bag_play_argv(),
                        "topics": plan.topics,
                        "remaps": plan.remaps,
                        "rate": plan.rate,
                    },
                    indent=2,
                ),
                encoding="utf-8",
            )

            initialization_xy = synthetic_xy_enabled(cfg.raw)
            gt_topic = ground_truth_bag_topic(cfg)
            if initialization_xy:
                if (native_package is None or recorded_marks is None or not start_paused
                        or gt_topic is None or gt_topic not in plan.topics):
                    return self._fail(messages, "synthetic initialization XY requires paused native GT playback and recorded lifecycle",
                                      playback.ros_domain_id)
                body, world, offset, cutoff, _ = native_inputs(native_package, cfg)
                synthetic_argv = [
                    sys.executable, "-m", "vslam_replay.synthetic_xy", "--truth-topic", gt_topic,
                    "--body", body, "--world", world, "--offset", *map(str, offset),
                    "--cutoff-ns", str(cutoff), "--log", str(self.output_dir / "synthetic_xy.jsonl"),
                ]
                gt_topic = EVALUATION_TOPIC

            self._session_domain = playback.ros_domain_id
            self._install_sigint_handler()
            env_est = self._env(playback.ros_domain_id, time_diag_path)
            launch_argv = build_localslam_launch_argv(
                cfg, effective_yaml, use_sim_time=use_sim, launch_globalslam=False
            )
            if initialization_xy:
                launch_argv.append(f"external_position_xy_topic:={AIDING_TOPIC}")
            (self.output_dir / "localslam_launch.json").write_text(
                json.dumps(
                    {
                        "argv": launch_argv,
                        "calibration_source": resolve_launch_calibration_source(
                            cfg, effective_yaml
                        ),
                    },
                    indent=2,
                ),
                encoding="utf-8",
            )

            est_proc = start_logged_process(
                "localslam",
                launch_argv,
                repo_root=self._repo,
                env=env_est,
                log_dir=logs_dir,
            )
            self._append_process(est_proc)
            messages.append(f"LocalSLAM pid={est_proc.pid} domain={playback.ros_domain_id}")

            if not wait_for_node(
                "/EKFslam",
                repo_root=self._repo,
                env=env_est,
                timeout_sec=lifecycle.node_wait_timeout_sec,
            ):
                return self._fail(messages, "EKFslam node not discovered", playback.ros_domain_id)

            env_play = self._env(playback.ros_domain_id)
            self._play_env = env_play
            if initialization_xy:
                self._append_process(start_logged_process(
                    "synthetic_xy", synthetic_argv, repo_root=self._repo,
                    env=env_play, log_dir=logs_dir,
                ))
                if not wait_for_node(
                    "/vslam_replay_synthetic_xy", repo_root=self._repo, env=env_play,
                    timeout_sec=lifecycle.node_wait_timeout_sec,
                ):
                    return self._fail(messages, "synthetic XY adapter not discovered", playback.ros_domain_id)

            lc_notes: List[str] = []
            scheduler_proc: Optional[ManagedProcess] = None
            if lifecycle.use_recorded_schedule:
                if recorded_marks is None:
                    return self._fail(
                        messages, "recorded lifecycle marks missing", playback.ros_domain_id
                    )
                enabled = False
                self._estimator_enabled = False
                visual_ok = False
                messages.append(
                    "Recorded lifecycle: EKF disabled until start_slam "
                    f"({recorded_marks.start_slam_acq_s} s acq)"
                )
            else:
                if lifecycle.auto_enable and not call_enable(
                    True, repo_root=self._repo, env=env_est
                ):
                    return self._fail(messages, "/EKFslam/enable rejected", playback.ros_domain_id)
                enabled = lifecycle.auto_enable
                self._estimator_enabled = bool(enabled)
                visual_ok = False
                if lifecycle.auto_activate_visual:
                    visual_ok = call_activate_visual(repo_root=self._repo, env=env_est)
                    if not visual_ok:
                        lc_notes.append("visual activation failed before playback")

            viewer = resolve_viewer(self.viewer, cfg.raw)
            if viewer == "plot2":
                plot_argv = build_plot2_launch_argv(cfg, use_sim_time=use_sim)
                plot_topics = plot2_topic_map()
                if initialization_xy:
                    image_topic = cfg.streams["monocular_camera"].bag_topic
                    plot_argv.append(f"standard_image_topic:={image_topic}")
                    plot_topics.update(image=image_topic, image_tracks="/EKFslam/image_tracks")
                    plot_topics.pop("Frame_topic")
                (self.output_dir / "plot2_wiring.json").write_text(
                    json.dumps(plot_topics, indent=2), encoding="utf-8"
                )
                bridge_proc = start_logged_process(
                    "plot_bridge",
                    build_plot_bridge_argv(cfg, gt_topic=gt_topic),
                    repo_root=self._repo,
                    env=env_play,
                    log_dir=logs_dir,
                )
                self._append_process(bridge_proc)
                plot_proc = start_logged_process(
                    "plot2",
                    plot_argv,
                    repo_root=self._repo,
                    env=env_play,
                    log_dir=logs_dir,
                )
                self._append_process(plot_proc)
                self._plot2_proc = plot_proc
                if not wait_for_node(
                    "/PLOTscene2",
                    repo_root=self._repo,
                    env=env_play,
                    timeout_sec=lifecycle.node_wait_timeout_sec,
                ):
                    return self._fail(messages, "Plot2 node not discovered", playback.ros_domain_id)
                messages.append("Plot2 launched (sidecar); close the window or Ctrl+C after playback")

            recorder_argv = [
                sys.executable,
                "-m",
                "vslam_replay.output_recorder",
                "--output-dir",
                str(traj_dir),
            ]
            if gt_topic:
                recorder_argv.extend(["--gt-topic", gt_topic])
            if ev_start is not None and ev_stop is not None:
                recorder_argv.extend(
                    ["--eval-start-s", str(ev_start), "--eval-stop-s", str(ev_stop)]
                )
            elif recorded_marks is not None:
                recorder_argv.extend(
                    [
                        "--eval-start-s",
                        str(recorded_marks.start_slam_acq_s),
                        "--eval-stop-s",
                        str(recorded_marks.stop_slam_acq_s),
                    ]
                )
            recorder_proc = start_logged_process(
                "recorder",
                recorder_argv,
                repo_root=self._repo,
                env=env_play,
                log_dir=logs_dir,
            )
            self._append_process(recorder_proc)
            if not wait_for_node(
                "/vslam_replay_recorder",
                repo_root=self._repo,
                env=env_play,
                timeout_sec=30.0,
            ):
                lc_notes.append("trajectory recorder node not visible; continuing")

            player_proc = start_logged_process(
                "bag_player",
                plan.bag_play_argv(),
                repo_root=self._repo,
                env=env_play,
                log_dir=logs_dir,
            )
            self._append_process(player_proc)

            if playback.playback_stop_acq_s is not None:
                watch_proc = start_logged_process(
                    "clock_watch",
                    [
                        sys.executable,
                        "-m",
                        "vslam_replay.clock_watch",
                        "--stop-acq-s",
                        repr(playback.playback_stop_acq_s),
                        "--target-pgid",
                        str(player_proc.pgid),
                    ],
                    repo_root=self._repo,
                    env=env_play,
                    log_dir=logs_dir,
                )
                self._append_process(watch_proc)
                messages.append(
                    f"Bounded playback stop at acq {playback.playback_stop_acq_s} s"
                )

            stop_for_sched = (
                sched_stop
                if sched_stop is not None
                else (recorded_marks.stop_slam_acq_s if recorded_marks else None)
            )
            if lifecycle.use_recorded_schedule and recorded_marks is not None:
                if not wait_for_clock(
                    repo_root=self._repo,
                    env=env_play,
                    timeout_sec=lifecycle.clock_wait_timeout_sec,
                ):
                    lc_notes.append("/clock not observed before lifecycle scheduler")
                sched_out = traj_dir / "lifecycle_schedule.json"
                scheduler_argv = [
                    sys.executable,
                    "-m",
                    "vslam_replay.lifecycle_scheduler",
                    "--start-acq-s",
                    repr(recorded_marks.start_slam_acq_s),
                    "--stop-acq-s",
                    repr(stop_for_sched if stop_for_sched is not None else recorded_marks.stop_slam_acq_s),
                    "--output",
                    str(sched_out),
                    "--service-timeout-sec",
                    str(lifecycle.service_timeout_sec),
                ]
                proto = (cfg.raw.get("replay") or {}).get("init_protocol") or {}
                reset_before_start = lifecycle.reset_before_start
                if proto and playback.playback_start_acq_s is not None:
                    # Prefer sync /EKFslam/reset while paused (acknowledged before
                    # resume). Clock-scheduled reset_acq races the first /clock.
                    if not pre_resume_reset:
                        scheduler_argv.extend(
                            [
                                "--reset-acq-s",
                                repr(float(playback.playback_start_acq_s)),
                            ]
                        )
                    align_svc = str(
                        proto.get("external_xy_align_service", "") or ""
                    ).strip()
                    if align_svc:
                        scheduler_argv.extend(
                            ["--external-xy-align-service", align_svc]
                        )
                    reset_before_start = False
                elif reset_before_start:
                    scheduler_argv.append("--reset-before-start")
                if lifecycle.auto_activate_visual:
                    scheduler_argv.append("--activate-visual")
                scheduler_proc = start_logged_process(
                    "lifecycle_scheduler",
                    scheduler_argv,
                    repo_root=self._repo,
                    env=env_est,
                    log_dir=logs_dir,
                )
                self._append_process(scheduler_proc)
                if not wait_for_node(
                    "/vslam_replay_lifecycle_scheduler",
                    repo_root=self._repo,
                    env=env_est,
                    timeout_sec=30.0,
                ):
                    lc_notes.append(
                        "lifecycle scheduler node not visible before bag resume"
                    )

            if outputs.record_bag:
                record_out = self.output_dir / "estimator_rosbag"
                record_argv = [
                    "ros2",
                    "bag",
                    "record",
                    "--topics",
                    "/EKFslam/odometry",
                    "/EKFslam/path",
                    "/EKFslam/estimator_reference",
                    "/EKFslam/odometry_meta",
                    "-o",
                    str(record_out),
                ]
                record_proc = start_logged_process(
                    "rosbag_record",
                    record_argv,
                    repo_root=self._repo,
                    env=env_play,
                    log_dir=logs_dir,
                )
                self._append_process(record_proc)

            resumed = True
            pre_resume_reset_ok = False
            if start_paused:
                if not wait_for_clock(
                    repo_root=self._repo,
                    env=env_play,
                    timeout_sec=lifecycle.clock_wait_timeout_sec,
                ):
                    lc_notes.append("/clock wait timed out before resume")
                if pre_resume_reset:
                    pre_resume_reset_ok = call_reset(
                        repo_root=self._repo,
                        env=env_est,
                        timeout_sec=lifecycle.service_timeout_sec,
                    )
                    if not pre_resume_reset_ok:
                        return self._fail(
                            messages,
                            "/EKFslam/reset not acknowledged before bag resume",
                            playback.ros_domain_id,
                        )
                    messages.append(
                        "init_protocol: /EKFslam/reset acknowledged before bag resume"
                    )
                    lc_notes.append("pre_resume_reset_acknowledged")
                resumed = resume_bag_player(
                    repo_root=self._repo,
                    env=env_play,
                    timeout_sec=lifecycle.player_resume_timeout_sec,
                )
                if not resumed:
                    return self._fail(
                        messages, "bag player resume failed", playback.ros_domain_id
                    )
            self._write_execution_provenance(
                {
                    "start_paused": start_paused,
                    "pre_resume_reset_requested": pre_resume_reset,
                    "pre_resume_reset_acknowledged": pre_resume_reset_ok,
                }
            )

            if playback.playback_stop_acq_s is not None:
                play_lo = playback.playback_start_acq_s
                if play_lo is None and start_offset_s > 0:
                    play_lo = start_offset_s
                if play_lo is None and recorded_marks is not None:
                    play_lo = recorded_marks.start_slam_acq_s
                # Classification expects wall ≈ acquisition span / rate.
                # Do not pad here: a +5 s cushion made short clock-stopped
                # bounded runs fail the 0.85× gate after a correct early stop.
                span_s = max(
                    0.0,
                    (playback.playback_stop_acq_s - (play_lo or 0.0))
                    / max(playback.rate, 1e-6),
                )
                expected_play_s = max(1.0, span_s)
            else:
                expected_play_s = meta.duration_ns / 1e9 / max(playback.rate, 1e-6)
            min_wall = expected_play_s * 0.85
            player_rc, player_wall_s = self._wait_for_player(
                player_proc, expected_min_sec=min_wall
            )
            self._termination["reason"] = "normal_completion"
            messages.append(f"bag player wall time={player_wall_s:.1f}s (expected ~{expected_play_s:.1f}s)")
            init_ok = False
            messages.append(f"bag player exit code={player_rc}")

            sched_path = traj_dir / "lifecycle_schedule.json"
            schedule_doc = self._wait_for_recorded_lifecycle(
                scheduler_proc,
                sched_path,
                require_stop=lifecycle.use_recorded_schedule,
                timeout_sec=45.0,
            )
            if scheduler_proc is not None:
                sched_rc = scheduler_proc.poll()
                if sched_rc is not None:
                    messages.append(f"lifecycle_scheduler exit code={sched_rc}")
                    if sched_rc != 0:
                        lc_notes.append(
                            f"lifecycle_scheduler failed (exit {sched_rc})"
                        )
            lifecycle_doc = {
                "mode": "recorded_events" if lifecycle.use_recorded_schedule else "auto_enable",
                "estimator_enabled": enabled,
                "visual_activated": visual_ok,
                "player_resumed": resumed,
                "init_confirmed": init_ok,
                "recorded_schedule": schedule_doc,
                "notes": lc_notes,
            }
            schedule_ok = True
            schedule_reason = ""
            if lifecycle.use_recorded_schedule:
                if bounded_experiment(cfg.raw):
                    eo = schedule_doc.get("exactly_once") or {}
                    schedule_ok = bool(eo.get("start_slam_completed"))
                    schedule_reason = (
                        "" if schedule_ok else "bounded: start_slam not completed"
                    )
                else:
                    schedule_ok, schedule_reason = validate_schedule_document(
                        schedule_doc
                    )
                if not schedule_ok:
                    lc_notes.append(f"recorded lifecycle incomplete: {schedule_reason}")
                    lifecycle_doc["recorded_schedule_ok"] = False
                else:
                    lifecycle_doc["recorded_schedule_ok"] = True
            (self.output_dir / "lifecycle.json").write_text(
                json.dumps(lifecycle_doc, indent=2), encoding="utf-8"
            )

            if viewer == "plot2" and self._plot2_proc is not None:
                print(
                    "Playback finished. Plot2 remains open for inspection.\n"
                    "Close the Plot2 window or press Ctrl+C to end the session.",
                    flush=True,
                )
                messages.append("waiting for operator to close Plot2")
                try:
                    while self._plot2_proc.poll() is None:
                        time.sleep(0.4)
                except KeyboardInterrupt:
                    interrupted = True
                    self._termination["reason"] = "operator_interrupt"
                    self._termination["interrupted"] = True
                    messages.append("operator interrupt after playback")

            eo = schedule_doc.get("exactly_once") or {}
            if enabled or (
                eo.get("start_slam_completed")
                and not eo.get("stop_slam_completed")
            ):
                self._estimator_enabled = True
            self._cleanup_session(
                disable_estimator=self._estimator_enabled, flush_sec=1.0
            )

            if outputs.copy_time_diag and time_diag_path.exists():
                pass
            elif (Path("/tmp/lslam_time_diag_summary.json")).exists():
                shutil.copy2("/tmp/lslam_time_diag_summary.json", time_diag_path)

            metrics = analyze(self.output_dir)
            est_rows = int(metrics.get("est_samples", 0))
            try:
                diag = json.loads(time_diag_path.read_text(encoding="utf-8"))
                consumed = int(diag.get("temporal_b3", {}).get("consumed", 0))
            except Exception:
                consumed = 0
            init_ok = consumed > 0 or est_rows > 0
            (self.output_dir / "replay_summary.json").write_text(
                json.dumps(
                    {
                        "success": player_rc == 0 and init_ok,
                        "player_exit_code": player_rc,
                        "lifecycle": lifecycle_doc,
                        "trajectory_metrics": metrics,
                        "measurements_consumed": consumed,
                    },
                    indent=2,
                ),
                encoding="utf-8",
            )

            ok = classify_replay_success(
                player_rc=player_rc,
                player_wall_s=player_wall_s,
                expected_play_s=expected_play_s,
                consumed=consumed,
                est_rows=est_rows,
            )
            if lifecycle.use_recorded_schedule and not schedule_ok:
                ok = False
                if self._termination["reason"] == "normal_completion":
                    self._termination["reason"] = "incomplete_lifecycle"
            if interrupted:
                ok = False
            self._write_termination()
            exit_code = 130 if interrupted else (0 if ok else 2)
            return ReplayResult(
                success=ok,
                exit_code=exit_code,
                output_dir=self.output_dir,
                messages=messages,
                lifecycle=lifecycle_doc,
                playback_argv=plan.bag_play_argv(),
                domain_id=playback.ros_domain_id,
                details={"trajectory_metrics": metrics},
            )
        except KeyboardInterrupt:
            interrupted = True
            self._termination["reason"] = "operator_interrupt"
            self._termination["interrupted"] = True
            messages.append("operator interrupt")
            self._cleanup_session(
                disable_estimator=self._estimator_enabled, flush_sec=0.8
            )
            domain = 0
            try:
                domain = playback_settings_from_raw(
                    load_replay_config(self.config_path, bag_override=self.bag).raw,
                    self.rate,
                    self.domain_id,
                ).ros_domain_id
            except Exception:
                pass
            self._write_termination()
            return ReplayResult(
                success=False,
                exit_code=130,
                output_dir=self.output_dir,
                messages=messages,
                domain_id=domain,
            )
        except Exception as exc:
            self._termination["reason"] = "runtime_component_failure"
            self._cleanup_session(
                disable_estimator=self._estimator_enabled, flush_sec=0.5
            )
            domain = 0
            try:
                domain = playback_settings_from_raw(
                    load_replay_config(self.config_path, bag_override=self.bag).raw,
                    self.rate,
                    self.domain_id,
                ).ros_domain_id
            except Exception:
                pass
            self._write_termination()
            return ReplayResult(
                success=False,
                exit_code=3,
                output_dir=self.output_dir,
                messages=messages + [f"ERROR: {exc}"],
                domain_id=domain,
            )
        finally:
            self._restore_sigint_handler()
            if not self._session_finalized:
                self._cleanup_session(
                    disable_estimator=self._estimator_enabled, flush_sec=0.3
                )

    def _wait_for_player(
        self, player: ManagedProcess, *, expected_min_sec: float
    ) -> tuple[int, float]:
        """Wait only on the bag player (ros2 launch parent may not reflect component lifetime)."""
        t0 = time.monotonic()
        while True:
            for proc in self._processes:
                if proc is player:
                    continue
                if proc.name in ("lifecycle_scheduler",):
                    continue
                pr = proc.poll()
                if pr is not None and pr != 0:
                    raise RuntimeError(
                        f"{proc.name} exited unexpectedly (rc={pr}) while bag still playing"
                    )
            prc = player.poll()
            elapsed = time.monotonic() - t0
            if prc is not None:
                if elapsed + 5.0 < expected_min_sec:
                    # Bounded replay may end early by design.
                    return int(prc), elapsed
                return int(prc), elapsed
            time.sleep(0.5)

    def _fail(self, messages: List[str], reason: str, domain: int) -> ReplayResult:
        messages.append(reason)
        self._termination["reason"] = "startup_failure"
        self._cleanup_session(disable_estimator=self._estimator_enabled, flush_sec=0.4)
        return ReplayResult(
            success=False,
            exit_code=2,
            output_dir=self.output_dir,
            messages=messages,
            domain_id=domain,
        )


def run_replay_main(
    bag: str,
    config: Path,
    output_dir: Path,
    rate: Optional[float],
    domain_id: Optional[int],
    viewer: Optional[str] = None,
    dataset_root: Optional[str] = None,
) -> int:
    orch = ReplayOrchestrator(
        bag, config, output_dir, rate, domain_id, viewer=viewer, dataset_root=dataset_root
    )
    try:
        result = orch.execute()
    except KeyboardInterrupt:
        orch._termination["reason"] = "operator_interrupt"
        orch._termination["interrupted"] = True
        orch._cleanup_session(disable_estimator=orch._estimator_enabled, flush_sec=0.5)
        print("Replay interrupted (Ctrl+C).", file=sys.stderr)
        print(f"ROS_DOMAIN_ID={orch.domain_id}")
        print("Verdict: FAIL (interrupted)")
        return 130
    for line in result.messages:
        print(line)
    if result.lifecycle:
        print("Lifecycle:", json.dumps(result.lifecycle, indent=2))
    print(f"ROS_DOMAIN_ID={result.domain_id}")
    if result.exit_code == 130:
        term_path = output_dir / "session_termination.json"
        if term_path.exists():
            try:
                term = json.loads(term_path.read_text(encoding="utf-8"))
                surv = term.get("survivors") or []
                dom = term.get("domain_after_cleanup") or {}
                if surv:
                    print(f"WARNING: survivor PIDs after cleanup: {surv}", file=sys.stderr)
                if dom.get("occupied"):
                    print(
                        "WARNING: ROS domain still shows replay conflicts: "
                        + ", ".join(dom.get("conflicts") or []),
                        file=sys.stderr,
                    )
            except Exception:
                pass
        print("Verdict: FAIL (interrupted)")
    else:
        print(f"Verdict: {'PASS' if result.success else 'FAIL'}")
    return result.exit_code

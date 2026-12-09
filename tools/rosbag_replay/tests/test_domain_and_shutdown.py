from __future__ import annotations

from pathlib import Path
from unittest import mock

from vslam_replay.diagnostics import FindingCollector
from vslam_replay.domain_guard import DomainOccupancy, inspect_domain_occupancy
from vslam_replay.paths import repo_root
from vslam_replay.run_replay import ReplayOrchestrator, SHUTDOWN_ORDER
from vslam_replay.validator import ValidationResult


def test_occupied_domain_is_rejected(tmp_path: Path):
    occ = DomainOccupancy(
        occupied=True,
        nodes=["/EKFslam"],
        services=["/EKFslam/enable"],
        conflicts=["/EKFslam", "/EKFslam/enable"],
    )
    cfg_path = repo_root() / "tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml"
    orch = ReplayOrchestrator(str(tmp_path / "bag"), cfg_path, tmp_path / "out", 1.0, 91)
    with mock.patch(
        "vslam_replay.run_replay.validate_dataset",
        return_value=ValidationResult(
            success=True,
            bag_uri="x",
            profile="localslam_no_velocity",
            collector=FindingCollector(),
            effective_localslam_yaml=str(tmp_path / "eff.yaml"),
            clock_summary={
                "acquisition_first_ns": 50_164_000_000,
                "acquisition_last_ns": 359_700_212_000,
            },
        ),
    ), mock.patch(
        "vslam_replay.run_replay.inspect_domain_occupancy",
        return_value=occ,
    ):
        (tmp_path / "eff.yaml").write_text(
            "/EKFslam:\n  ros__parameters:\n    Calibration_source: yaml\n",
            encoding="utf-8",
        )
        result = orch.execute()
    assert not result.success
    assert result.exit_code == 2
    assert orch._processes == []
    term = (tmp_path / "out" / "session_termination.json").read_text(encoding="utf-8")
    assert "occupied_ros_domain" in term


def test_inspect_domain_occupancy_parses_nodes():
    with mock.patch(
        "vslam_replay.domain_guard.run_ros_cli",
        side_effect=[
            (0, "/EKFslam\n/other\n"),
            (0, "/EKFslam/enable\n/foo\n"),
        ],
    ):
        occ = inspect_domain_occupancy(
            repo_root=repo_root(), env={}, timeout_sec=1.0
        )
    assert occ.occupied
    assert "/EKFslam" in occ.conflicts


def test_shutdown_order_covers_owned_roles():
    assert "localslam" in SHUTDOWN_ORDER
    assert "bag_player" in SHUTDOWN_ORDER
    assert "lifecycle_scheduler" in SHUTDOWN_ORDER
    assert SHUTDOWN_ORDER[0] == "lifecycle_scheduler"


def test_cleanup_session_is_idempotent(tmp_path: Path):
    cfg_path = repo_root() / "tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml"
    orch = ReplayOrchestrator(str(tmp_path / "bag"), cfg_path, tmp_path / "out", 1.0, 91)
    fake = mock.Mock()
    fake.name = "localslam"
    fake.pgid = 2147483646
    fake.pid = 2147483645
    orch._processes = [fake]
    orch._owned_groups = [
        {"name": "localslam", "pgid": fake.pgid, "root_pid": fake.pid}
    ]
    orch._cleanup_session(disable_estimator=False, flush_sec=0.0)
    fake.terminate.assert_called()
    assert orch._processes == []
    orch._cleanup_session(disable_estimator=False, flush_sec=0.0)
    assert fake.terminate.call_count == 1


def test_cli_restores_ignored_sigint():
    import signal
    from vslam_replay.cli import _restore_interrupt_signals

    signal.signal(signal.SIGINT, signal.SIG_IGN)
    _restore_interrupt_signals()
    assert signal.getsignal(signal.SIGINT) is not signal.SIG_IGN


def test_run_replay_main_interrupt_returns_130(tmp_path: Path):
    from vslam_replay.run_replay import run_replay_main

    cfg_path = repo_root() / "tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml"
    with mock.patch(
        "vslam_replay.run_replay.ReplayOrchestrator.execute",
        side_effect=KeyboardInterrupt,
    ):
        rc = run_replay_main(
            str(tmp_path / "bag"),
            cfg_path,
            tmp_path / "out",
            1.0,
            91,
            viewer="none",
        )
    assert rc == 130

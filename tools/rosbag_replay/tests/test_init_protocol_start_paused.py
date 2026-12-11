from __future__ import annotations

from pathlib import Path

import pytest

from vslam_replay.localslam_launch import (
    init_protocol_forces_start_paused,
    init_protocol_uses_pre_resume_reset,
    resolve_localslam_install_setup,
)


def test_force_start_paused_when_reset_at_playback_start():
    proto = {"reset_at_playback_start": True}
    assert init_protocol_forces_start_paused(proto, playback_start_acq_s=1.0)
    assert not init_protocol_forces_start_paused(proto, playback_start_acq_s=None)
    assert not init_protocol_forces_start_paused({}, playback_start_acq_s=1.0)
    assert not init_protocol_forces_start_paused(None, playback_start_acq_s=1.0)


def test_pre_resume_reset_requires_paused_init_protocol():
    proto = {"reset_at_playback_start": True}
    assert init_protocol_uses_pre_resume_reset(
        proto, start_paused=True, playback_start_acq_s=1.0
    )
    assert not init_protocol_uses_pre_resume_reset(
        proto, start_paused=False, playback_start_acq_s=1.0
    )


def test_resolve_localslam_install_setup_env(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    setup = tmp_path / "setup.bash"
    setup.write_text("# test\n", encoding="utf-8")
    monkeypatch.delenv("VSLAM_LOCALSLAM_SETUP", raising=False)
    monkeypatch.delenv("UAV_LOCALSLAM_INSTALL_SETUP", raising=False)
    monkeypatch.setenv("VSLAM_LOCALSLAM_SETUP", str(setup))
    assert resolve_localslam_install_setup(tmp_path) == setup.resolve()


def test_resolve_localslam_install_setup_missing_env(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    monkeypatch.setenv("VSLAM_LOCALSLAM_SETUP", str(tmp_path / "missing.bash"))
    with pytest.raises(FileNotFoundError):
        resolve_localslam_install_setup(tmp_path)

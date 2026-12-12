"""WSLg selection must apply to Gazebo without modifying the caller's shell."""

import os
from pathlib import Path
import subprocess
import sys
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros2_ws/src/car_bringup"))
from car_bringup import rendering


@pytest.fixture
def wslg(monkeypatch):
    monkeypatch.setenv("DISPLAY", ":0")
    for name in ("RC_GPU", "RC_RENDER_WIDTH", "vblank_mode"):
        monkeypatch.delenv(name, raising=False)
    for method in ("exists", "is_file", "is_dir"):
        monkeypatch.setattr(Path, method, lambda self: True)
    probe = Mock(return_value=subprocess.CompletedProcess([], 0, "NVIDIA RTX A2000 Laptop GPU\n"))
    monkeypatch.setattr(rendering.subprocess, "run", probe)
    return probe


def test_selects_discrete_adapter_despite_inherited_settings(wslg, monkeypatch):
    monkeypatch.setenv("MESA_D3D12_DEFAULT_ADAPTER_NAME", "Intel")
    monkeypatch.setenv("GALLIUM_DRIVER", "llvmpipe")
    monkeypatch.setenv("LIBGL_ALWAYS_SOFTWARE", "1")
    assert rendering.wslg_render_environment() == {
        "GALLIUM_DRIVER": "d3d12",
        "MESA_D3D12_DEFAULT_ADAPTER_NAME": "NVIDIA RTX A2000 Laptop GPU",
        "LIBGL_ALWAYS_SOFTWARE": "0",
        "vblank_mode": "0",
        "RC_RENDER_WIDTH": "1280",
    }
    assert os.environ["MESA_D3D12_DEFAULT_ADAPTER_NAME"] == "Intel"


@pytest.mark.parametrize("setting", ["system", "native", "no_display"])
def test_skips_unsupported_hosts_and_opt_out(wslg, monkeypatch, setting):
    if setting == "system":
        monkeypatch.setenv("RC_GPU", "system")
    elif setting == "native":
        monkeypatch.setattr(Path, "exists", lambda self: False)
    else:
        monkeypatch.delenv("DISPLAY")
    assert rendering.wslg_render_environment() == {}
    wslg.assert_not_called()


def test_manual_adapter_does_not_require_nvidia_smi(wslg, monkeypatch):
    monkeypatch.setenv("RC_GPU", "NVIDIA")
    monkeypatch.setenv("RC_RENDER_WIDTH", "0")
    monkeypatch.setenv("vblank_mode", "2")
    env = rendering.wslg_render_environment()
    assert env["MESA_D3D12_DEFAULT_ADAPTER_NAME"] == "NVIDIA"
    assert env["RC_RENDER_WIDTH"] == "0"
    assert env["vblank_mode"] == "2"
    wslg.assert_not_called()


def test_missing_probe_keeps_system_renderer(wslg):
    wslg.side_effect = FileNotFoundError()
    assert rendering.wslg_render_environment() == {}


def test_d3d12_library_lifetime_is_scoped_to_server(wslg, monkeypatch):
    monkeypatch.setenv("LD_PRELOAD", "existing.so")
    gpu = rendering.wslg_render_environment()
    server = rendering.server_environment(gpu)
    assert server["LD_PRELOAD"] == "existing.so:/usr/lib/wsl/lib/libd3d12core.so"
    assert "LD_PRELOAD" not in gpu
    assert rendering.server_environment({}) == {}
    assert os.environ["LD_PRELOAD"] == "existing.so"

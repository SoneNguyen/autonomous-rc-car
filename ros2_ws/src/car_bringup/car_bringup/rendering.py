"""Select the GPU for Gazebo processes without changing the desktop environment."""

import os
from pathlib import Path
import shutil
import subprocess


def wslg_render_environment() -> dict[str, str]:
    """Use NVIDIA through WSLg for both the sensor server and the 3D window."""
    adapter = os.environ.get("RC_GPU", "").strip()
    if adapter.lower() == "system" or not os.environ.get("DISPLAY"):
        return {}
    if not (Path("/dev/dxg").exists() and Path("/mnt/wslg").is_dir()
            and Path("/usr/lib/x86_64-linux-gnu/dri/d3d12_dri.so").is_file()):
        return {}

    if not adapter:
        try:
            devices = subprocess.run(
                [shutil.which("nvidia-smi") or "/usr/lib/wsl/lib/nvidia-smi",
                 "--query-gpu=name", "--format=csv,noheader"],
                capture_output=True, text=True, check=True, timeout=3,
            ).stdout.splitlines()
        except (OSError, subprocess.SubprocessError):
            return {}
        adapter = next((name.strip() for name in devices if name.strip()), "")
        if not adapter:
            return {}

    # D3D12 alone can pick Intel UHD on hybrid laptops. Override stale
    # software / integrated GPU settings only for the Gazebo children.
    return {
        "LIBGL_ALWAYS_SOFTWARE": "0",
        "GALLIUM_DRIVER": "d3d12",
        "MESA_D3D12_DEFAULT_ADAPTER_NAME": adapter,
        "vblank_mode": os.environ.get("vblank_mode", "0"),
        "RC_RENDER_WIDTH": os.environ.get("RC_RENDER_WIDTH", "1280"),
    }


def server_environment(gpu_env: dict[str, str]) -> dict[str, str]:
    """Keep WSL's D3D12 runtime loaded until Gazebo's sensor threads exit."""
    core = "/usr/lib/wsl/lib/libd3d12core.so"
    if gpu_env.get("GALLIUM_DRIVER") != "d3d12" or not Path(core).is_file():
        return gpu_env
    # Mesa can unload this library before the render thread runs its TLS
    # destructors. Pin it for the server process, preserving other preloads.
    preload = os.environ.get("LD_PRELOAD", "")
    return {**gpu_env, "LD_PRELOAD": f"{preload}:{core}" if preload else core}

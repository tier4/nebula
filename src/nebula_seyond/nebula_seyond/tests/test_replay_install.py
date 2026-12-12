# Copyright 2026 TIER IV, Inc.
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix


def test_replay_tool_is_installed_and_executable():
    executable = Path(get_package_prefix("nebula_seyond")) / "lib/nebula_seyond/replay_seyond_pcap"
    result = subprocess.run([str(executable), "--help"], capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stderr
    assert "--ip" in result.stdout

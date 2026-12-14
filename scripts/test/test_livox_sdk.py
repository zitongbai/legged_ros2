"""Check the optional workspace SDK without loading the driver or using hardware."""

from pathlib import Path
import subprocess

import pytest


def test_livox_sdk_keeps_bundled_logger_private():
    workspace = Path(__file__).resolve().parents[4]
    library = workspace / 'install/livox_sdk/lib/liblivox_lidar_sdk_shared.so'
    if not library.exists():
        pytest.skip('Optional Livox SDK has not been built')
    exports = subprocess.check_output(['nm', '-D', '--defined-only', str(library)], text=True)
    symbols = {line.split()[-1] for line in exports.splitlines()}
    assert {'LivoxLidarSdkInit', 'LivoxLidarSdkUninit'} <= symbols
    assert not any('spdlog' in name or '3fmt' in name for name in symbols)

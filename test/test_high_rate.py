"""Exercise the G1 recording manifest."""

from pathlib import Path
import subprocess


REAL = Path(__file__).resolve().parents[1] / 'scripts/real'


def test_manifest():
    topics = subprocess.check_output(
        ['bash', REAL / 'record_open_loop.sh', '--topics'], text=True).split()
    assert len(set(topics)) == len(topics) == 18
    assert {'/fast_lio/state', '/livox/imu', '/livox/lidar', '/anchor_pose_propagated',
            '/height_scan', '/tf_static', '/robot_description'} <= set(topics)

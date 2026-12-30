"""Verify REP-105 VIO TF chaining."""
import math

import numpy as np
import pytest

node = pytest.importorskip('humanoid_localization.node')
from humanoid_localization.fusion import quat_to_matrix, transform


def _rot_z(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def test_compute_vio_tf_chains_world_to_odom_when_leg_odometry_present():
    world_from_base = transform(_rot_z(0.5), (1.2, -0.4, 0.63))
    odom_from_base = transform(_rot_z(0.2), (0.5, 0.1, 0.63))
    parent, child, world_from_odom = node.compute_vio_tf(
        world_from_base, odom_from_base, 'world', 'odom', 'base_link')
    assert (parent, child) == ('world', 'odom')
    np.testing.assert_allclose(world_from_odom @ odom_from_base, world_from_base, atol=1e-12)


def test_compute_vio_tf_falls_back_to_world_to_base_without_odom():
    world_from_base = transform(_rot_z(-0.3), (2.0, 1.5, 0.63))
    parent, child, T = node.compute_vio_tf(
        world_from_base, None, 'world', 'odom', 'base_link')
    assert (parent, child) == ('world', 'base_link')
    np.testing.assert_allclose(T, world_from_base, atol=1e-12)

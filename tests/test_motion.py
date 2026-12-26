import numpy as np
import pytest
from localization.motion import motion, wrap_angle


def test_angle_boundary_and_periodicity():
    np.testing.assert_allclose(wrap_angle([np.pi, -np.pi, 3 * np.pi, 0]), [-np.pi, -np.pi, -np.pi, 0])
    assert abs(wrap_angle(-np.pi + .02 - (np.pi - .02)) - .04) < 1e-12


def test_straight_spin_and_circle():
    np.testing.assert_allclose(motion([0, 0, 0], [1, 1], .4)[0], [1, 0, 0], atol=1e-12)
    np.testing.assert_allclose(motion([0, 0, 0], [-.1, .1], .4)[0], [0, 0, .5], atol=1e-12)
    pose = np.zeros(3)
    for _ in range(200):
        pose = motion(pose, [.018, .022], .4)[0]
    np.testing.assert_allclose(pose, [2 * np.sin(2), 2 * (1 - np.cos(2)), 2], atol=1e-11)


@pytest.mark.parametrize('wheels', [[.1, .1], [.1, .10000001], [.07, .13], [-.1, .1], [-.2, -.15]])
def test_analytic_jacobians_against_central_differences(wheels):
    pose = np.array([1., -2., .7])
    wheels = np.array(wheels)
    _, F, G = motion(pose, wheels, .4)
    eps = 1e-6
    numeric_F = np.column_stack([
        (motion(pose + np.eye(3)[i] * eps, wheels, .4)[0]
         - motion(pose - np.eye(3)[i] * eps, wheels, .4)[0]) / (2 * eps) for i in range(3)
    ])
    numeric_G = np.column_stack([
        (motion(pose, wheels + np.eye(2)[i] * eps, .4)[0]
         - motion(pose, wheels - np.eye(2)[i] * eps, .4)[0]) / (2 * eps) for i in range(2)
    ])
    np.testing.assert_allclose(F, numeric_F, atol=1e-8)
    np.testing.assert_allclose(G, numeric_G, atol=1e-8)

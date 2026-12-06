import sys
from pathlib import Path


EXAMPLES = Path(__file__).parents[1] / "python" / "examples"
sys.path.insert(0, str(EXAMPLES))

from calibrate_gripper_limits import EndpointStatistics, endpoint_is_stable


def test_endpoint_stability_accepts_observed_encoder_noise():
    stats = EndpointStatistics(
        sample_count=72,
        median_position_rad=5.053117,
        position_p2p_rad=0.000381,
        median_velocity_rad_s=-0.011,
        max_abs_velocity_rad_s=0.033,
    )

    assert endpoint_is_stable(stats, 0.005, 0.1)


def test_endpoint_stability_rejects_position_motion():
    stats = EndpointStatistics(60, 2.5, 0.006, 0.0, 0.2)

    assert not endpoint_is_stable(stats, 0.005, 0.1)


def test_endpoint_stability_rejects_nonzero_median_velocity():
    stats = EndpointStatistics(60, 2.5, 0.001, 0.11, 0.12)

    assert not endpoint_is_stable(stats, 0.005, 0.1)

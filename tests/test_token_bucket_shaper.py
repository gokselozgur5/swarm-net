"""Unit tests for TokenBucketShaper."""

import math
import pytest

from swarm_net.token_bucket_shaper import TokenBucketShaper


def test_rejects_invalid_config_and_negative_dt() -> None:
    with pytest.raises(ValueError):
        TokenBucketShaper(0.0, 5.0)
    with pytest.raises(ValueError):
        TokenBucketShaper(10.0, math.nan)
    with pytest.raises(ValueError):
        TokenBucketShaper(10.0, math.inf)
    shaper = TokenBucketShaper(10.0, 2.0)
    with pytest.raises(ValueError):
        shaper.refill(-0.1)


def test_burst_fractional_refill_and_wait_time() -> None:
    shaper = TokenBucketShaper(10.0, 4.0)
    assert shaper.try_consume(7.5, 0.0)
    assert math.isclose(shaper.available_tokens, 2.5)
    assert not shaper.try_consume(4.0, 0.0)
    assert math.isclose(shaper.time_until_available(4.5), 0.5)
    assert shaper.try_consume(4.5, 0.5)
    assert math.isclose(shaper.refill(10.0), 10.0)
    assert math.isinf(shaper.time_until_available(12.0))

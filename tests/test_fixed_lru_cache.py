import pytest

from swarm_net.fixed_lru_cache import FixedLruCache


def test_zero_capacity_raises() -> None:
    with pytest.raises(ValueError):
        FixedLruCache(0)


def test_non_finite_capacity_rejected_and_capacity_two_still_evicts() -> None:
    with pytest.raises(ValueError, match="capacity must be finite"):
        FixedLruCache(float("nan"))
    cache: FixedLruCache[str, int] = FixedLruCache(2)
    assert cache.put("a", 1) is None
    assert cache.put("b", 2) is None
    assert cache.put("c", 3) == ("a", 1)
    assert len(cache) == 2


def test_put_get_and_lru_eviction() -> None:
    cache: FixedLruCache[str, int] = FixedLruCache(2)
    assert cache.put("a", 1) is None
    assert cache.put("b", 2) is None
    assert cache.get("a") == 1
    assert cache.put("c", 3) == ("b", 2)
    assert cache.get("b") is None
    assert cache.get("a") == 1
    assert cache.get("c") == 3
    stats = cache.stats()
    assert (stats.hits, stats.misses, stats.evictions, stats.length) == (3, 1, 1, 2)
    assert stats.hit_rate == pytest.approx(0.75)


def test_update_remove_and_clear() -> None:
    cache: FixedLruCache[int, str] = FixedLruCache(2)
    cache.put(1, "x")
    assert cache.put(1, "y") is None
    assert cache.get(1) == "y"
    assert cache.remove(1) == "y"
    assert len(cache) == 0
    cache.put(2, "z")
    cache.clear()
    assert len(cache) == 0

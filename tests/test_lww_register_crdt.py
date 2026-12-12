import pytest

from swarm_net.lww_register_crdt import LwwRegisterMap


def test_guards_reject_empty_node_id_and_key() -> None:
    with pytest.raises(ValueError):
        LwwRegisterMap(" ")
    reg: LwwRegisterMap[int] = LwwRegisterMap("n1")
    with pytest.raises(ValueError):
        reg.set("", 1, 10)
    with pytest.raises(ValueError):
        reg.delete("  ", 10)


def test_tie_breaking_and_tombstone_delete() -> None:
    a: LwwRegisterMap[str] = LwwRegisterMap("node-a")
    b: LwwRegisterMap[str] = LwwRegisterMap("node-b")
    a.set("k", "from-a", 10)
    b.set("k", "from-b", 10)
    a.merge(b)
    assert a.get("k") == "from-b"
    a.delete("k", 11)
    assert a.get("k") is None


def test_merge_is_commutative_associative_and_idempotent() -> None:
    a: LwwRegisterMap[int] = LwwRegisterMap("n1")
    b: LwwRegisterMap[int] = LwwRegisterMap("n2")
    c: LwwRegisterMap[int] = LwwRegisterMap("n3")
    a.set("x", 1, 5)
    b.set("x", 2, 5)
    c.delete("x", 6)
    c.set("y", 9, 4)

    ab: LwwRegisterMap[int] = LwwRegisterMap("ab")
    ab.merge(a)
    ab.merge(b)
    ba: LwwRegisterMap[int] = LwwRegisterMap("ba")
    ba.merge(b)
    ba.merge(a)
    assert ab.get("x") == ba.get("x")

    ab_c: LwwRegisterMap[int] = LwwRegisterMap("abc")
    ab_c.merge(ab)
    ab_c.merge(c)
    bc: LwwRegisterMap[int] = LwwRegisterMap("bc")
    bc.merge(b)
    bc.merge(c)
    a_bc: LwwRegisterMap[int] = LwwRegisterMap("a_bc")
    a_bc.merge(a)
    a_bc.merge(bc)
    assert ab_c.get("x") == a_bc.get("x")
    assert ab_c.get("y") == a_bc.get("y")

    ab_c.merge(ab_c)
    assert ab_c.get("x") is None
    assert ab_c.get("y") == 9


def test_set_rejects_non_finite_timestamp() -> None:
    reg: LwwRegisterMap[str] = LwwRegisterMap("n")
    reg.set("k", "A", 1)
    with pytest.raises(ValueError):
        reg.set("k", "B", float("nan"))
    assert reg.get("k") == "A"
    reg.set("k", "B", 2)
    assert reg.get("k") == "B"

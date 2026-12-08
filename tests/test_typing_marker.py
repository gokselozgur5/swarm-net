"""The installed model annotations must be discoverable by type checkers."""

from importlib.resources import files


def test_package_declares_inline_types() -> None:
    assert files("swarm_net").joinpath("py.typed").is_file()

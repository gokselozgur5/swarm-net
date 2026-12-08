"""Model helpers are imported from their defining module."""

import ast
import inspect

from swarm_net import models, sim


def test_sim_imports_observation_helper_from_models():
    module = ast.parse(inspect.getsource(sim))
    origins = [
        statement.module
        for statement in module.body
        if isinstance(statement, ast.ImportFrom)
        for name in statement.names
        if name.name == "_opened_number"
    ]
    assert origins == ["swarm_net.models"]
    assert sim._opened_number is models._opened_number

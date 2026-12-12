"""Unit tests for live Foxglove WebSocket server payloads and mission hook."""

import asyncio
import inspect
import io
import json
import math
import threading
import unittest
from contextlib import redirect_stdout
from http import HTTPStatus
from unittest.mock import patch

from swarm_net.foxglove_live_server import (
    SCENE_SCHEMA,
    TF_SCHEMA,
    _scene_payload,
    _tf_payload,
    apply_mission_plan,
    build_mission_state,
    main,
)
from swarm_net.llm_planner import LLMPlanner
from swarm_net.mesh import MeshNetwork
from swarm_net.models import DroneState, Vec3
from swarm_net.service_auth import (
    DEFAULT_FOXGLOVE_PORT,
    DEFAULT_LOOPBACK_HOST,
    foxglove_server_kwargs,
    resolve_service_token,
)
from swarm_net.sim import SwarmSimulation


class TestFoxgloveLiveServer(unittest.TestCase):
    def test_schemas_are_valid_json(self) -> None:
        scene = json.loads(SCENE_SCHEMA)
        tf = json.loads(TF_SCHEMA)
        self.assertIn("entities", scene["properties"])
        self.assertIn("transforms", tf["properties"])

    def test_tf_payload_world_to_map(self) -> None:
        data = json.loads(_tf_payload().decode("utf-8"))
        self.assertEqual(len(data["transforms"]), 1)
        self.assertEqual(data["transforms"][0]["parent_frame_id"], "world")
        self.assertEqual(data["transforms"][0]["child_frame_id"], "map")

    def test_scene_payload_has_eight_drones(self) -> None:
        state = build_mission_state("recon")
        data = json.loads(_scene_payload(12.0, state).decode("utf-8"))
        self.assertEqual(len(data["entities"]), 8)
        self.assertEqual(data["entities"][0]["id"], "drone-1")
        self.assertEqual(data["entities"][0]["frame_id"], "map")

    def test_mission_hook_returns_planner_state(self) -> None:
        state = build_mission_state("escort")
        self.assertEqual(state["goal"], "escort")
        self.assertIn(state["planner"], ("thor", "llm_planner"))

    def test_scene_payload_follows_simulation_step(self) -> None:
        state = build_mission_state("recon")
        sim = state["sim"]
        first = json.loads(_scene_payload(1.0, state).decode("utf-8"))
        for task in sim.tasks.values():
            task.target = type(task.target)(100.0, 100.0, 30.0)
            task.completed = False
            task.assigned_to = None
        for drone in sim.drones.values():
            drone.active_task_id = None
        dt = 0.2
        second = json.loads(_scene_payload(1.0 + dt, state).decode("utf-8"))
        speed = sim.speed_mps
        for e0, e1 in zip(first["entities"], second["entities"]):
            p0 = e0["cubes"][0]["pose"]["position"]
            p1 = e1["cubes"][0]["pose"]["position"]
            drone = sim.drones[e1["id"]]
            self.assertAlmostEqual(p1["x"], drone.position.x)
            self.assertAlmostEqual(p1["y"], drone.position.y)
            disp = math.sqrt((p1["x"] - p0["x"]) ** 2 + (p1["y"] - p0["y"]) ** 2 + (p1["z"] - p0["z"]) ** 2)
            self.assertLessEqual(disp, speed * dt + 1e-6)
        self.assertGreater(
            math.sqrt(
                (second["entities"][-1]["cubes"][0]["pose"]["position"]["x"] - first["entities"][-1]["cubes"][0]["pose"]["position"]["x"]) ** 2
                + (second["entities"][-1]["cubes"][0]["pose"]["position"]["y"] - first["entities"][-1]["cubes"][0]["pose"]["position"]["y"]) ** 2
            ),
            0.0,
        )


    def test_prompt_rebuilds_the_walking_swarm(self) -> None:
        state = build_mission_state("recon")
        plan = LLMPlanner().plan("4 drones at 30m to (100, 100)")
        apply_mission_plan(state, plan)
        sim = state["sim"]
        self.assertEqual(len(sim.drones), 4)
        self.assertEqual(len(sim.tasks), 4)
        for task in sim.tasks.values():
            self.assertAlmostEqual(task.target.z, 30.0)
            self.assertGreater(task.target.distance_to(sim.drones[task.task_id.replace("wp-", "drone-")].position), 50.0)
        _scene_payload(1.0, state)
        before = {d.drone_id: (d.position.x, d.position.y) for d in sim.drones.values()}
        _scene_payload(1.2, state)
        for drone in sim.drones.values():
            moved = math.dist(before[drone.drone_id], (drone.position.x, drone.position.y))
            self.assertLessEqual(moved, sim.speed_mps * 0.2 + 1e-6)
            self.assertGreater(moved, 0.0)

    def test_second_prompt_keeps_current_positions(self) -> None:
        state = build_mission_state("recon")
        apply_mission_plan(state, LLMPlanner().plan("4 drones at 30m to (100, 100)"))
        for drone in state["sim"].drones.values():
            drone.position = type(drone.position)(50.0, 10.0, 12.0)
        held = {d.drone_id: (d.position.x, d.position.y, d.position.z) for d in state["sim"].drones.values()}
        apply_mission_plan(state, LLMPlanner().plan("4 drones in line at 20m to (-40, 15)"))
        for drone in state["sim"].drones.values():
            self.assertEqual((drone.position.x, drone.position.y, drone.position.z), held[drone.drone_id])
            self.assertGreater(drone.position.distance_to(state["sim"].tasks[f"wp-{drone.drone_id.split('-')[1]}"].target), 1.0)

    def test_jammed_drone_stays_while_neighbor_takes_mesh_mission(self) -> None:
        mesh = MeshNetwork(comm_range=120.0, packet_loss=0.0)
        state = {
            "sim": SwarmSimulation(
                drones={
                    "drone-1": DroneState("drone-1", Vec3(0.0, 0.0, 4.0)),
                    "drone-2": DroneState("drone-2", Vec3(10.0, 0.0, 4.0)),
                },
                tasks={},
                mesh=mesh,
                speed_mps=2.0,
            )
        }
        mesh.jam("drone-2")
        apply_mission_plan(state, LLMPlanner().plan("2 drones at 30m to (100, 0)"))
        held = state["sim"].drones["drone-2"].position
        free_before = state["sim"].drones["drone-1"].position
        target = state["sim"].tasks["wp-1"].target
        state["sim"].step(0.2)
        jammed = state["sim"].drones["drone-2"].position
        free = state["sim"].drones["drone-1"].position
        self.assertEqual((jammed.x, jammed.y, jammed.z), (held.x, held.y, held.z))
        self.assertLess(free.distance_to(target), free_before.distance_to(target))

    def test_scene_and_plan_share_the_mission_lock(self) -> None:
        state = build_mission_state("recon")
        self.assertIsInstance(state.get("lock"), type(threading.Lock()))
        lock = state["lock"]
        seen: list[bool] = []

        class Watching(dict):
            def values(self):
                seen.append(lock.locked())
                return super().values()

        state["sim"].drones = Watching(state["sim"].drones)
        _scene_payload(1.0, state)
        self.assertTrue(seen)
        self.assertTrue(all(seen))
        seen.clear()
        apply_mission_plan(state, LLMPlanner().plan("4 drones at 30m to (100, 100)"))
        self.assertTrue(seen)
        self.assertTrue(all(seen))
        errors: list[BaseException] = []

        def plan_loop() -> None:
            try:
                for _ in range(8):
                    apply_mission_plan(state, LLMPlanner().plan("4 drones at 30m to (100, 0)"))
            except BaseException as exc:
                errors.append(exc)

        def scene_loop() -> None:
            try:
                for step in range(8):
                    _scene_payload(float(step), state)
            except BaseException as exc:
                errors.append(exc)

        workers = [threading.Thread(target=plan_loop), threading.Thread(target=scene_loop)]
        for worker in workers:
            worker.start()
        for worker in workers:
            worker.join(timeout=10)
        self.assertFalse(any(worker.is_alive() for worker in workers))
        self.assertFalse(errors)

    def test_main_defaults_to_loopback_bind(self) -> None:
        sig = inspect.signature(main)
        self.assertEqual(sig.parameters["host"].default, DEFAULT_LOOPBACK_HOST)

    def test_websocket_process_request_requires_bearer_token(self) -> None:
        token = resolve_service_token("ws-test-token")
        handler = foxglove_server_kwargs(token)["process_request"]

        async def run() -> tuple:
            bad = await handler("/", {})
            good = await handler("/", {"Authorization": f"Bearer {token}"})
            return bad, good

        bad, good = asyncio.run(run())
        self.assertEqual(bad[0], HTTPStatus.UNAUTHORIZED)
        self.assertIsNone(good)

    def test_preview_constructors_accept_production_options(self) -> None:
        from swarm_net.foxglove_live_server import build_foxglove_server
        from swarm_net.tui import _serve_ws

        token = "preview-token"

        async def construct():
            standalone = build_foxglove_server(DEFAULT_LOOPBACK_HOST, None, "swarm-net", token)
            terminal = build_foxglove_server(DEFAULT_LOOPBACK_HOST, None, "swarm-net-tui", token)
            return standalone, terminal

        standalone, terminal = asyncio.run(construct())
        self.assertIn("build_foxglove_server", inspect.getsource(main))
        self.assertIn("build_foxglove_server", inspect.getsource(_serve_ws))
        self.assertNotIn("**ws_kwargs", inspect.getsource(_serve_ws))
        self.assertEqual(standalone.name, "swarm-net")
        self.assertEqual(terminal.name, "swarm-net-tui")
        for server in (standalone, terminal):
            self.assertEqual(server.host, DEFAULT_LOOPBACK_HOST)
            options = server._server_kwargs
            self.assertIsNone(options["compression"])
            self.assertNotIn("compression", server.__dict__)

            async def check(handler=options["process_request"]):
                denied = await handler("/", {})
                allowed = await handler("/", {"Authorization": f"Bearer {token}"})
                return denied, allowed

            denied, allowed = asyncio.run(check())
            self.assertEqual(denied[0], HTTPStatus.UNAUTHORIZED)
            self.assertIsNone(allowed)

    def test_standalone_preview_bind_matches_the_listener(self) -> None:
        recorded: list[tuple[str, int]] = []
        class Fake:
            def __init__(self, host: str, port: int) -> None:
                self.host = host
                self.port = port

            async def __aenter__(self) -> "Fake":
                return self

            async def __aexit__(self, *_exc: object) -> bool:
                return False

            async def add_channel(self, *_args: object, **_kwargs: object) -> int:
                raise asyncio.CancelledError

        def build(host: str, port: int, _name: str, token: str | None = None) -> Fake:
            self.assertEqual(token, "test-token")
            recorded.append((host, port))
            return Fake(host, port)

        def check(host: str | None) -> None:
            recorded.clear()
            buf = io.StringIO()
            with patch("swarm_net.foxglove_live_server.build_foxglove_server", build):
                with redirect_stdout(buf):
                    with self.assertRaises(asyncio.CancelledError):
                        asyncio.run(main(token="test-token") if host is None else main(host=host, token="test-token"))
            chosen = DEFAULT_LOOPBACK_HOST if host is None else host
            self.assertEqual(recorded, [(chosen, DEFAULT_FOXGLOVE_PORT)])
            self.assertIn(f"ws://{chosen}:{DEFAULT_FOXGLOVE_PORT}", buf.getvalue())

        check(None)
        check("10.2.0.8")

    def test_standalone_cli_bind_is_loopback_unless_set(self) -> None:
        from swarm_net.foxglove_live_server import parse_args

        self.assertEqual(parse_args([]).host, DEFAULT_LOOPBACK_HOST)
        self.assertEqual(parse_args(["--host", "10.2.0.8"]).host, "10.2.0.8")

    def test_prompt_rejects_non_object_json(self) -> None:
        from email.message import Message
        from swarm_net.foxglove_live_server import _serve_prompts

        captured: list[type] = []
        with patch("swarm_net.foxglove_live_server.ThreadingHTTPServer") as srv:
            srv.side_effect = lambda _addr, cls: (captured.append(cls), srv.return_value)[1]
            _serve_prompts({}, "tok")
        handler = captured[0].__new__(captured[0])
        handler.path = "/prompt"
        hdrs = Message()
        hdrs["Authorization"] = "Bearer tok"
        hdrs["Content-Type"] = "application/json"
        handler.headers = hdrs
        handler._read_json = lambda: []
        errors: list[int] = []
        handler.send_error = lambda code, *_a: errors.append(code)
        handler.do_POST()
        self.assertEqual(errors, [400])

    def test_prompt_keeps_three_waypoints_for_one_drone(self) -> None:
        from email.message import Message
        from swarm_net.foxglove_live_server import _serve_prompts

        state = build_mission_state("recon")
        captured: list[type] = []
        with patch("swarm_net.foxglove_live_server.ThreadingHTTPServer") as srv:
            srv.side_effect = lambda _addr, cls: (captured.append(cls), srv.return_value)[1]
            _serve_prompts(state, "tok")
        handler = captured[0].__new__(captured[0])
        handler.path = "/prompt"
        hdrs = Message()
        hdrs["Authorization"] = "Bearer tok"
        hdrs["Content-Type"] = "application/json"
        handler.headers = hdrs
        handler._read_json = lambda: {"prompt": "1 drone at 4m to (2,0) then (10,0) then (20,0)"}
        sent: dict[str, int] = {}
        handler.send_response = lambda code: sent.setdefault("code", code)
        handler.send_header = lambda *_a: None
        handler.end_headers = lambda: None
        handler.wfile = io.BytesIO()
        handler.do_POST()
        body = json.loads(handler.wfile.getvalue())
        xs = [item["x"] for item in body["waypoints"]]
        self.assertEqual((sent["code"], xs), (200, [2.0, 10.0, 20.0]))
        for step in range(30):
            _scene_payload(step * 0.2, state)
        done = [task.task_id for task in state["sim"].tasks.values() if task.completed]
        self.assertEqual((sorted(state["sim"].tasks), done), (["wp-1", "wp-2", "wp-3"], ["wp-1", "wp-2"]))
        self.assertGreater(state["sim"].drones["drone-1"].position.x, 10.0)
    def test_replan_keeps_status_and_charge_until_reset(self) -> None:
        state = build_mission_state("recon")
        plan = LLMPlanner().plan("1 drone at 4m to (2,0)")
        apply_mission_plan(state, plan)
        held = state["sim"].drones["drone-1"]
        held.alive, held.battery = False, 8.0
        apply_mission_plan(state, plan)
        held = state["sim"].drones["drone-1"]
        self.assertEqual((held.alive, held.battery), (False, 8.0))
        apply_mission_plan(state, plan, reset=True)
        held = state["sim"].drones["drone-1"]
        self.assertEqual((held.alive, held.battery), (True, 100.0))
    def test_unsupported_plan_does_not_replace_the_simulation(self) -> None:
        state = build_mission_state("recon")
        sim = state["sim"]
        plan = LLMPlanner().plan("2 drones at 4m to (2,0) then (10,0) then (20,0)")
        with self.assertRaises(ValueError):
            apply_mission_plan(state, plan)
        self.assertIs(state["sim"], sim)


if __name__ == "__main__":
    unittest.main()
"""Live Foxglove WebSocket server (foxglove.websocket.v1) streaming 8-drone SceneUpdate."""

import asyncio
import json
import math
import time
from typing import Any

from foxglove_websocket.server import FoxgloveServer
from foxglove_websocket.types import ChannelId

_VEC3 = {"type": "object", "properties": {"x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number"}}}
_QUAT = {"type": "object", "properties": {"x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number"}, "w": {"type": "number"}}}
_TS = {"type": "object", "properties": {"sec": {"type": "integer"}, "nsec": {"type": "integer"}}}
_COLOR = {"type": "object", "properties": {"r": {"type": "number"}, "g": {"type": "number"}, "b": {"type": "number"}, "a": {"type": "number"}}}

SCENE_SCHEMA = json.dumps({
    "type": "object",
    "properties": {
        "deletions": {"type": "array", "items": {"type": "object"}},
        "entities": {
            "type": "array",
            "items": {
                "type": "object",
                "properties": {
                    "timestamp": _TS, "frame_id": {"type": "string"}, "id": {"type": "string"},
                    "lifetime": _TS, "frame_locked": {"type": "boolean"},
                    "cubes": {"type": "array", "items": {"type": "object", "properties": {
                        "pose": {"type": "object", "properties": {"position": _VEC3, "orientation": _QUAT}},
                        "size": _VEC3, "color": _COLOR,
                    }}},
                },
            },
        },
    },
})

TF_SCHEMA = json.dumps({
    "type": "object",
    "properties": {
        "transforms": {"type": "array", "items": {"type": "object", "properties": {
            "timestamp": _TS, "parent_frame_id": {"type": "string"}, "child_frame_id": {"type": "string"},
            "translation": _VEC3, "rotation": _QUAT,
        }}},
    },
})

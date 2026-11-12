"""Bounded, finite JSON messages shared by the simulator client and host."""

from __future__ import annotations

import base64
import json
import math
from typing import Any, BinaryIO

import numpy as np


# Initial planning contexts include mesh geometry and can exceed 64 MiB.
# TaskSuite copies this module into the worker so both ends share the bound.
MAX_MESSAGE_BYTES = 256 * 1024 * 1024


def json_measurements(value: Any) -> Any:
    """Represent unavailable and nonfinite measurements as JSON null."""
    if isinstance(value, dict):
        return {key: json_measurements(item) for key, item in value.items()}
    if isinstance(value, np.ndarray):
        return json_measurements(value.tolist())
    if isinstance(value, (list, tuple)):
        return [json_measurements(item) for item in value]
    if isinstance(value, np.generic):
        value = value.item()
    return None if isinstance(value, float) and not math.isfinite(value) else value


def encode(value: Any) -> Any:
    """Serialize numeric arrays and scalars without executable object formats."""
    if isinstance(value, np.ndarray):
        if value.dtype.kind not in "biuf" or not np.isfinite(value).all():
            raise ValueError("Only finite numeric arrays are supported")
        if value.nbytes >= 4096:
            # Camera arrays travel every control tick; binary numeric buffers avoid
            # millions of JSON numbers without introducing executable object formats.
            return {"__buffer__": base64.b64encode(value.tobytes()).decode("ascii"),
                    "dtype": value.dtype.str, "shape": list(value.shape)}
        return {"__array__": value.tolist(), "dtype": value.dtype.name}
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(f"Cannot encode {type(value).__name__}")


def decode(value: dict[str, Any]) -> Any:
    """Restore only numeric arrays from an explicit array envelope."""
    if set(value) == {"__buffer__", "dtype", "shape"}:
        dtype, shape = np.dtype(value["dtype"]), value["shape"]
        if (dtype.kind not in "biuf" or not isinstance(shape, list) or len(shape) > 32
                or any(type(size) is not int or size < 0 for size in shape)):
            raise ValueError("Invalid numeric buffer dtype or shape")
        size = math.prod(shape) * dtype.itemsize
        if (size > MAX_MESSAGE_BYTES or not isinstance(value["__buffer__"], str)
                or len(value["__buffer__"]) != 4 * ((size + 2) // 3)):
            raise ValueError("Invalid numeric buffer size")
        data = base64.b64decode(value["__buffer__"], validate=True)
        if len(data) != size:
            raise ValueError("Numeric buffer size does not match its shape")
        result = np.frombuffer(data, dtype=dtype).reshape(shape).copy()
        if not np.isfinite(result).all():
            raise ValueError("Nonfinite array values are unsupported")
        return result
    if set(value) == {"__array__", "dtype"}:
        dtype = np.dtype(value["dtype"])
        if dtype.kind not in "biuf":
            raise ValueError("Only numeric array dtypes are supported")
        result = np.asarray(value["__array__"], dtype=dtype)
        if not np.isfinite(result).all():
            raise ValueError("Nonfinite array values are unsupported")
        return result
    return value


def _finite_float(value: str) -> float:
    """Reject JSON nonfinite literals and overflowing floating point values."""
    result = float(value)
    if not math.isfinite(result):
        raise ValueError("Nonfinite JSON numbers are unsupported")
    return result


def send(stream: BinaryIO, value: Any) -> None:
    """Write one finite JSON line within the protocol byte limit."""
    data = json.dumps(value, default=encode, allow_nan=False, separators=(",", ":")).encode() + b"\n"
    if len(data) > MAX_MESSAGE_BYTES:
        raise ValueError("Protocol message exceeds the byte limit")
    stream.write(data)
    stream.flush()


def receive(stream: BinaryIO) -> Any:
    """Read one complete bounded line, rejecting disconnects and malformed numbers."""
    data = stream.readline(MAX_MESSAGE_BYTES + 1)
    if not data:
        raise EOFError("Protocol connection closed")
    if len(data) > MAX_MESSAGE_BYTES or not data.endswith(b"\n"):
        raise ValueError("Incomplete or oversized protocol message")
    return json.loads(data, object_hook=decode, parse_float=_finite_float, parse_constant=_finite_float)

"""Small versioned JSON/NumPy protocol for isolated benchmark workers.

No pickle, simulator objects, or Python-package versions cross this boundary.
This module is also imported by the Python 3.10 simulator worker.
"""

import base64
import json
import struct

import numpy as np


VERSION = 2
MAX_MESSAGE_BYTES = 128 * 1024 * 1024


def _encode(value):
    if isinstance(value, np.ndarray):
        if value.dtype.kind not in "biuf":
            raise ValueError("Only numeric arrays may cross the simulation bridge")
        array = np.ascontiguousarray(value)
        return {"__ndarray__": base64.b64encode(array.tobytes()).decode("ascii"),
                "dtype": array.dtype.str, "shape": list(array.shape)}
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError("Unsupported bridge value: " + type(value).__name__)


def _decode(value):
    if "__ndarray__" not in value:
        return value
    dtype = np.dtype(value["dtype"])
    if dtype.kind not in "biuf":
        raise ValueError("Only numeric arrays may cross the simulation bridge")
    shape = value["shape"]
    if not isinstance(shape, list) or len(shape) > 32 or any(type(n) is not int or n < 0 for n in shape):
        raise ValueError("Invalid array shape")
    data = base64.b64decode(value["__ndarray__"], validate=True)
    import math
    if math.prod(shape) * dtype.itemsize != len(data):
        raise ValueError("Array shape does not match byte length")
    return np.frombuffer(data, dtype=dtype).reshape(shape).copy()


def send(connection, payload):
    data = json.dumps({"version": VERSION, "payload": payload}, default=_encode, allow_nan=False).encode()
    if len(data) > MAX_MESSAGE_BYTES:
        raise ValueError("Simulation bridge message is too large")
    connection.sendall(struct.pack("!I", len(data)) + data)


def _read(connection, size):
    chunks = bytearray()
    while len(chunks) < size:
        part = connection.recv(size - len(chunks))
        if not part:
            raise EOFError("Simulator worker closed the connection")
        chunks.extend(part)
    return chunks


def receive(connection):
    size = struct.unpack("!I", _read(connection, 4))[0]
    if size > MAX_MESSAGE_BYTES:
        raise ValueError("Simulation bridge message is too large")
    message = json.loads(_read(connection, size), object_hook=_decode, parse_constant=_invalid_constant)
    if not isinstance(message, dict) or message.get("version") != VERSION:
        raise ValueError("Incompatible simulation bridge version")
    return message["payload"]


def _invalid_constant(value):
    raise ValueError("Non-finite JSON number: " + value)

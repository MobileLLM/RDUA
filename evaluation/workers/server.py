"""Shared synchronous worker lifecycle, independent of the simulator."""

import argparse
import importlib
import socket
import traceback

from evaluation.bridge.protocol import receive, send


def serve(connection, factory):
    environment = None
    finished = False
    try:
        while True:
            try:
                request = receive(connection)
            except EOFError:
                return
            request_id = request.get("id")
            try:
                operation = request.get("operation")
                if not isinstance(request_id, int):
                    raise ValueError("Requests require an integer id")
                if operation == "initialize" and environment is None:
                    environment = factory(request["options"], request["asset_directory"])
                    result = {
                        "resolved_config": getattr(environment, "resolved_config", None),
                        "context": environment.context,
                        "robot_description": environment.description,
                        "obstacles": environment.obstacles,
                        "observation": environment.initial,
                        "info": environment.initial_info,
                    }
                    finished = bool(environment.initial_info.get("success") or environment.initial_info.get("failure"))
                elif operation == "step" and environment is not None and not finished:
                    result = environment.step(request["action"])
                    finished = bool(result["terminated"] or result["truncated"] or
                                    result["info"].get("success") or result["info"].get("failure"))
                elif operation == "close":
                    send(connection, {"id": request_id, "status": "ok", "result": {}})
                    return
                else:
                    raise ValueError("Invalid operation for the current worker state: " + str(operation))
                send(connection, {"id": request_id, "status": "ok", "result": result})
            except Exception as exc:
                send(connection, {"id": request_id, "status": "error", "error": {
                    "type": type(exc).__name__, "message": str(exc), "traceback": traceback.format_exc(),
                }})
                return
    finally:
        try:
            if environment is not None:
                environment.close()
        finally:
            connection.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fd", type=int, required=True)
    parser.add_argument("--adapter", required=True, help="module:factory")
    args = parser.parse_args()
    module, name = args.adapter.split(":", 1)
    factory = getattr(importlib.import_module(module), name)
    serve(socket.socket(fileno=args.fd), factory)


if __name__ == "__main__":
    main()

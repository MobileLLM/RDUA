# Manipulation tools tests

The suite uses `unittest` and is grouped by the behavior under test:

- `assets/`: backend checkout protection, setup, and Gloria preprocessing.
- `backends/`: native preparation, grasping, IK, motion, and trajectory timing.
- `server/`: HTTP contracts, SAM3, worker scheduling, and GPU process transport.
- `examples/`: demo exports, orchestration, and optional viewers.

Run the suite from the repository root using the manipulation tools environment:

```bash
manipulation_tools/.venv/bin/python -m unittest discover -s manipulation_tools/tests
```

To run one group or module, keep the tests directory as the discovery root:

```bash
manipulation_tools/.venv/bin/python -m unittest discover \
    -s manipulation_tools/tests/backends -t manipulation_tools/tests
manipulation_tools/.venv/bin/python -m unittest discover \
    -s manipulation_tools/tests/server -t manipulation_tools/tests -p test_worker.py
```

Use the setup commands in the [package README](../README.md) to create the
environment. The suite requires the `server` and `test` extras. Torch-dependent
backend tests, geometry tests, and viewer tests skip when their optional
dependencies are unavailable. GPU scheduling and process transport tests use CPU
substitutes and require no GPU or model weights.

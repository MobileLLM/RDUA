# Tests

Run the repository suite from the repository root:

```bash
.venv/bin/python -m unittest discover -s tests -v
```

The suite uses `unittest`. Model and manipulation-service requests use local
doubles. Some tests exercise real BYORobotSim geometry, MuJoCo workers, local HTTP
servers, and FFmpeg recording, so the project dependencies and simulator assets
must be installed. Visualization checks skip when the optional `viser` package is
unavailable.

## Finding coverage

| Area | Modules |
| --- | --- |
| Controller contracts and agent behavior | `test_controller`, `test_vlm_controller`, `test_vlm_agents` |
| Episode lifecycle and deadlines | `test_vlm_runner` |
| Viewer events, scenes, and statistics | `test_vlm_debug`, `test_web_viewer`, `test_controller_scene`, `test_episode_statistics` |
| Public manipulation tools and service compatibility | `test_manipulation_registry`, `test_manipulation_client`, `test_manipulation_coverage`, `test_manipulation_seed` |
| Motion execution and planning | `test_motion_execution`, `test_motion_planning` |
| Learned grasps and coordinate transforms | `test_learned_grasp`, `test_grasp_geometry`, `test_libero_grasp_calibration` |
| Segmentation, projection, and perception fusion | `test_sam3`, `test_perceive`, `test_multiview` |
| Robot preparation and imported embodiments | `test_robot_preparation`, `test_mujoco_preparation`, `test_mujoco_robot_visuals`, `test_embodiment_integration` |
| Evaluation configuration, workers, and batches | `test_evaluation_runner`, `test_remote_evaluation`, `test_benchmark_bridge`, `test_eval_libero_pro`, `test_eval_robosuite`, `test_libero_data_setup` |
| Saved recordings and history browsing | `test_evaluation_logging`, `test_evaluation_batch_viewer` |
| Optional external simulator integration | `test_libero_integration`, `test_robosuite_integration` |

Shared scripted agents and observations live in `support/agents.py`. The
`ManipulationTestCase` in `support/manipulation.py` provides a fresh registry,
artifact store, queued service responses, and request-contract validation for each
test. Import fixtures from `support`, rather than importing or constructing a
different test class.

Run a focused set without starting a simulator or calling external services:

```bash
.venv/bin/python -m unittest -v \
    tests.test_manipulation_registry tests.test_motion_execution \
    tests.test_motion_planning tests.test_grasp_geometry tests.test_learned_grasp \
    tests.test_sam3 tests.test_perceive tests.test_multiview \
    tests.test_vlm_controller tests.test_vlm_agents tests.test_vlm_runner
```

## Optional checks

Set `LIBERO_PYTHON` or `ROBOSUITE_PYTHON` to the corresponding isolated worker
interpreter to enable those integration modules. The published LIBERO Pro
perturbation check also requires `LIBERO_PRO_DATA_ROOT` to point at downloaded
assets. Unconfigured integrations are reported as skips.

`smoke_libero_manipulation.py` is an explicit diagnostic using real LIBERO and GPU
manipulation services; it is excluded from automatic test discovery:

```bash
.venv/bin/python -m tests.smoke_libero_manipulation --help
```

The separate `manipulation_tools/tests/` suite covers the manipulation package and
its server/backends. Tests for the removed codesign harness, candidate viewer,
experimental controllers, and their smoke scripts have been retired. Current
episode lifecycle coverage uses `controller.simulation.run_episode`.

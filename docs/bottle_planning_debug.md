# Workstation bottle trajectory investigation

Reproduction: `throw_bottle_to_trash`, `layout01`, `style01`, seed 0,
`examples/workstation_robot/robot.yaml` and its mount. Robot geometry and task
criteria were unchanged.

The reported `hand__adapter / hand_spacer` contact is inside a fixed mounting
chain (`hand_spacer -> hand -> hand__adapter`). The old execution mesh check
only read explicit pair exclusions and treated this welded assembly as separate
bodies. Touching surfaces could therefore fail at particular waypoints because
of numerical transforms. The shared mesh checker now collapses fixed joints,
including empty intermediate mounting frames. Moving links remain checked.

A second failure was reproduced: the approximate cuRobo sphere model accepted
paths with `hand_spacer / wrist__root` mesh collisions. The controller rejected
the selected path after planning, without trying other IK branches. Native
planning now checks exported meshes while selecting direct paths and Cartesian
segments, tries the next IK branch when a candidate collides, and checks both
the full selected path and resampled commands before returning success. The
bounded cuRobo fallback remains subject to the same final mesh check. Failed
plans now include a failure reason even for ordinary joint-space requests.

The grasp schema, direct-call implementation, standard actor prompt, and stapler
example guidance allow only `learned` and `axis_aligned_box`. Removed strategies
and custom grasp-axis/contact-offset inputs are rejected; learned is the default.

## Validation

- 45 controller collision, grasp, and trajectory tests passed after the shared
  checker change; seven native planning tests and 14 service tests passed.
- An earlier broader controller/preparation/runner check passed 70 tests.
- A real GPU replay with the updated native backend accepted box candidate 10
  from the observed bottle cloud, with full path and command mesh checks enabled.
  The service/controller reproduction also accepted its 4cm pregrasp with a
  Cartesian continuation check.
- Sixteen learned candidates from the lower view and 32 from a fresh upper view
  remained infeasible in the diagnostic. Genuine mesh clearance and reachability
  failures are still rejected. This investigation verifies planning, not a
  completed pickup or disposal episode.

Development evidence is in `.cache/bottle_planning_debug/`, including the original
candidate results, native GPU inputs, and `box_native_results.json`. The separate
GPU replay used GPU 1; the already running service was not interrupted.

Restart the manipulation service and the task process to load the backend and
prompt changes. No robot cache rebuild is needed. For the existing demo config:

```sh
uv run --project manipulation_tools --extra server --extra gpu --locked \
    manipulation-server --config manipulation_tools/configs/demo.yaml
```

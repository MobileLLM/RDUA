# MuJoCo mesh setup failures

The UR5 codesign runs launched on 2026-11-11 at 00:36 Asia/Shanghai encountered
intermittent `XML Error: unknown error in attribute 'vertex'` and `'face'`
failures during environment construction. These occur before controller actions.

## Cause and reproduction

The generated robot MJCF embeds large visual meshes directly in numeric XML
attributes. The saved suite08 two-arm scene contains 29,822,840 bytes of XML;
one mesh declaration alone is approximately 11 MB. MuJoCo 3.13.0's
`mjXUtil::ReadAttrVec` checks `errno` after `StringToVector`, whose vector
allocation and shrinking also occur inside the checked region. A leftover
allocation error can therefore be reported as an XML attribute error. The exact
allocator operation setting that error has not been isolated.

Loading the exact same scene repeatedly reproduced failures without editing its
geometry: one of two loads in a single worker thread failed, and three of ten
loads across five worker threads failed. A separate traced run recorded native
`errno=12` (`ENOMEM`) on failed parses, with no failed memory syscall recorded.
Serializing all evaluations would not resolve the demonstrated single-worker
failure. Smaller synthetic mesh attributes did not reproduce it.

Upstream source inspected:

- [MuJoCo 3.13.0 XML attribute reader](https://github.com/google-deepmind/mujoco/blob/3.13.0/src/xml/xml_util.cc)
- [MuJoCo 3.13.0 numeric vector parser](https://github.com/google-deepmind/mujoco/blob/3.13.0/src/user/user_util.cc)

## Fix

`byorobotsim.mujoco_assets` converts generated inline vertex/face arrays into
MuJoCo binary MSH assets before native compilation. Both the simulator runtime
and independent planner use this preparation. Mesh names, scales, and other
attributes are preserved; identical geometry shares one binary asset. Existing
file-backed meshes and meshes with explicit normal/texture-coordinate arrays
retain their original representation.

Codesign also embeds these binary assets in its existing portable context format
and exports the shared helper into the sandbox SDK. This removes the large XML
arrays from controller messages without raising the 64 MiB protocol limit.

The affected suite08 XML shrank to 298,638 bytes, plus 6,365,476 bytes of binary
mesh assets. Twenty-five loads across five worker threads passed. Comparing the
full scene before and after conversion found identical compiled mesh vertices,
faces, transforms, geometry bounds, body masses, inertias, and inertial positions.

All 15 saved tasks across suites07–09 passed environment construction and reset
with five workers. All ten suite07/suite08 tasks also passed portable context
transfer and planner compilation. Suite09's five contexts still exceed the
64 MiB protocol limit after conversion; that separate message-size failure
remains unresolved.

Validation commands:

```sh
uv run python -m unittest discover -s tests -p 'test_coding_*.py'
```

All 76 coding tests passed. The regression suite covers geometry preservation, malformed mesh data,
concurrent loading, deduplication, and portable context materialization. The
original experiment reports and generated controllers are preserved. This
geometry fix does not establish that those controllers complete their tasks.

The subsequent [full frozen submission reevaluation](ur5-frozen-reevaluation.md)
attempted all 22 available episodes in suites06–09 with the original scoring
settings. No mesh setup failures recurred, and all videos decoded. Suite08
completed all five full-length rollouts; the other suites retained controller
or message-size errors. No tasks succeeded. Suite10 had no frozen submission.

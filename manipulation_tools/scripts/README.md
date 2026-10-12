# Setup and validation scripts

- `apply_backend_patches.py`: apply the preserved GraspGenX installation edits and
  cuRobo collision launch fix.
- `fetch_backend_assets.py`: fetch and verify pinned checkpoints and grippers.
- `validate_backends.py`: trained inference plus cuRobo IK/FK compatibility.
- `prepare_gloria_m.py`: generate the self-contained Gloria bundle and register it
  through native GraspGenX asset lookup and the local custom-gripper registry.
- `validate_gloria_m.py`: check Gloria geometry/frames, native inference, and a
  representative MuJoCo pinch/lift; optionally render a GIF.

Run these in the isolated GPU project using the commands in `../README.md` and
`../assets/grippers/gloria_m/README.md`. Generated assets and reports stay in the
configured data directory.

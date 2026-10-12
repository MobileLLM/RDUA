# Manipulation dependencies

`curobo/`, `GraspGenX/`, and `sam3/` are pinned Git submodules. Initialize them with
`git submodule update --init --recursive`, then run
`uv run --no-project python manipulation_tools/scripts/apply_backend_patches.py` from the repository
root before installation. See `../README.md` for setup and
validation. Existing sibling checkouts and their environments remain intact.

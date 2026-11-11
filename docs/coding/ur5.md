# UR5 deployments

Run an isolated coding session with the installed UR5 and keep all other run
settings at their defaults:

```bash
uv run python -m codesign.coding \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model gpt-6.1-sol --robot-kind ur5
```

The selected agent receives the
[`deploy-ur5` skill](../../codesign/coding/.skills/deploy-ur5/SKILL.md). The
host accepts only schema 7.0 `ur5-wsg` hardware and replacement of its fixed
`ee_fixed_joint` with the required tool profile. The installed six-joint arm,
geometry, inertias, gains, and limits remain fixed. One to eight instances can
share the candidate hardware, with an independent primary mount and reset pose
for each instance.

`ur5` is a fixed imported embodiment; the Franka rigid-support option and
modular hardware rules do not apply. The coding session automatically freezes
the submission and runs final scoring after the design session ends. Task
success remains an evaluation result, separate from a completed run.

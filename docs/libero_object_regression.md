# LIBERO object-task regression investigation

## Compared runs

- Earlier frozen controller: `.log/robustness-v2-sweep/libero-pro-batch/20261013T125446.174340Z-95919d19-bdf8-4f46-a7a9-78a6171aaa75`.
- Regressed batch: `.log/libero-pro-batch/20261014T052531.214422Z-eb3b5e28-4088-426e-bc8d-cd0b9e7ebecc`.
- Investigation, compact per-task timelines, replay evidence, and fresh evaluations: `.log/object-grasp-regression/`.

The earlier object-task batch records **4 successes and 6 interrupted episodes**.
The newer batch records **6 completed failures and 4 interrupted episodes**.
Counting interruptions as unsuccessful gives 40% versus 0%, but neither is a
complete, uninterrupted ten-task experiment. The spatial-only `scores.txt` in
the adjacent `20261014T045302...` batch is not the object-task result.

Both compared batches use `gpt-6.1-sol`, medium reasoning, seed 0, initial state
index 0, 300 environment steps, 20 Hz, and 256-pixel images. Their feedback gains,
speed limits, endpoint tolerances, and settling limits also match.

## Findings

### Pregrasp completion was mistaken for contact completion

A pregrasp trajectory only retracts from the contact target. Its continuation
check verifies that an approach can be planned; it does not execute the approach.
The result previously reported generic endpoint success, without identifying
that endpoint as a pregrasp or explicitly identifying the unexecuted segment.
The actor sometimes interpreted this as permission to close immediately.

Distances below use the **measured tool position and selected calibrated contact
target** in the saved tool results, rather than inference from video:

| Task | Target | Earlier first closure | Newer first closure | Newer behavior |
| --- | --- | ---: | ---: | --- |
| 0 | Cream cheese | 4.0 mm | 79.3 mm | Closed at 80 mm pregrasp; repeated open/close cycles; eventual miss |
| 1 | Alphabet soup can | 2.4 mm | 43.6 mm | Closed at 40 mm pregrasp; spent recovery budget before approach |
| 7 | Butter box | 3.0 mm | 33.1 mm | Closed at 35 mm pregrasp; later recovered and lifted, then interrupted |

The earlier run executed a contact trajectory before its first close on every
one of the nine tasks that reached closure. The newer run omitted it on three
of the seven tasks that reached closure. This is an agent sequencing failure,
not reversed gripper polarity or a missing motion inside the trajectory executor.

### Identity guidance introduced extra prerequisites and camera detours

The frozen source lacks the subsequent identity-verification paragraphs added
to both planner and actor prompts. Those paragraphs were intended to prevent
wrong-object successes, but the newer plans often escalate them into mandatory
readable-label verification. They also repeat guessed candidate appearances,
which anchors the actor on an incorrect package.

Concrete costs in the failed batch:

- Cream cheese spends 52 physical steps on viewing motions before requesting
  grasps; its earlier successful run starts grasp planning at step 0.
- BBQ sauce spends 81 physical steps on inspection/reorientation before grasp
  planning, versus step 0 in the earlier successful run. It does obtain a grasp,
  but loses the bottle during constrained transport and aborts at step 266.
- Ketchup never closes the gripper. It spends 149 steps on viewing and difficult
  orientations, then aborts with identity still unresolved.
- Salad dressing never closes before interruption at step 155.

The 256-pixel distant views make these new label-reading requirements costly.
The original instruction requests manipulating the named object, not reading
its label. Verification should use the combined visible evidence and necessary
approach views without inventing an OCR requirement.

### Not all unsuccessful reports are failed grasps

Milk stalls during pregrasp and never closes. Tomato sauce fails retention after
contact. BBQ sauce, orange juice, and butter reach lifted-object states in the
newer logs; transport failure or interruption prevents success. Chocolate pudding
is interrupted at lift start. Therefore “0% success” cannot be treated as “every
learned grasp is mechanically broken.” An explicit abort action was added after
the earlier sweep; this changes failure termination, not the benchmark predicate.

### Physical calibration and simulator behavior are intact

- `evaluation/workers/libero_pro.py` is byte-identical to the frozen source.
- Saved robot descriptions match apart from their temporary asset directory;
  the calibrated Panda transform is unchanged.
- Motion execution, trajectory resolution, and gripper command implementations
  match the frozen source before this investigation's edits.
- Logged backend/model/checkpoint/gripper version fingerprints match. These
  fingerprints do not by themselves certify all uncommitted backend source.
- Stronger isolation: replaying each earlier successful episode's exact
  normalized action sequence in the **current simulator** reproduces all four
  successes at exactly the same steps: task 0 at 162, task 4 at 197, task 5 at
  196, and task 6 at 160. Evidence is in
  `.log/object-grasp-regression/analysis/baseline_action_replays.json`.

These are action replays to isolate physics, not fresh agent successes. They
strongly rule out a physical-control/calibration regression for those episodes.
Model-side sampling and provider changes cannot be excluded by a model alias.

## Fix

- Trajectory results identify the selected grasp and whether the endpoint is a
  pregrasp, grasp contact, or placement. Pregrasp results explicitly say that
  contact has not been executed, expose the measured distance to contact, and
  provide the same reference/index's Cartesian continuation arguments. Failed
  and plan-only results do not claim contact was reached.
- The trajectory description and actor prompt require the open-gripper contact
  approach before closure. Closure still requires measured settling and lifting
  still requires observed retention.
- Identity guidance preserves the requested name and comparison against visible
  evidence, while removing mandatory label reading and guessed candidate
  descriptions from uncertain plans. Necessary approach motion is preferred
  over inspection-only detours.
- Approach guidance favors observed free space and comparing short feasible
  candidates rather than spending most of the episode on wrist reorientation.

No task-name grasp recipes, hidden object poses, success-predicate changes, or
larger step budgets are used by the controller.

## Validation protocol

The fixed selection uses `random.Random(20261014)`: can from tasks `[1, 2]`, bottle
from `[3, 5, 8]`, and the only butter-box task `[7]`. Selected tasks are **1, 8, 7**.
Seed 0 and initial-state index 0 remain fixed to the compared experiments. Failed
attempts remain in separate round directories; they are not replaced or pooled
into a claimed benchmark rate.

Round 1 retains 256-pixel images. Round 2 separately tests 512-pixel images and
the refined identity/approach guidance, still at 300 steps and medium reasoning.
Its configuration explicitly records the observation-resolution change.

Focused unit validation: 59 tests passed across manipulation execution, Panda
calibration, and agent-client behavior. New regression cases verify that successful
pregrasp, planning-only pregrasp, and incomplete pregrasp all preserve the contact
handoff correctly, including offsets and measured residual distance.

## Additional defects exposed by fresh validation

The bottle trials exposed a surface-scoring false positive: bands from a single
slanted face received opposing-surface scores as high as 0.93. Absolute normal
alignment with the jaw axis does not establish two opposing faces. The scorer
now additionally measures normal alignment with the actual displacement between
the two bands. A slanted single plane scores near zero, while real 5 mm-separated
opposing faces retain strong evidence; no arbitrary minimum object thickness or
category-specific rule is introduced. This weakness existed in the frozen source
as well and is a contributor exposed during validation, not a newly introduced
calibration regression.

Round 2's can episode reached step 197 but was aborted by an HTTP response stream
ending early (`RemoteProtocolError: incomplete chunked read`). The SDK request
retry setting did not recover a failure during iteration of the response body.
The client now retries transport failures before a final response, bounded by the
configured retry count, reusing the unchanged observation. No partial decision is
executed. Exhausted retries propagate the error; authentication, refusal, invalid
JSON, and terminal failed responses are not silently treated as success.

Unit coverage now passes 83 tests, including false opposing-surface evidence,
thin genuine opposing faces, bounded stream retries over the actual SDK's fake
HTTP transport, and selected-index preservation in batch contact handoffs.

| Round | Images | Can (1) | Bottle (8) | Butter (7) |
| --- | --- | --- | --- | --- |
| 1 | 256 | Time limit, 300 steps | Abort, 187 steps | Abort, 269 steps |
| 2 | 512 | Connection error, 197 steps | Abort, 215 steps | **Success, 193 steps** |

Round 3 includes corrected surface scoring and response-stream retries. Its fresh
results are: can reached a verified lift but slipped during placement and did not
complete; bottle succeeded in 205 steps; butter succeeded in 216 steps. The can
diagnostic shows the first selected pose was a jaw-swapped refined candidate. A
small ranking penalty now keeps an equally supported native candidate ahead of
that alternative, whose inherited model score does not include the changed wrist
and pad clearance. This is a ranking change, not an object-specific recipe.

# RGB-D coding results

Snapshot: **2026-11-17 11:29:23 Asia/Shanghai (UTC+08:00)**. Input: `rgbd`; model: `gpt-6.1-sol`; robot: `modular`; style: `style01`; final evaluation seed: `100`. Latest eligible suite/layout results: **60/60**, with full token totals for **50/60** selected results.

Batch progress at this snapshot: **60 completed, 0 running, 0 queued, 0 failed**. This is a static snapshot; ongoing runs are excluded from averages.

## Table 1. Per-workspace results

As in [result.md](result.md), each suite row averages tasks within each layout first, then gives every available layout equal weight. Each difficulty aggregate gives every available suite equal weight. The All aggregate averages the 20 suite-level rows equally; missing metric values are omitted.

| Level | Suite | Layout coverage | Success rate | Effort | Trial / task | Token / task |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Easy | `suite01-easy-1` | 3/3 | 66.67% | 25.40 | 12.50 | 3,251,503 |
| Easy | `suite02-easy-1` | 3/3 | 53.33% | 40.50 | 5.87 | 1,223,819 |
| Easy | `suite03-easy-1` | 3/3 | 16.67% | 49.98 | 6.22 | 995,515 |
| Easy | `suite04-easy-1` | 3/3 | 38.89% | 31.71 | 5.17 | 1,541,343 |
| Easy | `suite07-easy-1` | 3/3 | 83.33% | 3.63 | 18.50 | 1,967,325 |
| Easy | `suite08-easy-1` | 3/3 | 66.67% | 41.27 | 6.00 | 1,771,455 |
| Easy | `suite09-easy-1` | 3/3 | 75.00% | 8.40 | 4.00 | 771,685 |
| Easy | `suite09-easy-2` | 3/3 | 40.00% | 27.26 | 6.87 | 1,037,450 |
| Easy | `suite10-easy-1` | 3/3 | 53.33% | 8.67 | 8.87 | 1,393,043 |
| **Easy** | **Aggregate (mean)** | **27/27** | **54.88%** | **26.31** | **8.22** | **1,550,349** |
| Medium | `suite05-medium-1` | 3/3 | 0.00% | — | 6.05 | 1,094,066 |
| Medium | `suite06-medium-1` | 3/3 | 40.00% | 19.07 | 7.13 | 1,842,278 |
| Medium | `suite06-medium-2` | 3/3 | 53.33% | 21.46 | 4.53 | 2,358,200 |
| Medium | `suite07-medium-2` | 3/3 | 11.11% | 32.19 | 4.61 | 1,368,200 |
| Medium | `suite08-medium-2` | 3/3 | 0.00% | — | 9.67 | 2,198,113 |
| Medium | `suite10-medium-2` | 3/3 | 13.33% | 7.56 | 11.13 | 872,059 |
| **Medium** | **Aggregate (mean)** | **18/18** | **19.63%** | **20.07** | **7.19** | **1,622,153** |
| Hard | `suite06-hard-3` | 3/3 | 0.00% | — | 6.24 | 1,109,711 |
| Hard | `suite07-hard-3` | 3/3 | 6.67% | 83.64 | 6.80 | 1,906,874 |
| Hard | `suite08-hard-3` | 3/3 | 0.00% | — | 7.33 | 1,803,335 |
| Hard | `suite09-hard-3` | 3/3 | 0.00% | — | 9.53 | 1,695,059 |
| Hard | `suite10-hard-3` | 3/3 | 0.00% | — | 21.60 | 1,670,373 |
| **Hard** | **Aggregate (mean)** | **15/15** | **1.33%** | **83.64** | **10.30** | **1,637,071** |
| **All** | **Aggregate (mean)** | **60/60** | **30.92%** | **28.62** | **8.43** | **1,593,570** |

- **Success rate:** mean final task score (`1.0` success, `0.0` failure), including valid controller-error failures.
- **Effort:** reported `effort_efficiency`, averaged over successful tasks within each layout, then across layouts. Lower is better; layouts without successful tasks have no effort value.
- **Trial / task:** accepted design resets divided by the task count, averaged across selected layouts. Invalid candidates and unfinished trials consume resets; final scoring does not.
- **Token / task:** complete-session `total_tokens` divided by the task count, averaged only across layouts with full token totals. Shared design usage is allocated equally to tasks.
- **—** means unavailable. Missing values and pending layouts are excluded from averages, never replaced by zero. Tokens are rounded to whole tokens; other values to two decimals.

## Selection and coverage

Source: `.log/codesign/coding/<suite>/<layout-style>/<run>/result/report.json`. Require `input_type: rgbd`, model `gpt-6.1-sol`, robot kind `modular`, style `style01`, and scoring seed `100`. For each suite/layout, select the latest run-folder timestamp with a frozen submission, finalized status (`completed` or `completed_with_errors`), and a valid outcome for every expected task. Setup errors, invalid submissions, interrupted runs, and runs still scoring are excluded. Older failed RGB-D experiments and ground-truth runs are not counted. Incomplete token capture does not invalidate task outcomes; its token value stays unavailable.

Batch tracking: [manifest](../../../.log/codesign/coding/batches/20261116T170252.942278+0800-rgbd-modular-layout01-03-parallel6/manifest.json). The table below links each selected final report and shows successful tasks / evaluated tasks. Running and queued labels reflect the batch manifest at this snapshot. Token coverage counts selected layouts with full session totals.

| Level | Suite | Tasks | layout01 | layout02 | layout03 | Token coverage |
| --- | --- | ---: | --- | --- | --- | ---: |
| Easy | `suite01-easy-1` | 2 | [2/2 (100.00%)](../../../.log/codesign/coding/suite01-easy-1/L01S01/20261116T150940.010960+0800/result/report.json) | [2/2 (100.00%)](../../../.log/codesign/coding/suite01-easy-1/L02S01/20261116T161801.390788+0800/result/report.json) | [0/2 (0.00%)](../../../.log/codesign/coding/suite01-easy-1/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 3/3 |
| Easy | `suite02-easy-1` | 5 | [5/5 (100.00%)](../../../.log/codesign/coding/suite02-easy-1/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [3/5 (60.00%)](../../../.log/codesign/coding/suite02-easy-1/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite02-easy-1/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 2/3 |
| Easy | `suite03-easy-1` | 6 | [3/6 (50.00%)](../../../.log/codesign/coding/suite03-easy-1/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/6 (0.00%)](../../../.log/codesign/coding/suite03-easy-1/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/6 (0.00%)](../../../.log/codesign/coding/suite03-easy-1/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 2/3 |
| Easy | `suite04-easy-1` | 6 | [3/6 (50.00%)](../../../.log/codesign/coding/suite04-easy-1/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [4/6 (66.67%)](../../../.log/codesign/coding/suite04-easy-1/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/6 (0.00%)](../../../.log/codesign/coding/suite04-easy-1/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 3/3 |
| Easy | `suite07-easy-1` | 2 | [2/2 (100.00%)](../../../.log/codesign/coding/suite07-easy-1/L01S01/20261116T154827.363204+0800/result/report.json) | [2/2 (100.00%)](../../../.log/codesign/coding/suite07-easy-1/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [1/2 (50.00%)](../../../.log/codesign/coding/suite07-easy-1/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 3/3 |
| Easy | `suite08-easy-1` | 5 | [2/5 (40.00%)](../../../.log/codesign/coding/suite08-easy-1/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [5/5 (100.00%)](../../../.log/codesign/coding/suite08-easy-1/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [3/5 (60.00%)](../../../.log/codesign/coding/suite08-easy-1/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 3/3 |
| Easy | `suite09-easy-1` | 4 | [4/4 (100.00%)](../../../.log/codesign/coding/suite09-easy-1/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [4/4 (100.00%)](../../../.log/codesign/coding/suite09-easy-1/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [1/4 (25.00%)](../../../.log/codesign/coding/suite09-easy-1/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 3/3 |
| Easy | `suite09-easy-2` | 5 | [2/5 (40.00%)](../../../.log/codesign/coding/suite09-easy-2/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [4/5 (80.00%)](../../../.log/codesign/coding/suite09-easy-2/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite09-easy-2/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 2/3 |
| Easy | `suite10-easy-1` | 5 | [5/5 (100.00%)](../../../.log/codesign/coding/suite10-easy-1/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [3/5 (60.00%)](../../../.log/codesign/coding/suite10-easy-1/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite10-easy-1/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 3/3 |
| Medium | `suite05-medium-1` | 7 | [0/7 (0.00%)](../../../.log/codesign/coding/suite05-medium-1/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/7 (0.00%)](../../../.log/codesign/coding/suite05-medium-1/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/7 (0.00%)](../../../.log/codesign/coding/suite05-medium-1/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 3/3 |
| Medium | `suite06-medium-1` | 5 | [1/5 (20.00%)](../../../.log/codesign/coding/suite06-medium-1/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [5/5 (100.00%)](../../../.log/codesign/coding/suite06-medium-1/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite06-medium-1/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 2/3 |
| Medium | `suite06-medium-2` | 5 | [5/5 (100.00%)](../../../.log/codesign/coding/suite06-medium-2/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [3/5 (60.00%)](../../../.log/codesign/coding/suite06-medium-2/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite06-medium-2/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 2/3 |
| Medium | `suite07-medium-2` | 6 | [1/6 (16.67%)](../../../.log/codesign/coding/suite07-medium-2/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [1/6 (16.67%)](../../../.log/codesign/coding/suite07-medium-2/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/6 (0.00%)](../../../.log/codesign/coding/suite07-medium-2/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 2/3 |
| Medium | `suite08-medium-2` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite08-medium-2/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite08-medium-2/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite08-medium-2/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 2/3 |
| Medium | `suite10-medium-2` | 5 | [2/5 (40.00%)](../../../.log/codesign/coding/suite10-medium-2/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite10-medium-2/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite10-medium-2/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 2/3 |
| Hard | `suite06-hard-3` | 7 | [0/7 (0.00%)](../../../.log/codesign/coding/suite06-hard-3/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/7 (0.00%)](../../../.log/codesign/coding/suite06-hard-3/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/7 (0.00%)](../../../.log/codesign/coding/suite06-hard-3/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 3/3 |
| Hard | `suite07-hard-3` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite07-hard-3/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [1/5 (20.00%)](../../../.log/codesign/coding/suite07-hard-3/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite07-hard-3/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 2/3 |
| Hard | `suite08-hard-3` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite08-hard-3/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite08-hard-3/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite08-hard-3/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 3/3 |
| Hard | `suite09-hard-3` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite09-hard-3/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite09-hard-3/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite09-hard-3/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 2/3 |
| Hard | `suite10-hard-3` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite10-hard-3/L01S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite10-hard-3/L02S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite10-hard-3/L03S01/20261116T170252.942278+0800-rgbd-batch/result/report.json) | 3/3 |

| Layout | Completed | Running | Queued | Failed |
| --- | ---: | ---: | ---: | ---: |
| `layout01` | 20/20 | 0 | 0 | 0 |
| `layout02` | 20/20 | 0 | 0 | 0 |
| `layout03` | 20/20 | 0 | 0 | 0 |

Coverage: **60/60** suite/layout results, **50/60** with full token totals.

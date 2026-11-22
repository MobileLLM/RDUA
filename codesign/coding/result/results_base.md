# Base-controller ground-truth coding results

Snapshot: **2026-11-17 16:03:25 Asia/Shanghai (UTC+08:00)**. Input: `ground_truth`; controller API: `base` (BaseController only); model: `gpt-6.1-sol`; robot: `modular`; style: `style01`; final evaluation seed: `100`.
Latest valid suite/layout results: **60/60**. Scored outcomes: **40/300 successful**. Finalized reports: 59 completed, 1 completed with errors.

Retry batch progress: **45 completed, 0 running, 0 queued/deferred, 1 failed**; supervisor state: `completed`. Original batch failures are retried with a fresh output directory.

## Aggregate results

As in [result_rgbd.md](result_rgbd.md), each suite row averages task outcomes within a layout first, then gives every available layout equal weight. Difficulty rows give each available suite equal weight. Missing metric values are omitted.

| Level | Suite | Layout coverage | Success rate | Effort | Trial / task | Token / task |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Easy | `suite01-easy-1` | 3/3 | 33.33% | 37.20 | 17.33 | 3,078,335 |
| Easy | `suite02-easy-1` | 3/3 | 0.00% | — | 12.00 | 2,440,384 |
| Easy | `suite03-easy-1` | 3/3 | 55.56% | 37.23 | 9.67 | 1,844,301 |
| Easy | `suite04-easy-1` | 3/3 | 100.00% | 31.30 | 5.11 | 776,927 |
| Medium | `suite05-medium-1` | 3/3 | 0.00% | — | 7.95 | 1,457,053 |
| Hard | `suite06-hard-3` | 3/3 | 0.00% | — | 6.29 | 1,208,489 |
| Medium | `suite06-medium-1` | 3/3 | 0.00% | — | 8.33 | 1,387,752 |
| Medium | `suite06-medium-2` | 3/3 | 0.00% | — | 7.33 | 1,584,688 |
| Easy | `suite07-easy-1` | 3/3 | 16.67% | 0.00 | 16.33 | 1,802,672 |
| Hard | `suite07-hard-3` | 3/3 | 0.00% | — | 8.87 | 1,280,044 |
| Medium | `suite07-medium-2` | 3/3 | 0.00% | — | 5.83 | 1,073,684 |
| Easy | `suite08-easy-1` | 3/3 | 13.33% | 0.00 | 4.13 | 810,275 |
| Hard | `suite08-hard-3` | 3/3 | 0.00% | — | 4.87 | 526,397 |
| Medium | `suite08-medium-2` | 3/3 | 0.00% | — | 9.87 | 1,856,709 |
| Easy | `suite09-easy-1` | 3/3 | 33.33% | 0.01 | 5.75 | 1,375,724 |
| Easy | `suite09-easy-2` | 3/3 | 6.67% | 6.64 | 5.33 | 452,126 |
| Hard | `suite09-hard-3` | 3/3 | 0.00% | — | 7.20 | 1,293,286 |
| Easy | `suite10-easy-1` | 3/3 | 13.33% | 30.56 | 4.67 | 373,793 |
| Hard | `suite10-hard-3` | 3/3 | 0.00% | — | 5.60 | 812,555 |
| Medium | `suite10-medium-2` | 3/3 | 0.00% | — | 4.00 | 338,748 |
| **Easy** | **Aggregate (mean)** | **27/27** | **30.25%** | **17.87** | **8.93** | **1,439,393** |
| **Medium** | **Aggregate (mean)** | **18/18** | **0.00%** | **—** | **7.22** | **1,283,106** |
| **Hard** | **Aggregate (mean)** | **15/15** | **0.00%** | **—** | **6.56** | **1,024,154** |
| **All** | **Aggregate (mean)** | **60/60** | **13.61%** | **17.87** | **7.82** | **1,288,697** |

- **Success rate:** mean task score (`1.0` success, `0.0` failure), including valid controller-error failures.
- **Effort:** `effort_efficiency` averaged over successful tasks within each layout, then across layouts. Layouts without successful tasks have no effort value.
- **Trial / task:** accepted design resets divided by suite task count, averaged across selected layouts. Invalid candidates and unfinished trials consume resets; final scoring does not.
- **Token / task:** complete-session `total_tokens` divided by task count, averaged only across layouts with full token totals; shared design usage is allocated equally to tasks.
- **—** means unavailable. Missing values and pending layouts are excluded from averages, never replaced by zero. Tokens are rounded to whole tokens; other values to two decimals.

## Per-layout results

Each cell links the selected finalized report and shows successful tasks / evaluated tasks. Pending and invalid runs are shown by their retry state. The retry batch supersedes an earlier run only when it has a finalized report with valid outcomes for every episode.

| Level | Suite | Tasks | layout01 | layout02 | layout03 |
| --- | --- | ---: | --- | --- | --- |
| Easy | `suite01-easy-1` | 2 | [1/2 (50.00%)](../../../.log/codesign/coding/suite01-easy-1/L01S01/20261117T022827.372030+0800/result/report.json) | [0/2 (0.00%)](../../../.log/codesign/coding/suite01-easy-1/L02S01/20261117T024608+0800-base-ground-truth-batch/result/report.json) | [1/2 (50.00%)](../../../.log/codesign/coding/suite01-easy-1/L03S01/20261117T024608+0800-base-ground-truth-batch/result/report.json) |
| Easy | `suite02-easy-1` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite02-easy-1/L01S01/20261117T024608+0800-base-ground-truth-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite02-easy-1/L02S01/20261117T024608+0800-base-ground-truth-batch/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite02-easy-1/L03S01/20261117T024608+0800-base-ground-truth-batch/result/report.json) |
| Easy | `suite03-easy-1` | 6 | [0/6 (0.00%)](../../../.log/codesign/coding/suite03-easy-1/L01S01/20261117T024608+0800-base-ground-truth-batch/result/report.json) | [6/6 (100.00%)](../../../.log/codesign/coding/suite03-easy-1/L02S01/20261117T024608+0800-base-ground-truth-batch/result/report.json) | [4/6 (66.67%)](../../../.log/codesign/coding/suite03-easy-1/L03S01/20261117T024608+0800-base-ground-truth-batch/result/report.json) |
| Easy | `suite04-easy-1` | 6 | [6/6 (100.00%)](../../../.log/codesign/coding/suite04-easy-1/L01S01/20261117T024608+0800-base-ground-truth-batch/result/report.json) | [6/6 (100.00%)](../../../.log/codesign/coding/suite04-easy-1/L02S01/20261117T024608+0800-base-ground-truth-batch/result/report.json) | [6/6 (100.00%)](../../../.log/codesign/coding/suite04-easy-1/L03S01/20261117T024608+0800-base-ground-truth-batch/result/report.json) |
| Medium | `suite05-medium-1` | 7 | [0/7 (0.00%)](../../../.log/codesign/coding/suite05-medium-1/L01S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/7 (0.00%)](../../../.log/codesign/coding/suite05-medium-1/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/7 (0.00%)](../../../.log/codesign/coding/suite05-medium-1/L03S01/20261117T024608+0800-base-ground-truth-batch/result/report.json) |
| Hard | `suite06-hard-3` | 7 | [0/7 (0.00%)](../../../.log/codesign/coding/suite06-hard-3/L01S01/20261117T024608+0800-base-ground-truth-batch/result/report.json) | [0/7 (0.00%)](../../../.log/codesign/coding/suite06-hard-3/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/7 (0.00%)](../../../.log/codesign/coding/suite06-hard-3/L03S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) |
| Medium | `suite06-medium-1` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite06-medium-1/L01S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite06-medium-1/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite06-medium-1/L03S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) |
| Medium | `suite06-medium-2` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite06-medium-2/L01S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite06-medium-2/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite06-medium-2/L03S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) |
| Easy | `suite07-easy-1` | 2 | [0/2 (0.00%)](../../../.log/codesign/coding/suite07-easy-1/L01S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/2 (0.00%)](../../../.log/codesign/coding/suite07-easy-1/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [1/2 (50.00%)](../../../.log/codesign/coding/suite07-easy-1/L03S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) |
| Hard | `suite07-hard-3` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite07-hard-3/L01S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite07-hard-3/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite07-hard-3/L03S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) |
| Medium | `suite07-medium-2` | 6 | [0/6 (0.00%)](../../../.log/codesign/coding/suite07-medium-2/L01S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/6 (0.00%)](../../../.log/codesign/coding/suite07-medium-2/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/6 (0.00%)](../../../.log/codesign/coding/suite07-medium-2/L03S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) |
| Easy | `suite08-easy-1` | 5 | [1/5 (20.00%)](../../../.log/codesign/coding/suite08-easy-1/L01S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [1/5 (20.00%)](../../../.log/codesign/coding/suite08-easy-1/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite08-easy-1/L03S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) |
| Hard | `suite08-hard-3` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite08-hard-3/L01S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite08-hard-3/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite08-hard-3/L03S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) |
| Medium | `suite08-medium-2` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite08-medium-2/L01S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite08-medium-2/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite08-medium-2/L03S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) |
| Easy | `suite09-easy-1` | 4 | [0/4 (0.00%)](../../../.log/codesign/coding/suite09-easy-1/L01S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [2/4 (50.00%)](../../../.log/codesign/coding/suite09-easy-1/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [2/4 (50.00%)](../../../.log/codesign/coding/suite09-easy-1/L03S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) |
| Easy | `suite09-easy-2` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite09-easy-2/L01S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite09-easy-2/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [1/5 (20.00%)](../../../.log/codesign/coding/suite09-easy-2/L03S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) |
| Hard | `suite09-hard-3` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite09-hard-3/L01S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite09-hard-3/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite09-hard-3/L03S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) |
| Easy | `suite10-easy-1` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite10-easy-1/L01S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite10-easy-1/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [2/5 (40.00%)](../../../.log/codesign/coding/suite10-easy-1/L03S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) |
| Hard | `suite10-hard-3` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite10-hard-3/L01S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite10-hard-3/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite10-hard-3/L03S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) |
| Medium | `suite10-medium-2` | 5 | [0/5 (0.00%)](../../../.log/codesign/coding/suite10-medium-2/L01S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite10-medium-2/L02S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) | [0/5 (0.00%)](../../../.log/codesign/coding/suite10-medium-2/L03S01/20261117T113229+0800-base-ground-truth-retry/result/report.json) |

## Selection and coverage

Sources: original batch [manifest](../../../.log/codesign/coding/batches/20261117T024608+0800-base-ground-truth-modular-parallel5/manifest.json) and retry batch [manifest](../../../.log/codesign/coding/batches/20261117T113229+0800-base-ground-truth-retry-parallel8/manifest.json). Select only `ground_truth`, `base`, modular, `gpt-6.1-sol`, style01 reports with finalized status and valid outcomes. Interrupted runs, invalid submissions, and reports without all final outcomes are excluded.

The base-controller API exposes only the low-level `BaseController` contract to the design agent. Existing motion-controller experiment results are excluded.

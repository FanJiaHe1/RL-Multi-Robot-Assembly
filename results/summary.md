# What changed the cycle time?

[Home](../README.md) · [Model provenance](provenance.json) · [Replay input checks](../Manifests/Frozen_Invariants.json)

The team reported approximately **480 s** for the complete PPO-scheduled RoboDK assembly demonstration. The earlier **1,180 s** estimate comes from the event model. Its time base differs from the demonstration clock. Their difference cannot measure the benefit of PPO.

## Controlled comparison

All percentages below use the V1 fixed rule as 100%. Lower values correspond to shorter model cycles.

| Condition | Normalised cycle | Interpretation |
| --- | ---: | --- |
| V1 rule | 100.00% | Reference |
| V2 speed change only | 87.36% | Reference setting increased from 60% to 70% |
| V2 rule with engineering changes | 71.22% | Refined paths and tool operations at the higher setting |
| V2 MaskablePPO, best and latest | 71.22% | Matched the V2 rule |
| V2 masked DQN, best | 71.22% | Matched the V2 rule |
| V2 masked DQN, latest | 71.46%, 71.29%, 71.53% | Training seeds 7, 17 and 27 respectively |

The engineering changes reduced the model estimate by **28.78%**. With identical V2 motions the measured PPO reduction against the rule was **0%**. The original V2 PPO study evaluated the best and latest checkpoints for three training seeds across evaluation seeds 202, 203 and 204. All 18 evaluations completed with no invalid actions or safety-gate rejections. These deterministic repeats do not test robustness to disturbances.

![Recorded V2 training curves, normalised against the V1 rule](../assets/images/learning.png)

The plot reproduces the project's existing training summary. The selected seed-7 checkpoint corresponds to 3,559,168 steps. [The stored trace](../02_RoboDK_Workstation/Original_Runtime/Results/PPO_Selected_Policy.json) covers 23 tasks and 44 decisions, including 20 waits. It includes nine placements, 32 external screws and four internal coupling operations. The two table clamps belong to a separate fixture.

## Motion regression and storage

| Historical readback | Segments | Samples |
| --- | ---: | ---: |
| RA1 | 55 | 620 |
| RA2 | 61 | 657 |
| RA3 | 327 | 4,221 |
| Table | 10 | 172 |

The original path regression recorded matching sample counts and a maximum angular difference of 0° across 443 robot segments and ten table segments. The separate tray test filled 36 positions, blocked a 37th request and restored the original objects after clearing. These are prior simulation records. The repository check repeated the event-model rollouts and offline checks only.

Source tables in the authorised release include `Results/Before_After_Comparison.csv`, `Algorithm_Comparison.csv`, `Path_Regression.csv` and `Buffer_Validation.csv`. The full report, bulk episodes and repeated snapshots are excluded.


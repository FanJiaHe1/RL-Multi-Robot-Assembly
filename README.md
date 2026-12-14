# Multi-robot assembly with MaskablePPO

**University of Birmingham · MSc Robotics · Industrial Automation and Robotics · Group 14**

[中文简介](README_CN.md) · [Full demonstration (MP4)](assets/Group14_Final_EN.mp4) · [Results](results/summary.md) · [Run the scheduler](docs/installation.md)

[![Three robots assemble the stage, then the FR5 hands it to an indexed tray in the six-level buffer](assets/demo_preview/cell.gif)](assets/Group14_Final_EN.mp4)

*14-second preview from the final RoboDK recording. Open the [full film](assets/Group14_Final_EN.mp4) and use Download raw file if the player is unavailable.*

## Overview

How much of an assembly cycle can a scheduler change when three robots share one fixture? Our group designed a compact Factory-in-a-Box cell for a motorised linear–rotary stage. We compared rule-based and learned schedules, refined the motions and connected the final handover to a six-level store.

The team reported **about eight minutes** for the complete PPO-scheduled RoboDK demonstration. In the event model, PPO matched the best fixed schedule. The measurable reduction in model time came from changes to the motions and tool operations.

## Demonstration

The 3 min 03 s edit includes 2× footage and omits repeated loading. The final full-rack sequence demonstrates capacity with prepared products. It does not time 36 assembly cycles.

| Film position | What to watch |
| --- | --- |
| 00:04–00:33 | Three-arm layout, base placement, automatic screw pickup and fastening |
| 01:03–01:21 | Table tilt and the two retaining clamps at the base |
| 02:15 | FR5 releases the stage onto a tray on the blue lift |
| 02:39–02:59 | Tray return, level change and all 36 occupied positions |

![Workcell and labelled top view](assets/images/station.png)

## System architecture

```mermaid
flowchart TD
    A[Assembly task graph] --> B[Station state]
    B --> C[Action mask]
    C --> D[MaskablePPO scheduler]
    D -->|Training| E[Event model]
    E -->|Completion events and reward| B
    D -->|Evaluation| F[Selected action trace]
    F --> G[Robot motion primitives]
    G --> H[RoboDK execution]
    H --> I[FR5 handover and tray indexing]
```

The event model advances to the next completion while resources are busy. RoboDK replays the chosen sequence against cached joint paths. The scheduler never commands motor currents or joint positions.

## Reinforcement learning

The [Gymnasium environment](02_RoboDK_Workstation/Original_Runtime/RL/src/envs/assembly_env.py) represents 23 tasks with 142 observations and 29 discrete actions, including waiting. The mask checks precedence, stock, tool state, robot availability and shared zones. Each transition costs elapsed model seconds divided by 1,000. Completion adds 10 and failure deducts 100.

We compared a fixed rule, [masked DQN](02_RoboDK_Workstation/Original_Runtime/RL/src/agents/masked_dqn.py) and [MaskablePPO](02_RoboDK_Workstation/Original_Runtime/RL/src/agents/maskable_ppo.py). Only eight of the 44 decisions in the selected trace offered a choice between productive actions. This leaves limited scope for a learned policy to shorten a deterministic schedule.

[Policy comparison and training curve](results/summary.md) · [Actor–critic settings](02_RoboDK_Workstation/Original_Runtime/RL/frozen_config/ppo.yaml) · [Selected checkpoint](02_RoboDK_Workstation/Original_Runtime/RL/models/ppo_v2.pt)

## Mechanical and automation design

| Robot | Role |
| --- | --- |
| RA1 · AgileX PiPER | Positions components with a Robotiq 2F-85 |
| RA2 · FAIRINO FR5 | Uses the MG4 adaptive gripper for components and the finished stage |
| RA3 · AgileX PiPER | Collects screws and fastens the assembly |

| Motorised linear–rotary stage | Grippers and eye-in-hand camera mounts |
| --- | --- |
| ![Stage and main modules](assets/images/stage.png) | ![Two camera mount designs](assets/images/end-effectors.png) |

Component and screw feeders present stock to the arms. Two retractable clamps hold the base while the central table lifts and tilts. After assembly, the FR5 places the product directly on a supported tray at its existing release pose.

![Placement, fastening, handling and tilt](assets/images/fixture.png)

The [buffer controller](03_Buffer_Controller/simplified_buffer.py) selects a level, extracts the tray and indexes six positions. It exchanges trays only after the arm clears the zone. The store holds **six trays × six products** without a change to the saved robot paths or PPO retraining.

![Direct release, tray return and full store](assets/images/storage.png)

## Development process

[Eight-arm concept → three-arm cell → fixed rule → reinforcement learning → motion refinement → automated storage](docs/development_process.md)

The [architecture guide](docs/architecture.md) maps the original directory structure to the algorithms, trajectory generators, fixtures and simulation entry points.

## Installation

Use 64-bit Python 3.10 on Windows and an account with repository access.

```bat
git clone https://github.com/FanJiaHe1/RL-Multi-Robot-Assembly.git
cd RL-Multi-Robot-Assembly
setup.cmd
```

## Usage

```bat
run.cmd evaluate
run.cmd buffer-test
```

These commands work without the desktop simulator. For 3D playback, restore the [authorised local models](simulation/README.md), run `run.cmd preflight`, then use `demo.cmd` with a compatible, licensed RoboDK installation. See [installation and research commands](docs/installation.md) for training, resumption and the independent 36-place test.

## Limitations and future work

This is a simulation study. Clamp forces, insertion tolerances, physical cycle times and energy consumption remain unverified. Two cells fit the [static layout](assets/images/layout.png). Their operation has yet to be coordinated.

The next perception experiment would check RGB-D coverage at the jaws before testing vision–language–action policies for adaptive manipulation. Scheduling experiments could introduce delayed deliveries, vary operation durations and coordinate two cells sharing an unloading bay. See [open engineering questions](docs/known_limitations.md).

## Credits and access

Group 14 developed this coursework jointly for Industrial Automation and Robotics at the University of Birmingham. The repository records the team's engineering work. It makes no individual ownership claim. Public release requires a review of member consent, course rules and third-party rights. No redistribution licence is granted here.


# From a task graph to a stored stage

[Home](../README.md) · [Engineering history](development_process.md) · [Evidence](../results/summary.md)

The paths below retain the release layout. The [RL directory](../02_RoboDK_Workstation/Original_Runtime/RL) is the original Python import root. The [portable entry point](../portfolio.py) selects that root from its own location.

## Decision and execution boundaries

| Question | Source | Behaviour |
| --- | --- | --- |
| Which task can start? | [Task graph and action registry](../02_RoboDK_Workstation/Original_Runtime/RL/src/core) | Distinguishes tasks from alternative actions for the same task. |
| Is the cell ready? | [Safety gate](../02_RoboDK_Workstation/Original_Runtime/RL/src/core/safety_gate.py) | Checks prerequisites, stock, tool conditions and exclusive resource ownership before dispatch. |
| When can a resource be released? | [Event scheduler](../02_RoboDK_Workstation/Original_Runtime/RL/src/core/event_scheduler.py) | Tracks outstanding completions. Independent supply operations can overlap while the assembly zone remains exclusive. |
| What can the policy see? | [AssemblyEnv](../02_RoboDK_Workstation/Original_Runtime/RL/src/envs/assembly_env.py) | Encodes task status, prerequisites, pending time, position and tool classes, resource use, inventory, material readiness, progress and faults. |
| How is an action selected? | [Agents](../02_RoboDK_Workstation/Original_Runtime/RL/src/agents) | Rule policies use feasible actions. DQN masks exploration, greedy choices and its Bellman target. PPO applies the mask to the actor distribution. |
| How is state retained? | [Training and evaluation](../02_RoboDK_Workstation/Original_Runtime/RL/src/training) | Includes callbacks, atomic checkpoints, compatibility hashes, continuation and evaluation rollouts. |

The actor and critic use separate two-layer networks with 128 units per layer through sb3-contrib. The [frozen PPO config](../02_RoboDK_Workstation/Original_Runtime/RL/frozen_config/ppo.yaml) sets a 256-step rollout, batch size 64, five epochs, learning rate 0.0003, discount 1 and clipping at 0.2. At each decision the reward is −Δt/1000, with +10 on success or −100 on failure. Δt is elapsed event time.

## Motion and tooling

The [V2 implementation](../02_RoboDK_Workstation/Original_Runtime/RL/src/demo_v2) combines numerical IK, path sampling, forward kinematics, tool poses and motion timing. The planner selects motions for the trace. The profile code limits sampled velocity and acceleration. The original [station scripts](../02_RoboDK_Workstation/Original_Runtime/RL/working_stations/assembly_demo_v2_900s/source/Project/integrated_repair/scripts) include MoveJ and MoveL checks, screw feeding, fastening, collision maps and gripper operations. Frozen playback uses stored joint samples and attachment events.

The [integration script](../start_simplified_simulation.py) installs callbacks around playback for table retention, tool clearance and the FR5 handover. It compares the released policy trace, checks motion hashes and records joint readback. The [backend](../02_RoboDK_Workstation/Original_Runtime/RL/src/backends/robodk_backend.py) prepares a local station copy and checks its integrity before offline use. Reset reopens the immutable input.

## Storage sequence

![Tray extractor and engagement pin](../assets/images/lift.png)

The [direct handover controller](../03_Buffer_Controller/simplified_buffer.py) selects the next free address, positions the lift, engages a pin and draws out the whole tray. It reserves the loading zone for the FR5. Once the robot clears the zone, the product remains attached to its tray as two fingers index it. The physical slot order is 4, 5, 6, 3, 2, 1. Filling the furthest slots first keeps the receiving point accessible.

After six placements the tray returns to its level. [Inventory](../03_Buffer_Controller/buffer_inventory.py) rejects duplicate identities and occupied slots. The full flag blocks another staging request. The [state enumeration](../03_Buffer_Controller/buffer_fsm.py) records the controller vocabulary. The integrated version implements transitions in the tray methods and callbacks. The [capacity test](../04_Test_Scripts/test_simplified_capacity.py) simulates manual clearing by restoring the same objects and resetting inventory.


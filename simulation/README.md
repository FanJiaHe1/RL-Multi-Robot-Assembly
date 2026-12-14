# Local station and CAD access

[Home](../README.md) · [File hashes](local_assets.json) · [Installation](../docs/installation.md)

Ask the Group 14 project custodians for an authorised copy of `IAR_Group14_Final_Release.zip`. The SHA-256 of the inspected archive was `2aec5fa99803d0ab81269650457b6ff3b750ea5616c4131651c07a4fa6cc28ef`. Extract it separately. Use the release directory containing `RoboDK` and `01_CAD_Imported` as the source. For a sibling directory in Windows Command Prompt, run:

```bat
run.cmd restore --source "..\IAR_Group14_Final_Release"
run.cmd preflight
```

The restorer accepts only listed inputs, checks SHA-256 and refuses to overwrite a different file. It copies two stations, one PiPER URDF and 19 mesh files into ignored local paths. The first station is `RoboDK/Group14_IAR_Final.rdk`, which can be opened directly in the licensed desktop app. The replay backend uses `Group14_3Robot_Repaired.rdk` under the V2 source tree as its immutable starting point. The integration script applies the final tooling and storage logic.

With the compatible RoboDK installation on PATH, or `IAR_ROBODK_EXE` set to its executable, choose `demo.cmd` for the integrated replay or `run.cmd capacity` for the separate tray test. These launch desktop simulation. Preflight does not validate the resulting animation.

## Mechanical sources

The original package contains `CAD/Original_Buffer.STEP` and a Rev2 assembly under `02_RoboDK_Workstation/Original_Runtime/Assembly_Logic_Handover_20261115_Rev2/CAD_Native`. Keep that directory intact if authorised to use it. The main assembly is `R2_装配体1.SLDASM`. All 37 native files matched the package manifest. The recorded reference check reported no missing or external dependencies. The recorded relocated copy opened with 93 leaf instances and 95 solids. This was a file and record audit, without a new SolidWorks session.

The [buffer geometry scripts](../Generators/Buffer) use Open Cascade Python bindings (OCP) and the authorised STEP input. They are optional development tools. The released meshes are restored directly. The [motion generator](../02_RoboDK_Workstation/Original_Runtime/Generators/regenerate_trajectories.py) generates a separate candidate. It is unnecessary for evaluation or replay.

For independently licensed substitutes consult the [RoboDK library](https://robodk.com/library), [RoboDK licence agreement](https://robodk.com/license-agreement), [AgileX PiPER resources](https://github.com/agilexrobotics/piper_ros), [FAIRINO FR5](https://www.fairino.us/collaborative-robot/fairino/fr5) and [Robotiq 2F-85](https://robotiq.com/products/2f85-140-adaptive-robot-gripper). These resources do not establish redistribution rights for the exact files in the course package. Substituting geometry requires a new validation study.

## Checkpoint and motion provenance

The portable [PPO checkpoint](../02_RoboDK_Workstation/Original_Runtime/RL/models/ppo_v2.pt) came from `maskable_ppo_20261116T011836_412e3e/checkpoints/latest.pt`. Local TensorBoard paths and host metadata were removed. Constant learning-rate and clipping schedules are reconstructed from the saved scalars instead of serialised functions containing machine paths. Policy tensors and optimiser bytes were compared with the source. The original and portable hashes are [recorded separately](../results/provenance.json).

Historical output locations in scenario YAML were replaced with a neutral marker, and the frozen configuration was relocated. This changes configuration and schema fingerprints. Task graph, timing and algorithm hashes still match. The full V2 trajectory cache and its geometry modules retain their released bytes. Use the recorded seed-202 action trace as the behavioural check.


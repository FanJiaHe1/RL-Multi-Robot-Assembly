# How the cell changed

[Home](../README.md) · [Architecture](architecture.md) · [Results](../results/summary.md)

## From eight robots to three

The first concept distributed operations across eight robots. Sharing a central fixture let two handling arms and a fastening arm reach the same assembly. This reduced the arm count but made access to the central zone a scheduling constraint.

![Exploded stage](../assets/images/exploded.png)

The stage combines linear travel and a rotary table. The team estimated its assembled mass at about 2 kg. Aluminium alloy was used for the main structural parts. The motor, screw, bearings and fasteners retain their own material requirements.

## From the rule schedule to PPO

The rule baseline established precedence and resource constraints. Masked DQN and MaskablePPO then used the same action interface. A learned scheduler could change supply order and choose between precomputed routes, but had few choices once an arm owned the fixture.

## Shorter movements and a direct handover

The group increased the model speed setting, shortened approaches, removed redundant returns and refined gripping and fastening. The [trajectory generator](../02_RoboDK_Workstation/Original_Runtime/Generators/regenerate_trajectories.py) keeps candidate output separate from accepted paths. The [development scripts](../02_RoboDK_Workstation/Original_Runtime/Generators/Original_Development_Scripts) document layout and feeding work. Some historical probes need intermediate scenes outside this portfolio.

The final storage design brings the tray to the existing FR5 release point. A separate transfer arm is unnecessary. Compact retaining clamps keep the base in place as the fixture tilts. Their simulated motion provides no measurement of clamping force.

## Two cells in one enclosure

![Plan view of the proposed two-cell layout](../assets/images/layout.png)

The plan reserves unloading space and a service bay. At a planning interval of 480 s and 44 productive hours per week, the arithmetic gives 330 units per cell or 660 for two independent cells. A four-hour shift segment uses 30 of 36 slots. At this rate an empty rack fills in 4.8 hours. Extra downtime and shared labour could reduce output.


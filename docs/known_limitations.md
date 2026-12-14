# Limits of the evidence

[Home](../README.md) · [Model access](../simulation/README.md)

- **Timing.** No matched physical timing trials were available. The edited film, team-reported demonstration and discrete-event model have different clocks. The legacy scenario name ends in `900s` because it was a design target.
- **Mechanics.** Gripping, screw turns and table retention are simulated. Forces, torque, fit, repeatability, controller latency and safe operating limits need physical tests. In particular, the historical Rev2 CAD handover flagged FK10 internal fit for review. A complete reference tree does not resolve that issue.
- **Perception.** Eye-in-hand camera mounts are CAD concepts. The nominal lens-to-grasp distances of 122–123 mm fall inside the cited 170 mm minimum depth range. A different mounting distance or a separate observation pose needs testing before closed-loop manipulation.
- **Energy and layout.** Fewer arms and lighter structures could reduce energy demand. The study did not meter energy or simulate two operating cells with shared services.
- **Scope.** The packaged V2 inference path uses the released configuration and selected policy. Historical probes, earlier station variants, CAD macros and long-run experiment managers may require omitted models, software or logs. Use the documented entry points. The current packaging checks did not launch RoboDK or train a model.


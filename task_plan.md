# Task Plan: StereoNet Visualization Mismatch Investigation

## Goal
Fix the current StereoNet output mismatch by comparing the full data flow from incoming stereo pair to final vertically concatenated visualization against the reference project behavior. The user explicitly wants the logic compared without relying on ROS2 interface concerns.

## Current Phase
- Phase 1: Root cause investigation and reference comparison — in progress

## Phases
1. Root cause investigation and reference comparison
   - Trace input stereo splitting/preprocessing.
   - Trace model input packing and inference output postprocess.
   - Trace depth conversion.
   - Trace visualization rendering, grid labels, and vertical concatenation.
   - Identify concrete differences from reference behavior.
2. Design fix options
   - Propose 2-3 approaches with trade-offs.
   - Recommend one approach.
   - Get user approval before production code changes.
3. Implementation planning
   - After design approval, write detailed implementation plan.
   - Use TDD where practical, especially for visualization helpers.
4. Implementation
   - Make minimal targeted code changes.
   - Avoid ROS2-specific interface changes unless necessary.
5. Verification
   - Build or explain exact unavailable dependencies.
   - Run available tests or targeted compile checks.
   - Review changed C++ code.

## Decisions
- Do not modify production code until the user approves a design.
- Focus on image processing/data flow rather than ROS2 topic interfaces.
- Treat reference outputs and saved screenshots as behavioral evidence, but verify against code paths.

## Errors Encountered
| Error | Attempt | Resolution |
|---|---|---|
| Explore subagent returned empty/malformed API response | Initial repository pipeline search via agent | Continue with direct file reads/searches and record findings locally |

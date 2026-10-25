# Pose planning: what the literature does (2026-10-25)

Why this exists: the pose search (`poses.py`) and the slicer's torch tilt were built by measuring
failures part by part. That works, but it has no reference to say what a good method is. This note
collects the published methods and open code for the same problem, maps Soo onto them, and names
the reference ("north star") further work should follow.

## The problem in the literature's words

Soo plans a **semi-constrained Cartesian path**: every waypoint fixes the torch position and the
torch axis (5 DoF), the rotation about the axis is free. A 6-axis arm then has one redundant DoF
per waypoint ("functional redundancy", "tool-axis symmetry"). The question is how to choose it along
the whole path within joint limits, away from singularities and without collisions, and what to do
where no choice works.

## Methods and code

| Work | Setting | Method | Code |
|---|---|---|---|
| Dolgui & Pashkevich, *Manipulator motion planning for high-speed robotic laser cutting*, IJPR 47(20) 2009 | 6-axis arm, tool-axis symmetric | graph of sampled configurations per path point, dynamic programming | none |
| ROS-Industrial **Descartes** (2015-) | any arm, semi-constrained paths ("free rotation about the tool z axis") | ladder graph: IK samples per point, edges between neighbours, shortest path minimising joint motion | Apache-2.0 (C++), [descartes](https://github.com/ros-industrial-consortium/descartes); successor descartes_light |
| Malhan et al., *Generation of configuration space trajectories over semi-constrained Cartesian paths*, IEEE T-ASE 20(1) 2023 | arms, tolerances on tool DoF | iterative graph construction: sample only where needed, fewer nodes/edges, near-optimal | none found |
| Zhang, Chen, Fang, Tian, Wang, *Singularity-aware motion planning for multi-axis AM*, IEEE RA-L 6(4) 2021 | 5-axis (3 linear + 2 rotary) AM | per waypoint: IK nodes; **only colliding waypoints get k alternative orientations on a cone** around the requested normal (45 deg, widened 10 % if none is free); edges removed where the head's **swept volume** (convex hull of its two poses) hits the part or platform; Dijkstra on L1 joint change; singular region handled between anchor waypoints | BSD-3-Clause (C++), [MultiAxis_3DP_MotionPlanning](https://github.com/zhangty019/MultiAxis_3DP_MotionPlanning) |
| Chen et al., *Co-optimization of tool orientations, kinematic redundancy, and waypoint timing for robot-assisted manufacturing*, arXiv 2409.13448 (2024) | ABB 6-axis arm + 2-axis positioner, AM | starts from a graph search (IK branch and the turn about the axis), then SQP/OSQP smoothing of orientation, turn and timing; tool axis kept within a cone of gravity (20 deg, for the process) | AGPL-3.0, [ConcurrentTrajOpt](https://github.com/Yongxue-Chen/ConcurrentTrajOpt) |
| *Trajectory optimization for collision-aware redundant robotic MAAM by constrained gradient projection*, arXiv 2606.29766 (2026) | 8-DoF robotic AM | gradient projection on the self-motion manifold, SDF collision model of the growing part | not found |
| Multi-directional WAAM planners (e.g. *Integration of a multi-directional WAAM system with an automated process planning algorithm*, J. Ind. Inf. Integration 2021) | arm + positioner | decompose overhangs into sub-parts with their own build direction; adjust the torch pose where a collision remains | none |

## How Soo maps onto this

- **The pose search is the standard method.** Candidate turns per move (24, every 15 deg, in every
  A4/A6 representation) with a shortest path over the moves is Descartes' ladder graph and the
  graph stage of Zhang 2021 and Chen 2024. The two-level search (key moves, then a window) and the
  lazy as-built test are in the spirit of Malhan 2023 (build and test only what the search needs).
  Nothing in the literature suggests replacing it.
- **Lazy edge verification (2026-10-25)** follows the same idea: the search tests a pair of poses
  half way along the move; the pairs it picks are then followed at every sample the robot check
  uses, and a pair that fails is excluded and the search runs again. Together with grading the
  search's edges (a joint jump the arm would not follow costs more than a too-large weld turn; this
  part alone fixed it) it removed the Stanford bunny's last error: A6 ending a whole turn away from
  the plan after a move through the wrist singularity.
- **Missing compared with Zhang 2021:**
  1. **A cone of orientations at failing waypoints only.** Where no turn about the requested axis
     works, Zhang samples alternative axes on a cone. Soo has no axis deviation (ROADMAP "Cone
     around the requested axis"). This is the literature's answer to the lying vase's
     forearm-vs-table collisions: a local deviation where needed, not a global tilt limit.
  2. **Swept-volume edges.** Zhang tests the head's swept volume between two waypoints. Soo tests
     poses (and the as-built check samples every 5 mm), which is enough for LIN moves but not for
     a PTP, whose sweep leaves the line (below).
  3. **Singularity anchors.** Zhang interpolates through a singular region between fixed anchor
     waypoints. Soo bans states near the singularity instead; fine so far.
- **Where the literature does not help: wrist winding.** Zhang treats the rotary C axis as
  unlimited (stated as a limitation). Chen and most robotic AM work use a **positioner**, so the
  arm's wrist barely turns. For a fixed table and a leaning torch that goes round many loops, A6's
  +-350 deg is a hard limit no published planner here addresses; unwinding needs a non-working move
  where the arm may change A4/A6 by whole turns (a PTP), which Soo's KRL does not have.

## Measured for the lying vase (39 errors)

- 14 forearm-vs-table collisions, all at Z 8-48 mm with the torch at its full 45 deg.
- 14-16 joint-limit errors from A6 winding (about 95 moves have no workable pose because every way
  in needs A6 to jump 200-570 deg).
- 9 nozzle-rim clearance errors at mid height (1.5-2.0 mm where 2 mm is needed).
- **Experiment, PTP at every travel move** (scratch script, KRL unchanged): A6 errors disappear,
  but with today's 5 mm travel lift the torch sweeps through the table and fresh metal: vase
  39 -> 44, cone_out_45 0 -> 10. Unwinding only works with a safe travel height or swept-volume
  edges (Zhang) on the PTP.

## North star

1. **Method reference: Zhang et al. RA-L 2021** (BSD code to read) for the structure: graph search
   over IK nodes, alternative orientations on a cone only where a waypoint fails, swept-volume
   edge tests. **Malhan et al. T-ASE 2023** for sampling only where needed on a robot arm.
2. **Process limits come from the weld procedure, not the planner.** The cone half-angle, the
   allowed lead/lag and the steepest overhang per position are process values (QUESTIONS 5b). The
   papers' numbers (45 deg cone, 20 deg from gravity) are for extrusion, not GMAW; inclination
   changes GMAW bead width, height and penetration (e.g. *Influence of inclination of welding torch
   on weld bead during pulsed-GMAW*, Materials 2020), so no number is taken from them.
3. **Wrist winding is a cell question first.** The published systems avoid it with a positioner
   (QUESTIONS 5b). Without one, unwinding at travel needs a PTP with a travel height (QUESTIONS 5b,
   configuration change) and swept-volume tests.

## Next steps, in order

1. Ask for the weld procedure's axis tolerance; then add Zhang's cone sampling at failing moves
   (the slicer's overhang check must use the tilt actually welded).
2. If PTP travel is accepted: a travel height from the team, swept-volume tests for PTP moves in
   the search and the check, then A4/A6 may change by whole turns at travel.
3. Read Zhang's singular-region handling against Soo's bans if singularity errors come back.

Sources: [Zhang et al. 2021, arXiv 2103.00273](https://arxiv.org/abs/2103.00273) ·
[Chen et al. 2024, arXiv 2409.13448](https://arxiv.org/abs/2409.13448) ·
[arXiv 2606.29766](https://arxiv.org/abs/2606.29766) ·
[Malhan et al. 2023, IEEE T-ASE](https://ieeexplore.ieee.org/abstract/document/9709502/) ·
[Descartes alpha release](https://rosindustrial.org/news/2015/6/26/descartes-path-planner-alpha-release) ·
[Descartes semi-constrained tutorial](https://industrial-training-master.readthedocs.io/en/humble/_source/_archives/demo2/Generate-a-Semi-Constrained-Trajectory.html) ·
[Multi-directional WAAM planning](https://www.sciencedirect.com/science/article/abs/pii/S2452414X21000637) ·
[Torch inclination in pulsed GMAW](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC7321599/) ·
[Xiao & Huan, 6R robot for five-axis milling](https://link.springer.com/article/10.1007/s11740-012-0362-1)

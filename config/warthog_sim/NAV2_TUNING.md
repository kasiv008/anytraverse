# Nav2 tuning for the Warthog: MPPI and global planner

These changes fixed two problems seen in the Warthog simulator:
- The robot crawled at about 0.25 m/s.
- Goals aborted part-way.

Both Nav2 changes are in [`nav2_params.yaml`](nav2_params.yaml) and in the real-robot template
[`../warthog/nav2/nav2_params.warthog.yaml`](../warthog/nav2/nav2_params.warthog.yaml).

## 1. MPPI controller: `prune_distance` raised from 1.7 to 20.0

**Symptom:** the robot drove at about 0.25 m/s, and took about 12 s to start moving.

**Cause:** MPPI only follows the global path for `prune_distance` metres ahead of the robot. It plans
over a 5 s window (`time_steps` 75 × `model_dt` 0.0667), so its fastest choice was about
1.7 m / 5 s ≈ 0.34 m/s. It never used the 4.0 m/s limit.

**Fix:** set `prune_distance` to at least `vx_max × time_steps × model_dt`, which is 4.0 × 5.0 = 20 m.
The 50 m local costmap still holds a 20 m path.

```yaml
controller_server:
  ros__parameters:
    FollowPath:
      prune_distance: 20.0
```

**Result:** the robot starts in about 1 s and cruises at about 1.2–1.3 m/s, with peaks of 1.6–2.0 m/s.
Cruise speed is now set by the critic weights, which are still Nav2's example values.

## 2. Global planner: `SmacPlannerHybrid` replaced by `SmacPlanner2D`

**Symptom:** a goal such as `(-50, 15)` sent from the Foxglove "Send Goal" panel aborted after a
few seconds of driving. `planner_server` logged:

```
GridBased plugin failed to plan from (...) to (-50.00, 15.00): "exceeded maximum iterations"
```

**Cause:**
- Hybrid-A* plans like a car: forward-only Dubins curves with a 1 m minimum turning radius.
- It must reach the goal at the goal's exact heading.
- The panel sends `w: 1`, which means "face +x". For a goal behind the robot, that heading points
  back along the route, so the planner had to search for a turn-around loop at the end.
- That search used up the 1,000,000-iteration limit. Nav2 re-plans every second, so one failed
  re-plan aborted the whole goal.
- The costmap was empty when it failed; obstacles were not the cause.
- The final heading is never checked anyway (`goal_checker.yaw_goal_tolerance: 3.15`).

**Fix:** use the 2D planner, which ignores heading.
- The Warthog is skid-steer and can turn on the spot.
- MPPI (`motion_model: DiffDrive`) already handles how the robot actually drives.
- Clearance comes from the inflation layer: `inflation_radius` 1.1 m, which is at least the
  footprint's circumscribed radius of 1.04 m.

```yaml
planner_server:
  ros__parameters:
    GridBased:
      plugin: "nav2_smac_planner::SmacPlanner2D"
      tolerance: 0.25
      allow_unknown: true
      max_iterations: 1000000
      max_planning_time: 2.0
      cost_travel_multiplier: 2.0     # prefer more traversable (lower cost) cells
      use_final_approach_orientation: false
```

**Result:** every goal heading plans in under 0.1 s, down from up to 1.4 s or a failure.
Both test goals succeeded:
- About 58 m to `(-50, 15)` with `w: 1`, ending 0.24 m from the goal.
- The return route with a backward-facing goal heading, ending 0.22 m from the goal.

When the goal is behind the robot, it turns on the spot for a few seconds before driving off.

**Ruled out:**
- `goal_heading_mode: ALL_DIRECTION`: Jazzy's Smac doesn't have this parameter, so it is silently ignored.
- `analytic_expansion_max_length` raised to 10 m: no change in planning time.

## Related: AnyTraverse prompt

This is not a Nav2 setting, but at higher speeds it caused aborts with error 106
("Optimizer fail to compute path"):
- CLIPSeg scores the simulator's grey-blue gravel as "water" (~0.86), so the whole ground was marked
  untraversable.
- The default `INIT_PROMPT` in [`../../docker-compose.sim.yml`](../../docker-compose.sim.yml) adds
  `ground: 1.0` and lowers `water` to `-0.5`.

## Applying changes

The config is bind-mounted, so a restart picks up changes:

```bash
docker compose -f docker-compose.sim.yml up -d --force-recreate --no-deps navigation
```

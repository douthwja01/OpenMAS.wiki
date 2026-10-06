## Studies and use cases

A **use case** in this repository is a setup script: it picks agent classes, a scenario, a duration, and a figure list. A **study** is that pattern repeated across algorithms and population sizes, usually through [Monte Carlo](Monte-Carlo).

The scripts you can run today without editing are:

| Script | Use it for |
| --- | --- |
| `examples/setup_example.m` | One scene, two `agent_example` agents, `events` + `plan` + `gif`. The newcomer path. |
| `setup_example.m` (root) | The same scene with five agents, `'figures', {'all'}`, and commented blocks for every class family. |
| `setup_monte_carlo.m` (root) | The comparative batch: four planar VO algorithms, populations 2–5, three layouts. |
| `examples/setup_monte_carlo.m` | A smaller batch on `scenario_two_lines`. Fix the argument names before trusting the output folder. See [Monte Carlo](Monte-Carlo). |

The files in `studies/` record the paper experiments. Several still call function names that were renamed. Each section below says what the study was, then the call that matches the current tree.

## Papers

| Study script | Paper |
| --- | --- |
| `studies/setup_sdf2017.m` | [SDF 2017 — An interval approach to multiple UAV collision avoidance](https://ieeexplore.ieee.org/document/8126384) |
| `studies/setup_ukacc.m` | [UKACC 2018 — A comparative study of velocity obstacle approaches](https://ieeexplore.ieee.org/document/8516848) |
| `studies/setup_us18.m` | [US 2019 — Velocity obstacle approaches for multi-agent collision avoidance](https://www.worldscientific.com/doi/abs/10.1142/S2301385019400065) |
| `studies/setup_solar_system.m` | Demonstration of `earth`, `moon`, and `ISS`, not a collision-avoidance comparison. |

## Use cases in the example scripts

`setup_example.m` is a menu. Uncomment one agent line and one scenario line. The combinations that belong together:

### Learn the loop

`agent_example` or `agent_2D_test` with `scenario_concentric_ring`. No avoidance. The agents fly a nominal heading and you can read `DATA.globalTrajectories` to see the integrator.

### Planar avoidance comparison

`agent_2D_VO`, `agent_2D_RVO`, `agent_2D_HRVO`, `agent_2D_ORCA`, or `agent_2D_vectorSharing` with:

- `scenario_concentric_ring` — head-on ring. `offsetAngle` of `pi/2` is the symmetric crossing.
- `scenario_concentric_angle` — the offset meeting from SDF 2017. Default orbit in that function is 250 m and speed 18 m/s, which is the paper scale. The example scripts pass smaller orbits.
- `scenario_two_lines` — two facing lines. Agent count must be even.

Figures that match the papers: `plan`, `closest`, `separations`, `inputs`. Add `gif` for a single demonstration, not for a Monte Carlo cycle.

### Spatial avoidance

`agent_VO`, `agent_RVO`, `agent_HRVO`, `agent_vectorSharing` with `scenario_concentric_sphere` or `scenario_concentric_ring` (the ring is planar even for a 3D agent; the sphere is the 3D crossing). Use `isometric` rather than `plan` when altitude matters.

### Interval avoidance

`agent_IA` (3D) and `agent_2D_IA` (planar). Both pull in INTLAB through `agent_interval`. Add `toolboxes` and let the constructor call `IntLab()`. The SDF scenes are `scenario_concentric_angle` (offset) and `scenario_concentric_ring` (direct collision), two agents and then three.

### Formations and boids

| Agents | Scenario |
| --- | --- |
| `agent_formation_boids` | `scenario_boids_example` |
| `agent_formation`, `agent_formation_VO`, `agent_formation_RVO`, `agent_formation_HRVO` | `scenario_corridor`, `scenario_formation_split` |
| `agent_2D_formation_VO`, `agent_2D_formation_RVO`, `agent_2D_formation_HRVO`, `agent_2D_formation_ORCA` | the same corridor and split scenes, or the concentric ring |
| `quadcopter_formation`, `ARdrone_formation` | `scenario_formation_four_agents_four_obstacles` |

Pass `adjacencyMatrix` as `double(~eye(n))` unless the scenario should write it. The formation scenarios do that when the property exists and the argument is empty.

### Vehicles

`quadcopter`, `quadcopter_legacy`, `ARdrone`, `ARdrone_LQR`, `ARdrone_MPC`, `fixedWing`, `A10`, `boeing737`, `globalHawk`. Place them with `scenario_concentric_ring` or `scenario_waypoint_curve`. Figures: `isometric`, `trajectories`, `inputs`, `gif`. The LQR and MPC drones record inputs on `DATA`, which is what the `inputs` figure reads.

### Waypoint following

Any agent that uses the base `GetAgentUpdate` / `UpdateTargetWaypoint` path, with `scenario_waypoint_curve` or `scenario_waypoint_90_degrees`. The run should end at `idleTimeOut` after the last waypoint, which is earlier than `duration` if the path is short.

### Obstacles

Build `obstacle`, `obstacle_cuboid`, or `obstacle_spheroid` and pass them to `scenario_obstacle_track`, or let `scenario_formation_four_agents_four_obstacles` build the obstacles from a count. Static obstacles publish zero velocity after the first step.

### Orbit

`scenario_earth_orbit` builds `earth`, `moon`, and `ISS` itself. Duration on the order of an ISS period (about 92 minutes) with a step of a minute, as in `studies/setup_solar_system.m`. `warningDistance` of 1 m is meaningless at orbital scale. The scene is for kinematics and visualisation (`isometric`, `gif`), not for collision metrics.

### Random fields

`scenario_random`, `scenario_random_normal`, and `scenario_random_uniform` take the cell array as `objects`. Use them when you want dispersion rather than a designed conflict. Set `is3D` false for a planar draw.

## SDF 2017 — `studies/setup_sdf2017.m`

Three single runs, not a Monte Carlo. Intended timing is 20 s at `dt = 0.05`, initial speed 10, figures `isometric` and `inputs`.

| Case | Intended scene | Agents |
| --- | --- | --- |
| 1 | Offset angle | 2 interval agents |
| 2 | Head-on ring | 2 interval agents |
| 3 | Head-on ring | 3 interval agents |

The script does not run as checked in. The first test-case header is missing its comment marker, and it calls `agent_vectorSharing_interval`, `getScenario_SDF2017offsetAngle`, `getScenario_concentricRing`, and `simulation_initialise`.

Current equivalent:

```matlab
addpath('core');
addpath(genpath('objects'));
addpath('scenarios');
addpath(genpath('toolboxes'));

agentIndex = {agent_IA(), agent_IA()};

% Case 1 — offset angle
objectIndex = scenario_concentric_angle('agents', agentIndex, 'agentVelocity', 10);

% Case 2 — direct collision. Replace the line above with:
% objectIndex = scenario_concentric_ring('agents', agentIndex, 'agentVelocity', 10);

[DATA, META] = OMAS_initialise( ...
    'objects', objectIndex, ...
    'duration', 20, ...
    'dt', 0.05, ...
    'figures', {'isometric', 'inputs'});
```

For case 3, build three `agent_IA` handles and use `scenario_concentric_ring`. Use `agent_2D_IA` if you want the planar interval agent instead of the 3D one. The paper figures are the isometric view and the input time series, so the agents must record inputs on `DATA`.

## UKACC 2018 — `studies/setup_ukacc.m`

Two halves.

**Single scene.** Eight `agent_2D_RVO` agents, orbit 10 m, duration 30 s, step 0.25 s, warning distance 10 m, figures `plan`, `closest`, `inputs`, `gif`. The script calls `getScenario_UKACC_concentric` with `offsetAngle` `pi/2`. That function is `scenario_concentric_ring` now:

```matlab
objectIndex = scenario_concentric_ring( ...
    'agents', agentIndex, ...
    'agentOrbit', 10, ...
    'agentVelocity', 0, ...
    'waypointOrbit', 10, ...
    'offsetAngle', pi/2, ...
    'plot', true);
```

Commented alternatives in the same loop are `agent_2D_VO`, `agent_2D_HRVO`, `agent_2D_vectorSharing`, and the 3D VO family.

**Monte Carlo half.** Guarded by `run_monteCarlo = false`, so it returns before the batch. The intended batch is 1000 cycles, populations 2, 5, 10, and 20, algorithms `agent_2D_VO`, `agent_2D_RVO`, `agent_2D_HRVO`, and `agent_2D_RVO2`, parallel on, 120 s at 0.25 s, position sigma 0.2. `agent_2D_RVO2` is not in the tree; the current optimal-reciprocal agent is `agent_2D_ORCA`. The script also calls `getScenario_UKACC` and `evaluateCycles`. Use `scenario_concentric_ring` and `EvaluateAllCycles`, and pass one sessions-by-objects matrix as `setup_monte_carlo.m` does. The root Monte Carlo script is that batch at a smaller size (populations 2–5, 10 cycles, ORCA included).

## US 2019 — `studies/setup_us18.m`

Same single-scene timing as UKACC (8 agents, 30 s, 0.25 s, figures `plan`, `closest`, `inputs`, `gif`), but the layout is two lines. The script calls `getScenario_US_twoLines`. Use:

```matlab
objectIndex = scenario_two_lines( ...
    'agents', agentIndex, ...
    'agentVelocity', 0, ...
    'noiseFactor', 0.2, ...
    'plot', true);
```

Eight agents satisfies the even-count requirement.

The Monte Carlo half is also behind `run_monteCarlo = false`. It builds the modern sessions-by-objects matrix for `agent_2D_VO`, `agent_2D_RVO`, and `agent_2D_HRVO` at populations 2, 5, and 10, five cycles, position sigma 0.2, output under Desktop `US18_data`. The placement call inside that half is still `getScenario_UKACC` (a ring), which disagrees with the single-scene half (two lines). `examples/setup_monte_carlo.m` is the two-lines version of this batch. `setup_monte_carlo.m` at the root lets you switch ring, angle, and two-lines with `SCENARIO.case`.

## Solar system — `studies/setup_solar_system.m`

One scene, no Monte Carlo. Duration `92 * 60` seconds, step 60 seconds, `warningDistance` 1, figures requested as `{'fig', 'gif'}`. `'fig'` is ignored. The scene call `getScenario_earthOrbit` is `scenario_earth_orbit`:

```matlab
objectIndex = scenario_earth_orbit('plot', true, 'scale', 5e3);

[DATA, META] = OMAS_initialise( ...
    'objects', objectIndex, ...
    'duration', 92 * 60, ...
    'dt', 60, ...
    'figures', {'isometric', 'gif'}, ...
    'warningDistance', 1, ...
    'verbosity', 1);
```

`scale` shrinks the drawing so Earth, Moon, and the ISS fit in one view. The orbital radius of the ISS stays on the order of `435e3` m unless you override `agentOrbit`.

## What each figure is for in these studies

| Question the study asks | Figure |
| --- | --- |
| Did the agents cross or orbit? | `plan` (planar) or `isometric` (3D, orbit) |
| How close was the nearest pair? | `closest`, `separations` |
| When were collisions, warnings, waypoints? | `events` |
| What did the controller command? | `inputs` |
| What did a single run look like? | `gif` |
| Which algorithm collides more as N grows? | Monte Carlo collisions-versus-population figure, fed by `summaryData.csv` |
| Which algorithm costs more compute as N grows? | Monte Carlo mean-time figures |

Leave per-cycle figures at `{'none'}` when the study is a batch. The comparison figures are drawn once, after every session, and they do not need a GIF of each cycle.

## Suggested first experiments

1. `examples/setup_example.m` unchanged, so you can see a session folder appear.
2. In that file, replace `agent_example` with `agent_2D_RVO` and raise `duration` to 30. You should see the ring exchange sides in the plan figure.
3. Run `setup_monte_carlo.m` with `MC.cycles` set to 2 and `SCENARIO.agentNumber` set to `2` before a full batch. Confirm `summaryData.csv` has one row per cycle, then restore the populations.
4. Only after those two succeed, point a study script at the renamed scenario and agent in the sections above.

## Scenarios

A scenario function accepts objects you have already constructed, writes each object's global position, velocity, and quaternion, and usually appends waypoints. It returns one cell array ready for `OMAS_initialise`.

Coordinates are East-North-Up. `plot` true draws the initial scene before the run. `noiseFactor` adds planar Gaussian position noise (`[randn; randn; 0]`) on the layouts that support it.

All of these files live in `scenarios/`.

## The usual call

```matlab
objectIndex = scenario_concentric_ring( ...
    'agents', agentIndex, ...
    'agentOrbit', 10, ...
    'agentVelocity', 0, ...
    'waypointOrbit', 15, ...
    'offsetAngle', 0, ...
    'noiseFactor', 0.1, ...
    'plot', true);
```

`agentVelocity` is the speed written onto the initial velocity, aimed across the scene toward the opposing waypoint. `0` leaves the agents to accelerate from rest inside `main`.

## Head-on avoidance

These are the layouts used to compare VO, RVO, HRVO, ORCA, and interval agents.

| Function | What it builds | Arguments you will set |
| --- | --- | --- |
| `scenario_concentric_ring` | Agents on a ring, one waypoint opposite each agent. The default collision scenario. | `agents`, `agentOrbit` (10), `agentVelocity` (0), `offsetAngle` (0), `waypointOrbit` (defaults to the agent orbit), `waypointRadius` (0.1), `noiseFactor` (0), `plot` |
| `scenario_concentric_angle` | The SDF 2017 offset-angle case. Agents and waypoints share an angular offset so the meeting is not head-on. | `agents`, `agentOrbit` (250), `agentVelocity` (18), `angle` (pi/4), `waypointOrbit`, `waypointRadius` (0.5), `noiseFactor`, `plot` |
| `scenario_concentric_sphere` | The same opposing-waypoint idea on a sphere, for 3D agents. | `agents`, `agentOrbit` (10), `agentVelocity` (0), `offsetAngle` (0), `waypointOrbit`, `waypointRadius` (0.5), `noiseFactor`, `plot` |
| `scenario_two_lines` | Two facing lines. Agent count must be even. Line A takes the first half of the cell array, line B the second. | `agents`, `agentSeparation` (10), `agentVelocity` (0), `agentRadius` (0.5), `waypointSeparation` (12), `waypointRadius` (0.5), `padding` (2), `noiseFactor`, `plot` |

`scenario_concentric_ring` with `offsetAngle` of `pi/2` is the head-on UKACC-style ring. The old name `getScenario_UKACC_concentric` pointed at that layout.

`scenario_two_lines` is the US 2019 opposing-lines case. The old name `getScenario_US_twoLines` pointed here. The root `setup_monte_carlo.m` selects among ring, angle, and two-lines with `SCENARIO.case` equal to 1, 2, or 3.

## Waypoint following

| Function | What it builds | Arguments you will set |
| --- | --- | --- |
| `scenario_waypoint_curve` | A curve of waypoints for the agents to track in order. | `agents`, `agentVelocity` (0), `waypoints` (3), `waypointRadius` (0.1), `noiseFactor`, `plot` |
| `scenario_waypoint_90_degrees` | A right-angle waypoint change, used to show a turn rather than a crossing. | `agents`, `agentVelocity` (0), `plot` |

Waypoints created by these helpers are associated with an agent and given a priority. The agent treats the highest-priority visible waypoint as `targetWaypoint` and sets `idleStatus` when none remain. That idle flag is what lets `OMAS_initialise` stop before `duration` once `idleTimeOut` has elapsed.

## Formations and boids

Pass formation agents (`agent_formation_VO`, `agent_2D_formation_ORCA`, `quadcopter_formation`, …). If an agent has an `adjacencyMatrix` property and you pass one, the scenario writes it onto the agent. An empty matrix becomes a complete graph without self-loops, `double(~eye(n))`.

| Function | What it builds | Arguments you will set |
| --- | --- | --- |
| `scenario_boids_example` | A ring of agents plus a chain of waypoints, for `agent_formation_boids`. | `agents`, `agentOrbit` (10), `agentVelocity` (0), `offsetAngle` (0), `waypoints` (5), `waypointOrbit` (10), `waypointRadius` (0.5), `noiseFactor`, `plot` |
| `scenario_corridor` | Agents flying a corridor while holding a formation. Described in the formation study as scenario D. | `agents`, `agentVelocity` (0), `agentSpacing` (5), `waypointRadius` (1), `adjacencyMatrix`, `noiseFactor`, `plot` |
| `scenario_formation_split` | A formation that divides around an obstacle field. | `agents`, `agentVelocity` (0), `agentSpacing` (5), `waypointRadius` (1), `adjacencyMatrix`, `noiseFactor`, `plot` |
| `scenario_formation_four_obstacles` | Four obstacles around a formation. | `agents`, obstacle radius and orbit, `plot` |
| `scenario_formation_four_agents_four_obstacles` | Four agents and four obstacles on rings. Inner agents sit on `agentOrbit`, outer agents on `1.5 * agentOrbit`, obstacles on `obstacleOrbit`. | `agents`, `obstacles` (a count or a cell array), `agentOrbit`, `agentVelocity`, `obstacleOrbit`, `obstacleRadius`, `adjacencyMatrix`, `plot` |

`obstacles` may be a number. The scenario then builds that many `obstacle` objects for you.

## Obstacles and random fields

| Function | What it builds | Arguments you will set |
| --- | --- | --- |
| `scenario_obstacle_track` | Agents, a small obstacle field, and a waypoint to fly toward. | `agents`, `agentVelocity` (0), `obstacles`, `obstacleRadius` (1), `waypoints`, `waypointRadius` (0.5), `plot` |
| `scenario_random` | Random position, velocity, and heading from `scenario_builder.random`. The cell array is passed as `objects`, not `agents`. | `objects`, `velocity` (18), `positionGain` (10), `velocityGain` (1), `poseGain` (pi), `noiseFactor`, `plot` |
| `scenario_random_normal` | Normal-distributed placement. | `objects`, `is3D`, `plot` |
| `scenario_random_uniform` | Uniform placement inside a volume. Set `is3D` false for a planar draw. | `objects`, `is3D`, `plot` |

## Earth orbit

`scenario_earth_orbit` ignores the `agents` you pass and builds the scene itself:

1. `earth` at the origin.
2. `moon` on its inclined orbit.
3. `ISS` on a low orbit (`agentOrbit` default `435e3` metres).

| Argument | Default | Meaning |
| --- | --- | --- |
| `scale` | `5e3` | Display scale so the bodies are visible together. |
| `agentOrbit` | `435e3` | ISS orbital radius, metres. |
| `plot` | `false` | Draw the initial scene. |

`studies/setup_solar_system.m` is this scene with a 92-minute duration and a 60-second step. The current function name is `scenario_earth_orbit`. The script still calls `getScenario_earthOrbit`. Use the name in this table. Figure label `'fig'` in that script is not a generator label; use `plan`, `isometric`, or `gif`.

## `scenario_builder`

The wrappers above are thin. `scenario_builder` generates the point sets. Construct it with an object count, then call a generator. Each generator fills:

- `.positions` — `3 x n`
- `.velocities` — `3 x n`
- `.quaternions` — `4 x n`

Copy a column onto an object with `SetGLOBAL`, then return one cell array of every participant. `scenario_builder.plotObjectIndex(objectIndex)` draws the initial scene.

| Method | Layout |
| --- | --- |
| `planarDisk` | Concentric rings in a plane. `pointA` and `pointB` define the axis, `zeroAngle` rotates the first node, `velocity` sets the speed, `scale` pads the radius. |
| `planarRing` | A single ring. |
| `planarAngle` | A planar angular sector. Used by `scenario_concentric_angle`. |
| `regularSphere` | Nodes on a sphere. Used by `scenario_concentric_sphere`. |
| `helix` | A helical curve. |
| `line` | Even spacing along a line. Used by `scenario_two_lines`. |
| `random` | Random placement scaled by position, velocity, and pose gains. |
| `randomNormal` | Normal distribution. |
| `randomUniform` | Uniform distribution. |
| `randomSphere` | Random nodes on a sphere. |

A custom scenario is a function that builds a `scenario_builder`, writes `SetGLOBAL` on each handle, appends any `waypoint` objects, and returns the cell array. `scenarios/scenario_concentric_ring.m` is the pattern to copy.

## Retired names

Scripts under `studies/` still mention these. They are not in `scenarios/` today.

| Old call | Current equivalent |
| --- | --- |
| `getScenario_concentricRing` | `scenario_concentric_ring` |
| `getScenario_SDF2017offsetAngle` | `scenario_concentric_angle` |
| `getScenario_UKACC`, `getScenario_UKACC_concentric` | `scenario_concentric_ring` with `offsetAngle` |
| `getScenario_US_twoLines` | `scenario_two_lines` |
| `getScenario_earthOrbit` | `scenario_earth_orbit` |
| `scenario_four_cuboid_obstacles` | Build `obstacle_cuboid` objects and pass them to `scenario_obstacle_track` or `scenario_formation_four_obstacles` |
| `scenario_concentric` | `scenario_concentric_ring` or `scenario_concentric_sphere` |

## Codebase

OpenMAS is a MATLAB framework. A setup script builds objects. `OMAS_initialise` checks them, steps the world, then `OMAS_analysis` writes figures and statistics. Agent algorithms live in classes under `objects/` and are never called by name from the simulator. The simulator only calls `setup` once and `main` once per step.

## Repository layout

| Path | Role |
| --- | --- |
| `core/` | Simulator, analysis, figures, events, collision tests. Treat this as the framework. |
| `core/utils/` | Shared MATLAB utilities (`GetParameterOverrides_recursive`, rotations, projections). |
| `objects/base/` | `objectDefinition`, `agent`, `agent_2D`, `agent_3D`, `agent_tools`, `waypoint`. |
| `objects/agents/` | Concrete decision algorithms (VO, ORCA, interval, formation, boids). |
| `objects/vehicles/` | Vehicle plants (`quadcopter`, `ARdrone`, `fixedWing`, airframes). Older plants are in `vehicles/legacy/`. |
| `objects/obstacles/` | Passive bodies: generic obstacles, cuboids, spheroids, `earth`, `moon`. |
| `objects/models/` | STL meshes. A mesh is loaded when its file name matches the class or a superclass. |
| `objects/tools/` | Shared algorithm helpers: `VO_tools`, `vector_tools`, `formation_tools`, `interval_tools`. |
| `scenarios/` | Functions that place an object set in the global frame, plus `scenario_builder`. |
| `examples/` | `setup_example.m`, `setup_monte_carlo.m`, and the in-repo notes `README.md` and `agents.md`. |
| `studies/` | Longer scripts written for the SDF 2017, UKACC 2018, US 2019, and solar-system examples. Several still call retired function names. See [Studies](Studies). |
| `setup_example.m` | Root debug setup. Same idea as the example, with more agents and `'figures', {'all'}`. |
| `setup_monte_carlo.m` | Root comparative Monte Carlo over planar VO methods and three layouts. |
| `data/` | Default session output when `outputPath` is left unset. One folder per run. |
| `toolboxes/` | Optional third-party code, including INTLAB for interval agents. |

`core/OMAS_system.GetFileDependancies` adds framework paths when a simulation starts. A setup script still needs `objects` (recursively) and `scenarios` on the path before it constructs classes.

## The `OMAS_initialise` interface

Inputs are name-value pairs. Unrecognised names are ignored. Timing fields are written onto the internal `TIME` structure.

| Name | Default | Meaning |
| --- | --- | --- |
| `objects` | none | Cell array of object handles. Required. Every entry must be an object. |
| `duration` | `1000` | Length in seconds, measured from `startTime`. |
| `dt` | `0.5` | Fixed step in seconds. Must be smaller than `duration`. |
| `startTime` | `0` | First sample. The time vector is `startTime:dt:endTime`. |
| `idleTimeOut` | `1` | Extra seconds to keep running after every agent reports idle. |
| `figures` | `{'events','fig'}` | A string or a cell array of labels. `'fig'` is not a generator label; use the names on the [Figures](Figures) page. `'all'` and `'none'` are special. |
| `warningDistance` | `5` | Proximity margin in metres, measured outside the two object radii. |
| `conditionTolerance` | `1e-3` | Numeric tolerance for collision and detection tests. |
| `outputPath` | `<pwd>/data` | Directory that receives a new session folder. |
| `verbosity` | `2` | `0` quiet, `1` each step, `2` each object update. |
| `threadPool` | `false` | When `true`, agent cycles run in a `parfor` over a local pool. Forced off in Monte Carlo mode. |
| `monteCarloMode` | `false` | Writes each cycle into a uniquely named folder and disables the thread pool. Set by `OMAS_monteCarlo`, not by hand. |
| `gui` | `true` | Reserved flag. |
| `publishMode` | `false` | When `true`, figure generation also writes publication PDFs. |

`duration` must be at least `dt`. `idleTimeOut` must be zero or positive.

Before the loop, every object must have a `3x1` `position`, a `3x1` `velocity`, and a `4x1` `quaternion`. The simulator then calls `setup(localVelocity, localEuler)` with the velocity and ZYX Euler angles in that object's body frame.

Outputs:

- `DATA` — sampled trajectories, timing, and the event statistics added by analysis.
- `META` — the terminal record: time, object summaries, and `outputPath`.

## What one time step does

`OMAS_process` walks `TIME.timeVector`. At step `k`:

1. **Idle exit.** If every agent has `idleStatus` set, the loop prints a countdown and stops once `idleTimeOut` has elapsed. A scene with no agents runs to `duration`.
2. **Stamp the clock.** `currentTime` and `currentStep` are updated.
3. **Record the state.** Each object's global state is copied into `DATA.globalTrajectories` before the objects move.
4. **Integrate the world model.** `OMAS_updateGlobalStates` advances every meta object with the velocity and quaternion stored on that object:

   `position = position + velocity * dt`

   The position written inside the object is not the one that is integrated. The scene moves by the velocity `main` published on the previous step.
5. **Separations and events.** Pairwise separations, warnings, collisions, and detections are evaluated. New and cleared conditions become `eventDefinition` records.
6. **Object cycles.** Agents receive an observation packet. Obstacles and waypoints are stepped with time only. `misc` objects are left as they are.
7. **Advance.** The first recorded column is the initial condition. Later columns are the integral of velocity published so far.

Global coordinates are East-North-Up, stored as MATLAB `x`, `y`, `z`. The rotation matrix `R` maps a global vector into the body frame (`body = R * global`). Body `x` is forward.

## Object types

`OMAS_objectType` is stored on `GLOBAL.type` and selects the update branch.

| Enum | Value | Called as |
| --- | --- | --- |
| `misc` | 0 | Not stepped. Stays at its last global state. |
| `agent` | 1 | `main(ENV, observationPacket)` |
| `obstacle` | 2 | `main(ENV)` |
| `waypoint` | 3 | `main(ENV)` |

`OMAS_hitBoxType` selects the collision volume: `none`, `spherical`, `AABB`, `OBB`, `capsule`, or `mesh`. `none` skips warning and collision tests.

## Observations

Only objects whose type is `agent` receive a packet. For every other object currently in detection, the simulator appends one struct:

| Field | Contents |
| --- | --- |
| `objectID`, `name`, `type`, `colour` | Identity of the observed object. |
| `position`, `velocity` | Relative pose in the **observer's body frame**. 3-vectors for a 3D agent, 2-vectors for an `agent_2D`. |
| `range`, `heading`, `elevation`, `width` | Spherical range, azimuth, elevation, and apparent angular width. |
| `radius` | Size used for the angular-width estimate. |
| `geometry` | Mesh in the observer frame. Empty when the object has no mesh. |
| `DEBUG` | `globalPosition`, `globalVelocity`, and waypoint `priority`. Ground truth for debugging. |

Detection is decided before `main`:

- The observer's `detectionRadius` sphere is tested against the other object's `radius`.
- A waypoint is reported only when `waypoint.IDAssociationCheck` accepts the observer.
- If the observed object has a triangular mesh, a face must intersect the detection sphere.
- Detection is one-way. A long horizon can see an agent whose shorter horizon cannot see back.

An empty packet means nothing is inside the detection volume this step.

## Events

The first time a pair enters or leaves detection, warning, collision, or waypoint range, an event is logged. Repeating the same condition does not emit another event until it clears (`null_detection`, `null_warning`, `null_collision`).

Warnings compare the gap between centroids, after both radii are subtracted, with `warningDistance`. Collisions use `OMAS_collisionDetection` and the hit box. Waypoint capture is a collision test against a waypoint the agent is allowed to claim, and it does not also raise a collision event.

`eventType` labels are `detection`, `warning`, `collision`, `waypoint`, and the matching `null_*` clears.

## The `ENV` structure

`UpdateObjects` passes `ENV = META.TIME` plus `ENV.outputPath`.

| Field | Meaning |
| --- | --- |
| `dt` | Step length, seconds. |
| `currentTime` | Time of the sample just recorded. |
| `currentStep` | Index into `timeVector`, starting at 1. |
| `timeVector` | Full planned time row. |
| `startTime`, `endTime`, `duration` | Schedule bounds. `endTime` is rewritten to the actual stop time. |
| `numSteps`, `frequency` | Step count and `1/dt`. |
| `idleTimeOut` | Idle hold, seconds. |
| `outputPath` | Session directory. |

Agents are called as `this = this.main(ENV, observationPacket)`. Obstacles and waypoints are called as `this = this.main(ENV)`. The method must return the same object. On the following step the simulator reads `GetGLOBAL('velocity')`, `GetGLOBAL('quaternion')`, and `GetGLOBAL('idleStatus')`.

## Files and trajectory layout

`ConfigureOutputDirectory` creates `<outputPath>/<yyyy-mm-dd@HH-MM-SS>-session-data/`.

`DATA.globalTrajectories` has one column per planned step and `10 * nObjects` rows. For object `i`, rows `stateIndex(1,i):stateIndex(2,i)` are:

```text
[x; y; z; vx; vy; vz; qw; qx; qy; qz]
```

Early termination leaves trailing `NaN` columns. The position in a column is the simulator integral of published velocity, sampled at the start of the step.

`META.OBJECTS(i)` is the public record of object `i`: `objectID`, `name`, `class`, `type`, `hitBox`, `colour`, `symbol`, `radius`, `detectionRadius`, `idleStatus`, `globalState` (`[position; velocity; quaternion]`), `R`, `relativePositions`, and `objectStatus`.

## Core files worth knowing

| File | Role |
| --- | --- |
| `core/OMAS_initialise.m` | Argument parsing, checks, then process and analysis. |
| `core/OMAS_process.m` | The time loop. |
| `core/OMAS_updateGlobalStates.m` | Integrates published velocity. A MEX build sits beside it. |
| `core/OMAS_collisionDetection.m` | Hit-box tests. |
| `core/OMAS_eventHandler.m` | Opens and closes events. |
| `core/OMAS_analysis.m` | Statistics and the call into the figure generator. |
| `core/OMAS_figureGenerator.m` | The `figures` label switch. |
| `core/OMAS_figureProperties.m` | Shared axis, font, and animation settings. |
| `core/OMAS_monteCarlo.m` | Repeated cycles, session statistics, comparison figures. |
| `core/OMAS_objectType.m` | `misc`, `agent`, `obstacle`, `waypoint`. |
| `core/OMAS_hitBoxType.m` | Collision-volume enum. |
| `core/OMAS_geometry.m` | Rotations and geometry helpers. |
| `core/OMAS_graphics.m` | Mesh scaling and import. |
| `core/OMAS_modelViewer.m` | Inspect an STL. |
| `core/OMAS_objectDiagnostics.m` | Dump an object's public surface. |

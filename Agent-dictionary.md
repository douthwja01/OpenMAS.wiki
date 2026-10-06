## Agent dictionary

Every participant is a MATLAB handle class under `objects/`. Paths below are relative to the repository root. `Inherits` is the parent list on the `classdef` line.

The simulator does not call a private decision function by name. It calls `setup` once and `main` once per step. The scene moves by integrating `GLOBAL.velocity`. How to satisfy that contract is on [Creating agents, obstacles, and waypoints](Creating-obstacles,-waypoints-and-agents).

Supporting code that is not placed in a scene lives in `objects/tools/`:

| Class | File | Role |
| --- | --- | --- |
| `VO_tools` | `objects/tools/VO_tools.m` | Shared velocity-obstacle geometry for the 2D and 3D VO agents. |
| `vector_tools` | `objects/tools/vector_tools.m` | Planar vector operations used by avoidance. |
| `formation_tools` | `objects/tools/formation_tools.m` | Formation and boids laws shared by 2D, 3D, and vehicle agents. |
| `interval_tools` | `objects/tools/interval_tools.m` | Interval helpers used with INTLAB. |

## Bases

These classes are the interface. Concrete algorithms inherit them.

| Class | Inherits | File | Description |
| --- | --- | --- | --- |
| `objectDefinition` | `handle` | `objects/base/objectDefinition.m` | Identity, geometry, `GLOBAL` pose, and a 6-DoF default motion model. Allocates `objectID` and a default Greek-letter name. |
| `agent_tools` | `objectDefinition` | `objects/base/agent_tools.m` | Memory, waypoint selection, and the global-pose update helpers. Mixed into `agent`. |
| `agent` | `objectDefinition`, `agent_tools` | `objects/base/agent.m` | Active agent. Sensing, a detection radius, kinematic limits, and `main(ENV, observations)`. Default behaviour flies toward the current waypoint at `v_nominal`. |
| `agent_2D` | `agent` | `objects/base/agent_2D.m` | Planar agent. Local state is `[x; y; psi; dx; dy; dpsi]`. Observations are 2-vectors. `is3D` is false. |
| `agent_3D` | `agent` | `objects/base/agent_3D.m` | Spatial kinematic agent. Twelve-state local vector and the simple and PID velocity trackers. |
| `waypoint` | `objectDefinition` | `objects/base/waypoint.m` | Spherical goal. An ownership list ties it to one or more agents with a priority. Unowned waypoints are visible to every agent at priority 0. |

## Templates

| Class | Inherits | File | Description |
| --- | --- | --- | --- |
| `agent_example` | `agent` | `objects/agents/agent_example.m` | Skeleton agent. Constant body rates, a local integrator, and a global pose update. This is the class the example scripts run. |
| `agent_2D_test` | `agent_2D` | `objects/agents/agent_2D_test.m` | Planar sandbox with a shortened local state for trying 2D updates. |

## Velocity obstacles (3D)

These agents sample a feasible velocity set and reject samples that lie inside a neighbour's velocity obstacle. The reference for the reciprocal forms is van den Berg, Lin, and Manocha (2008) and the hybrid follow-up.

| Class | Inherits | File | Description |
| --- | --- | --- | --- |
| `agent_VO` | `agent` | `objects/agents/agent_VO.m` | Geometric velocity-obstacle avoidance in 3D. Selects a course outside neighbouring velocity obstacles. |
| `agent_RVO` | `agent_VO` | `objects/agents/agent_RVO.m` | Reciprocal velocity obstacles. Each agent takes half of the pairwise avoidance, which removes the oscillation of plain VO when both sides react. |
| `agent_HRVO` | `agent_RVO` | `objects/agents/agent_HRVO.m` | Hybrid reciprocal velocity obstacles. Chooses the VO cone or the RVO cone from which side of the obstacle the current velocity lies on. |

## Velocity obstacles (2D)

The planar family is what the UKACC and US comparison scripts were written to exercise. `agent_2D_ORCA` is the optimal-reciprocal form (ORCA / RVO2): half-plane constraints over a finite time horizon rather than a sampled cone.

| Class | Inherits | File | Description |
| --- | --- | --- | --- |
| `agent_2D_VO` | `agent_2D`, `agent_VO` | `objects/agents/agent_2D_VO.m` | Planar velocity-obstacle avoidance. |
| `agent_2D_RVO` | `agent_2D_VO`, `agent_RVO` | `objects/agents/agent_2D_RVO.m` | Planar reciprocal velocity obstacles. |
| `agent_2D_HRVO` | `agent_2D_RVO`, `agent_HRVO` | `objects/agents/agent_2D_HRVO.m` | Planar hybrid reciprocal velocity obstacles. |
| `agent_2D_ORCA` | `agent_2D_RVO` | `objects/agents/agent_2D_ORCA.m` | Optimal reciprocal collision avoidance. Builds ORCA lines over `timeHorizon` (default 10 s) for agents and obstacles. |

`agent_2D_RVO2` appears in comments inside `studies/setup_ukacc.m` and `studies/setup_us18.m`. That class is not in the tree. Use `agent_2D_ORCA`.

## Vector sharing and intervals

Vector sharing splits the separating correction between the two agents in a conflict. The interval variants wrap that correction in INTLAB bounds on the uncertain relative state. Constructing `agent_interval` (and therefore `agent_IA` and `agent_2D_IA`) calls `IntLab()`, so `toolboxes` must be on the path.

| Class | Inherits | File | Description |
| --- | --- | --- | --- |
| `agent_vectorSharing` | `agent` | `objects/agents/agent_vectorSharing.m` | 3D geometric avoidance that shares the separating correction. |
| `agent_2D_vectorSharing` | `agent_2D`, `agent_vectorSharing` | `objects/agents/agent_2D_vectorSharing.m` | Planar vector-sharing avoidance. |
| `agent_interval` | `agent` | `objects/agents/agent_interval.m` | Interval-analysis helpers (INTLAB). Not a stand-alone decision policy. Mixed into the interval avoidance agents. Sets a memory buffer of 3 samples. |
| `agent_IA` | `agent_vectorSharing`, `agent_interval` | `objects/agents/agent_IA.m` | 3D interval avoidance. Vector sharing with interval bounds on the relative state. This is the current name of the SDF 2017 avoidance agent. |
| `agent_2D_IA` | `agent_2D_vectorSharing`, `agent_interval` | `objects/agents/agent_2D_IA.m` | Planar interval avoidance. |

`agent_vectorSharing_interval` is the name used by `studies/setup_sdf2017.m`. That class is not in the tree. Use `agent_IA` or `agent_2D_IA`.

## Formation

`agent_formation` stores an adjacency matrix and supplies bearing and displacement laws. The `*_formation_*` classes run that law and, when a neighbour conflicts, replace the desired velocity with a VO-family correction. Pass the matrix at construction:

```matlab
A = double(~eye(4));
a = agent_formation_VO('adjacencyMatrix', A);
```

Scenario helpers that know about formations (`scenario_corridor`, `scenario_formation_split`, `scenario_formation_four_agents_four_obstacles`) write `adjacencyMatrix` onto the agents when the property exists.

| Class | Inherits | File | Description |
| --- | --- | --- | --- |
| `agent_formation` | `agent` | `objects/agents/agent_formation.m` | Formation tracking from an adjacency matrix. Bearing and displacement laws used by the variants. |
| `agent_formation_boids` | `agent_formation` | `objects/agents/agent_formation_boids.m` | Reynolds boids. `weights` (default `[0.1; 5; 1; 0.2]`) scales separation, alignment, cohesion, and migration toward the waypoint, then the result is sent to the kinematic controller. `v_max = 5`, `w_max = 2`. |
| `agent_formation_VO` | `agent_VO`, `agent_formation` | `objects/agents/agent_formation_VO.m` | Velocity-obstacle avoidance while tracking a formation. |
| `agent_formation_RVO` | `agent_formation_VO`, `agent_RVO` | `objects/agents/agent_formation_RVO.m` | Reciprocal velocity-obstacle avoidance while tracking a formation. |
| `agent_formation_HRVO` | `agent_formation_RVO`, `agent_HRVO` | `objects/agents/agent_formation_HRVO.m` | Hybrid reciprocal avoidance while tracking a formation. |
| `agent_2D_formation_VO` | `agent_2D_VO`, `agent_formation` | `objects/agents/agent_2D_formation_VO.m` | Planar velocity-obstacle formation agent. |
| `agent_2D_formation_RVO` | `agent_2D_formation_VO`, `agent_2D_RVO` | `objects/agents/agent_2D_formation_RVO.m` | Planar reciprocal-velocity-obstacle formation agent. |
| `agent_2D_formation_HRVO` | `agent_2D_formation_RVO`, `agent_2D_HRVO` | `objects/agents/agent_2D_formation_HRVO.m` | Planar hybrid-reciprocal formation agent. |
| `agent_2D_formation_ORCA` | `agent_2D_formation_RVO`, `agent_2D_ORCA` | `objects/agents/agent_2D_formation_ORCA.m` | Planar ORCA avoidance while tracking a formation. |

Pair formation agents with `scenario_boids_example`, `scenario_corridor`, `scenario_formation_split`, or `scenario_formation_four_agents_four_obstacles`. See [Scenarios](Scenarios).

## Vehicles

Vehicle classes override the kinematic tracker with a plant. They still publish velocity and quaternion through a `GlobalUpdate*` method, so the rest of the simulator is unchanged. Geometry is the STL in `objects/models/` whose name matches the class (`A10.stl`, `boeing737.stl`, `globalHawk.stl`, and so on).

| Class | Inherits | File | Description |
| --- | --- | --- | --- |
| `quadcopter` | `agent` | `objects/vehicles/quadcopter.m` | Quadrotor. Rotor plant in `DYNAMICS` and a position and velocity controller. State is position, velocity, a 9-element rotation, and body rates. |
| `quadcopter_legacy` | `quadcopter` | `objects/vehicles/legacy/quadcopter_legacy.m` | Earlier quadrotor from Shiyu Zhao, mapped onto `quadcopter` with the original plant left intact. |
| `quadcopter_formation` | `quadcopter`, `agent_formation` | `objects/vehicles/quadcopter_formation.m` | Quadrotor plant that also tracks an adjacency-matrix formation. |
| `ARdrone` | `quadcopter` | `objects/vehicles/ARdrone.m` | Parrot AR.Drone on the quadrotor plant. `config` is `'OUTDOOR'` or indoor, with battery capacity, voltage, rated flight time, sensors, and a body mesh. Radius is half the body length. |
| `ARdrone_new` | `quadcopter` | `objects/vehicles/ARdrone_new.m` | Later AR.Drone parameter set on the quadrotor plant. Same indoor/outdoor switch and battery ratings. |
| `ARdrone_prev` | `quadcopter` | `objects/vehicles/legacy/ARdrone_prev.m` | Earlier AR.Drone dynamic model kept so the LQR and MPC controllers have a linear plant. |
| `ARdrone_LQR` | `ARdrone_prev` | `objects/vehicles/ARdrone_LQR.m` | Linear-quadratic regulator for velocity and position. Builds `DYNAMICS.K_lqr` from `Q` and `R`. Nominal speed 2 m/s, maximum 3 m/s. |
| `ARdrone_MPC` | `ARdrone_LQR` | `objects/vehicles/ARdrone_MPC.m` | Model-predictive controller over a short horizon, built on the LQR drone. |
| `ARdrone_formation` | `ARdrone_LQR`, `agent_formation` | `objects/vehicles/ARdrone_formation.m` | LQR AR.Drone that also tracks an adjacency-matrix formation. |
| `fixedWing` | `agent` | `objects/vehicles/fixedWing.m` | Placeholder fixed-wing dynamics. Dubins-style state `[x; y; z; v; psi; theta]`. |
| `A10` | `fixedWing` | `objects/vehicles/A10.m` | A-10 airframe on the fixed-wing plant. Mesh follows the class name. |
| `boeing737` | `fixedWing` | `objects/vehicles/boeing737.m` | Boeing 737 airframe on the fixed-wing plant. |
| `globalHawk` | `fixedWing` | `objects/vehicles/globalHawk.m` | Global Hawk airframe on the fixed-wing plant. |
| `ISS` | `agent` | `objects/vehicles/ISS.m` | International Space Station as an orbiting body. Stores orbital radius and orbital speed. Used by `scenario_earth_orbit`. |

## Obstacles

Passive bodies. The simulator steps them with `main(ENV)` and no observation packet. The default cycle publishes zero velocity, so an initial scenario velocity is integrated for one step and the obstacle then holds position. Override `main` and keep publishing a non-zero `GLOBAL.velocity` for a scripted path.

| Class | Inherits | File | Description |
| --- | --- | --- | --- |
| `obstacle` | `objectDefinition` | `objects/obstacles/obstacle.m` | Generic obstacle. Spherical hit box and a six-state local vector. Static unless `main` keeps publishing a velocity. |
| `obstacle_spheroid` | `obstacle` | `objects/obstacles/obstacle_spheroid.m` | Sphere mesh built from the radius when no geometry file is loaded. Spherical hit box. |
| `obstacle_cuboid` | `obstacle` | `objects/obstacles/obstacle_cuboid.m` | Axis-scaled cuboid with an oriented bounding-box hit box. `Xscale`, `Yscale`, and `Zscale` set the side lengths. |
| `planetoid` | `obstacle_spheroid` | `objects/obstacles/planetoid.m` | Spinning spheroid for satellite scenes. Stores inclination, orbit, orbital speed, mass, and a constant axial spin (`axialRate`, written into `localState(12)` at setup). |
| `earth` | `planetoid` | `objects/obstacles/earth.m` | Earth parameters: mean radius 6.371e6 m and sidereal spin 7.2921150e-5 rad/s. |
| `moon` | `planetoid` | `objects/obstacles/moon.m` | Earth's moon. Radius, mass, orbital radius, orbital speed, and a 5.145 degree inclination. |

## Inheritance sketch

```text
objectDefinition
├── waypoint
├── obstacle
│   ├── obstacle_cuboid
│   └── obstacle_spheroid
│       └── planetoid
│           ├── earth
│           └── moon
└── agent
    ├── agent_2D
    │   └── agent_2D_VO  (+ agent_VO)
    │       └── agent_2D_RVO  (+ agent_RVO)
    │           ├── agent_2D_HRVO  (+ agent_HRVO)
    │           ├── agent_2D_ORCA
    │           └── agent_2D_formation_VO  (+ agent_formation)
    │               └── agent_2D_formation_RVO
    │                   ├── agent_2D_formation_HRVO
    │                   └── agent_2D_formation_ORCA
    ├── agent_VO
    │   ├── agent_RVO
    │   │   └── agent_HRVO
    │   └── agent_formation_VO  (+ agent_formation)
    │       └── agent_formation_RVO
    │           └── agent_formation_HRVO
    ├── agent_vectorSharing
    │   └── agent_IA  (+ agent_interval)
    ├── agent_formation
    │   └── agent_formation_boids
    ├── quadcopter
    │   ├── quadcopter_legacy
    │   ├── quadcopter_formation  (+ agent_formation)
    │   ├── ARdrone
    │   │   └── ARdrone_new
    │   └── ARdrone_prev
    │       └── ARdrone_LQR
    │           ├── ARdrone_MPC
    │           └── ARdrone_formation  (+ agent_formation)
    ├── fixedWing
    │   ├── A10
    │   ├── boeing737
    │   └── globalHawk
    └── ISS
```

Multiple inheritance is shown as `(+ parent)`. The planar VO classes inherit the 2D state machine and the 3D algorithm class together, then override the geometry that must be planar.

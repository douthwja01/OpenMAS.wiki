## Creating agents, obstacles, and waypoints

Every participant is a handle class under `objects/`. The simulator does not call your decision code by a private name. It constructs the object, calls `setup` once, then calls `main` once per step. The scene moves by integrating the velocity you publish:

```text
position = position + velocity * dt
```

`main` must publish a new velocity and quaternion before it returns. Editing `localState` alone leaves the world unchanged. The position stored on the object is the agent's own copy of the integral. Sensing, collision, and `DATA.globalTrajectories` use the copy on `META.OBJECTS`, advanced by `OMAS_updateGlobalStates` at the start of the next step.

Put new agent classes in `objects/agents/` and add the tree with `addpath(genpath('objects'))`. The constructor looks for an STL under `objects/models/` named after the class or one of its superclasses.

## `GLOBAL`

`GLOBAL` is private on `objectDefinition`. Use `GetGLOBAL` and `SetGLOBAL`.

```matlab
pose = agent.GetGLOBAL();
p    = agent.GetGLOBAL('position');
agent.SetGLOBAL('position', [0; 0; 0]);
agent.SetGLOBAL(pose);
```

| Field | Shape | Role |
| --- | --- | --- |
| `type` | `OMAS_objectType` | `agent`, `obstacle`, `waypoint`, or `misc`. Selects the update branch. |
| `hitBoxType` | `OMAS_hitBoxType` | `none`, `spherical`, `AABB`, `OBB`, `capsule`, or `mesh`. `none` skips warning and collision tests. |
| `position` | `3x1` | East-North-Up, metres. |
| `velocity` | `3x1` | Metres per second. This is the value the simulator integrates. |
| `quaternion` | `4x1` | Body axes in the global frame. Identity is `[1; 0; 0; 0]`. |
| `radius` | scalar | Characteristic size. Also scales an STL mesh. |
| `detectionRadius` | scalar | Sensing horizon, metres. `inf` sees the whole scene. Agents only. |
| `idleStatus` | logical | `true` when the task is finished. All-idle ends the run after `idleTimeOut`. |
| `is3D` | logical | `true` keeps 3-vectors in observations. `agent_2D` sets this false. |
| `colour` | `1x3` | RGB used in figures. |
| `symbol` | char | Marker used in plan plots. |

`objectID` is allocated for the MATLAB session. `name` defaults to a Greek-letter tag (`alpha001`, …) when you omit `'name'`. Names cannot contain `\ / : * ? " < > |` because they are used in file names.

Assigning `this.radius = 1` updates `GLOBAL.radius` and rescales a loaded mesh. Assigning `this.detectionRadius = 30` updates `GLOBAL.detectionRadius` and `SENSORS.range`.

## Lifecycle

### Construction

Name-value pairs override public properties. A subclass constructor calls the superclass, sets its own defaults, then applies the caller's pairs so they win:

```matlab
function [this] = myAgent(varargin)
    this@agent(varargin);
    this.radius = 0.5;
    this.detectionRadius = 50;
    this.v_nominal = 2;
    this.v_max = 4;
    this = this.ApplyUserOverrides(varargin);
end
```

The object is still at the origin. Scenario code places it afterwards.

### `setup` (once)

```matlab
this = this.setup(localXYZvelocity, localXYZrotations);
```

`agent.setup` dispatches on `Is3D()`:

- 3D state is `12x1`: `[x; y; z; phi; theta; psi; dx; dy; dz; dphi; dtheta; dpsi]`.
- 2D state is `6x1`: `[x; y; psi; dx; dy; dpsi]`.

Positions inside `localState` stay zero. The world position lives on `GLOBAL`. Override `setup` when the state vector has a different layout (quadcopter, fixed wing) and still store `priorState`.

### `main` (every step)

```matlab
function [this] = main(this, ENV, varargin)
    observations = varargin{1};   % struct array, or []
    [this, obstacleSet, agentSet] = this.GetAgentUpdate(ENV, observations);
    desiredVelocity = this.GetTargetHeading() * this.v_nominal;
    this = this.Controller(ENV.dt, desiredVelocity);
end
```

`ENV` carries `dt`, `currentTime`, `currentStep`, `timeVector`, and `outputPath`. The full field list is on [Codebase](Overview).

`GetAgentUpdate` absorbs a packet:

1. Return immediately when the packet is empty.
2. Run each detection through `SensorModel`.
3. Append it to `MEMORY`.
4. Sort memory by `priority`.
5. Split memory into agents, waypoints, and obstacles.
6. Call `UpdateTargetWaypoint`, which tracks the highest-priority waypoint and sets `idleStatus` when none remain.

`SensorModel` is where imperfect sensing goes. The default sigmas are zero, so the packet is copied through. `GetCustomSensorParameters` is a noisier preset (`sigma_position = 0.5`, `sigma_velocity = 0.1`).

Obstacles and waypoints are called as `main(ENV)` with no packet.

## Publishing motion

These methods finish by writing position, velocity, and quaternion. The velocity written here is applied as `position + velocity * dt` at the beginning of the **next** step.

| Method | Use it when |
| --- | --- |
| `GlobalUpdate(dt, eulerState)` | You have positions and Euler angles and want rates by finite difference from `priorState`. |
| `GlobalUpdate_3DVelocities(dt, eulerState)` | The 12-state vector already contains body rates in the last six entries. This is what `Controller` calls. |
| `GlobalUpdate_fixedFrame(dt, eulerState)` | Translation changes and the current quaternion should be kept. |
| `GlobalUpdate_direct(p, v, q)` | Your plant already produced global position, velocity, and quaternion. |

`Controller(dt, desiredVelocity)` tracks a body-frame velocity: it converts direction into yaw and pitch rate, clamps with `v_max` and `w_max`, holds position when idle, and publishes through `GlobalUpdate_3DVelocities`. `Controller_PID` uses proportional feedback on speed and heading error. Defaults are `v_nominal = 2`, `v_max = 4`, `w_max = 0.5` rad/s.

A quadcopter, fixed wing, or AR.Drone integrates its own plant inside `main`, then calls the global update that matches that state.

## Waypoints

```matlab
wp = waypoint('radius', 0.1, 'name', 'WP-alpha');
wp.SetGLOBAL('position', [10; 0; 0]);
wp.CreateAgentAssociation(agent, 5);   % higher number is preferred
```

An empty ownership list is visible to every agent at priority 0. `UpdateTargetWaypoint` keeps the highest-priority associated waypoint the agent has not achieved. Achievement in memory is a body-frame range smaller than the sum of the two radii. The simulator's own waypoint event fires when the global collision test says the agent overlaps a waypoint it may claim. Those two checks can succeed on the same step.

`GetTargetHeading` is the unit vector toward `targetWaypoint`. With no target it is body `+x`.

## Obstacles

Subclass `obstacle` (or `obstacle_cuboid` / `obstacle_spheroid`) and leave `main` alone for a static body. The default publishes zero velocity, so a scenario velocity lasts one step and the body then holds.

For a moving obstacle, override `main` and keep publishing a non-zero velocity:

```matlab
function [this] = main(this, ENV)
    this = this.SetGLOBAL('velocity', [1; 0; 0]);
    this = this.SetGLOBAL('quaternion', [1; 0; 0; 0]);
end
```

`planetoid`, `earth`, and `moon` add an axial spin at setup. They are still obstacles: no observation packet, no detection radius.

## Minimal agent

```matlab
classdef agent_constant < agent
    methods
        function [this] = agent_constant(varargin)
            this@agent(varargin);
            this.radius = 0.5;
            this.detectionRadius = 25;
            this = this.ApplyUserOverrides(varargin);
        end

        function [this] = main(this, ENV, varargin)
            [this, ~, ~] = this.GetAgentUpdate(ENV, varargin{1});
            this.localState(7:9)   = [0.5; 0; 0];    % body m/s
            this.localState(10:12) = [0; 0; 0.1];    % body rad/s
            this = this.GlobalUpdate_3DVelocities(ENV.dt, this.localState);
        end
    end
end
```

`objects/agents/agent_example.m` is this sketch in the tree. `examples/setup_example.m` shows the script around it.

## Checklist

- The file lives in `objects/agents/` and subclasses `agent` or `agent_2D`.
- The constructor calls the superclass, then `ApplyUserOverrides`.
- `setup` leaves `localState` consistent with `Is3D()` and records `priorState`.
- `main` returns the updated object on every path, including the empty-packet path.
- Observations are read from `varargin{1}`.
- A `GlobalUpdate*` method runs before `main` returns.
- `detectionRadius`, `radius`, and `v_max` match the scenario scale.
- `idleStatus` becomes true when the agent should let the simulation end.

The class list, with file paths, is the [agent dictionary](Agent-dictionary). Ready-made placements are on [Scenarios](Scenarios).

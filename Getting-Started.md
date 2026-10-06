## Getting Started

OpenMAS is a MATLAB toolbox. It needs a MATLAB installation that can run object-oriented classes, `quat2rotm`, and (for the parallel Monte Carlo path) the Parallel Computing Toolbox. Interval agents also need the bundled INTLAB toolbox.

The repository has been exercised on MATLAB 2019a, 2019b, 2020a, 2020b, and 2021a.

## Install

1. Clone the simulator:

   `git clone https://github.com/douthwja01/OpenMAS.git`

2. Open MATLAB and set the current folder to the repository root. That folder contains `core`, `objects`, `scenarios`, `examples`, and `setup_example.m`.
3. Run the short example:

   ```matlab
   examples/setup_example.m
   ```

   Or, from the root, `setup_example.m`.

The example builds two `agent_example` objects, places them with `scenario_concentric_ring`, and calls `OMAS_initialise` for 10 seconds at `dt = 0.1`. Figures requested by default are `events`, `plan`, and `gif`.

Output does not stay only in the workspace. `OMAS_initialise` creates a timestamped session folder. The example scripts point that folder at the desktop (`OpenMAS_data` or `openmas-data`). If you omit `outputPath`, the default is `<repository>/data`.

## Paths a script must add

`OMAS_initialise` adds `core` utilities itself. A setup script still has to see the classes before it constructs them:

```matlab
addpath('core');
addpath(genpath('objects'));
addpath('scenarios');
```

Add `toolboxes` as well when you use interval agents (`agent_IA`, `agent_2D_IA`). Those constructors call `IntLab()`.

Do not rename `core`, `objects`, or the `OMAS_*` entry points. Path discovery looks for those names.

## The four steps of every run

1. **Construct** participants. Each one is a handle class. Name-value pairs override public properties:

   ```matlab
   a = agent_2D_VO('radius', 0.5, 'detectionRadius', 30, 'name', 'alpha');
   ```

   At this moment the object is at the origin, with zero velocity and an identity quaternion.

2. **Place** them. A `scenario_*` function writes `GLOBAL.position`, `GLOBAL.velocity`, and `GLOBAL.quaternion`, and usually appends waypoints. You can also call `SetGLOBAL` yourself.

3. **Run** `OMAS_initialise` with the object cell array and the timing and figure options. The full argument list is on [Codebase](Overview).

4. **Read** `DATA` and `META`. The same session is on disk under `META.outputPath`:

   | File | Contents |
   | --- | --- |
   | `META.mat` | Configuration and the terminal object record |
   | `DATA.mat` | Time vector, trajectories, event statistics |
   | `EVENTS.mat` | The `eventDefinition` log |
   | `OBJECTS.mat` | Final handles, including agent `MEMORY` and `DATA` |

## A minimal script

```matlab
clear; close all;
addpath('core');
addpath(genpath('objects'));
addpath('scenarios');

n = 4;
agentIndex = cell(1, n);
for k = 1:n
    agentIndex{k} = agent_2D_HRVO('radius', 0.5);
end

objectIndex = scenario_concentric_ring( ...
    'agents', agentIndex, ...
    'agentOrbit', 10, ...
    'waypointOrbit', 15, ...
    'noiseFactor', 0.1, ...
    'plot', true);

[DATA, META] = OMAS_initialise( ...
    'objects', objectIndex, ...
    'duration', 40, ...
    'dt', 0.25, ...
    'figures', {'plan', 'separations', 'gif'}, ...
    'warningDistance', 2, ...
    'verbosity', 1, ...
    'outputPath', fullfile(pwd, 'data'));
```

`verbosity` is `0` (quiet), `1` (each step), or `2` (each object update).

## What to change next

- Swap the class inside the loop. The commented blocks in `setup_example.m` and `examples/setup_example.m` are a catalogue of agents and scenarios. The [agent dictionary](Agent-dictionary) says what each class does.
- Swap the scenario. Layouts and their arguments are on [Scenarios](Scenarios).
- Change `'figures'`. Labels are on [Figures](Figures). `'none'` suppresses them. `'all'` requests the full set.
- Repeat the same scene under position noise with [Monte Carlo](Monte-Carlo).

## Writing your own agent

Copy `objects/agents/agent_example.m`. The method the time loop calls is `main(ENV, observationPacket)`, and it must return the object. Motion reaches the scene only if `main` publishes `GLOBAL.velocity` and `GLOBAL.quaternion`. The [creating agents](Creating-obstacles,-waypoints-and-agents) page is the contract. `examples/agents.md` in the simulator repository is the same interface, written next to the code.

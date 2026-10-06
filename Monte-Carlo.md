## Monte Carlo

`OMAS_monteCarlo` (`core/OMAS_monteCarlo.m`) repeats OpenMAS many times so you can compare algorithms under the same scene with small perturbations of the initial position and velocity.

## Terms

| Term | Meaning |
| --- | --- |
| **Study** | One `OMAS_monteCarlo` object. It owns several sessions and, at the end, the comparison figures. |
| **Session** | One row of the object matrix. Typically one algorithm at one population size. That row is simulated `cycles` times. |
| **Cycle** | One OpenMAS run. Initial East-North position and velocity are perturbed, then `OMAS_initialise` runs with `monteCarloMode` true. |

The object matrix is **sessions by objects**. Empty cells pad short rows so populations of different sizes can sit in one matrix. The session label is `class(objects{row, 1})`, so put the agent, not a waypoint, in the first column.

A cycle folder is named with a random id (`[dddddddddd] cycle_data`) so parallel workers do not collide. A normal session folder is named with a timestamp.

## Smallest working call

```matlab
addpath('core');
addpath(genpath('objects'));
addpath('scenarios');

agentIndex = {agent_2D_VO(), agent_2D_VO()};
objectIndex = scenario_concentric_ring( ...
    'agents', agentIndex, ...
    'agentOrbit', 10, ...
    'waypointOrbit', 15);

mc = OMAS_monteCarlo( ...
    'objects', objectIndex, ...
    'cycles', 5, ...
    'isParallel', false, ...
    'duration', 60, ...
    'dt', 0.25, ...
    'figures', {'none'}, ...
    'positionSigma', 0.2, ...
    'velocitySigma', 0, ...
    'directory', fullfile(pwd, 'data'));

mc.EvaluateAllCycles();
```

A single row is one session. Stack rows to compare algorithms.

## Arguments that are actually read

The constructor runs `GetParameterOverrides_recursive` over the object and over the nested `OMAS_settings` struct. A name that matches either level is applied. Names that match neither are ignored.

Monte Carlo properties:

| Name | Default | Meaning |
| --- | --- | --- |
| `objects` | `{}` | Cell array, sessions by objects. Required. At most 600 entries in total. |
| `cycles` | `1` | Runs per session. |
| `isParallel` | `false` | `true` runs the cycles of a session in a `parfor` on a local pool. |
| `shutDownOnComplete` | `false` | Flag stored for a batch job that should power off afterwards. |
| `directory` | Desktop `US18_data` | Root folder. A timestamped `monte_carlo_data` directory is created inside it. |

Settings forwarded to every `OMAS_initialise` (they live on `OMAS_settings`):

| Name | Default | Meaning |
| --- | --- | --- |
| `duration` | `10` | Seconds. The class default is short. The example scripts set 60 or 120. |
| `dt` | `0.25` | Step, seconds. |
| `idleTimeOut` | `0` | Idle hold. Zero means the run does not stop early when agents go idle. |
| `figures` | `{'none'}` | Per-cycle figures. Leave this as `none` for a real batch. |
| `warningDistance` | `10` | Proximity margin, metres. |
| `conditionTolerance` | `1e-3` | Collision and detection tolerance. |
| `verbosity` | `0` | Quiet. Raise it only while debugging a single cycle. |
| `positionSigma` | `0` | Standard deviation of the East-North position perturbation, metres. Down is left at 0. |
| `velocitySigma` | `0` | Standard deviation of the East-North velocity perturbation, m/s. |
| `threadPool` | `false` | The inner agent `parfor` of `OMAS_initialise`. Monte Carlo mode forces this off inside the cycle. It does **not** switch on parallel cycles. Use `isParallel` for that. |

`outputPath` is not a Monte Carlo property. Pass `directory`. The example `examples/setup_monte_carlo.m` still passes `outputPath` and `threadPool`. Those names do not select the output folder or the cycle pool. The root script `setup_monte_carlo.m` passes `directory` and `isParallel`, which do.

`EvaluateAllCycles` is the method that runs the study. MATLAB treats the name as case-insensitive, so `evaluateAllCycles` in the example script resolves to the same method. `evaluateCycles`, called from the bottom of `studies/setup_ukacc.m`, is not a method.

## What one cycle does

`SingleCycle` walks the object cell array and adds noise in the horizontal plane only:

```text
position = position + [positionSigma * randn(2, 1); 0]
velocity = velocity + [velocitySigma * randn(2, 1); 0]
```

It then calls `OMAS_initialise` with `monteCarloMode` true. A failed cycle is caught, written to that session's `log.txt`, and counted as unsuccessful. The study continues.

## Output layout

```text
<directory>/
  [yyyy-mm-dd @ HH-MM-SS] monte_carlo_data/
    [yyyy-mm-dd @ HH-MM-SS] session_data-n(4)-agent_2D_RVO/
      log.txt
      summaryData.csv
      [dddddddddd] cycle_data/
        META.mat
        DATA.mat
        EVENTS.mat
        OBJECTS.mat
      ... one folder per successful attempt ...
    ... one session folder per row ...
    mean computation-time figures
    collisions-versus-population figure
```

The session folder name is `session_data-n(<count>)-<class of the first object>`. `<count>` is the number of non-empty cells in the row, so waypoints are included. Two sessions that use the same class at the same population land in sibling timestamped folders.

`summaryData.csv` has one row per valid cycle:

`collisions`, `waypoints`, `mean_dt`, `min_dt`, `max_dt`, `minSeparation`, `maxSeparation`

After the sessions, three figures are written at the Monte Carlo root. They are described on the [Figures](Figures) page: mean compute time over the run, mean compute time against population, and mean collisions against population. Sessions are grouped by the class name stored as the session label, which is why each row should start with the algorithm under test.

## Building the object matrix

The pattern in `setup_monte_carlo.m` and `examples/setup_monte_carlo.m` is: for each population, for each algorithm, construct that many agents, place them with one scenario, and append a padded row.

```matlab
algorithms = {'agent_2D_VO', 'agent_2D_RVO', 'agent_2D_HRVO', 'agent_2D_ORCA'};
populations = [2, 4];

studyObjects = [];
padWidth = 2 * max(populations);   % agents plus one waypoint each
blank = cell(1, padWidth);

for n = populations
    for a = 1:numel(algorithms)
        agentIndex = cell(1, n);
        for k = 1:n
            agentIndex{k} = eval(algorithms{a});
        end
        placed = scenario_concentric_ring( ...
            'agents', agentIndex, ...
            'agentOrbit', 10, ...
            'waypointOrbit', 15);
        row = blank;
        row(1:numel(placed)) = placed;
        studyObjects = vertcat(studyObjects, row);
    end
end
```

`eval` on a class name with no arguments is how the scripts construct the set. Name-value pairs are easier to pass if you construct the objects in a `switch` instead.

`scenario_two_lines` requires an even agent count. Populations `2, 4, 5` will throw on the odd entry.

## The two example scripts

### `setup_monte_carlo.m` (repository root)

This is the comparative script aligned with the current API. It was written as the thesis comparison of the planar VO methods.

| Setting | Value |
| --- | --- |
| Algorithms | `agent_2D_VO`, `agent_2D_RVO`, `agent_2D_HRVO`, `agent_2D_ORCA` |
| Populations | 2, 3, 4, 5 |
| Cycles | 10 |
| Duration / step | 60 s / 0.25 s |
| Scenario noise | `noiseFactor` 0.1 inside the scenario |
| Cycle noise | `positionSigma` 0.2, `velocitySigma` 0.2 |
| Parallel | off |
| Figures | `none` |
| Output | Desktop `openmas-data` |

`SCENARIO.case` selects the layout:

| Case | Scenario | Extra argument |
| --- | --- | --- |
| 1 | `scenario_concentric_ring` | orbit 10 m, waypoint orbit 15 m |
| 2 | `scenario_concentric_angle` | `angle` = pi/2 |
| 3 | `scenario_two_lines` | separation from `agentOrbit`, padding 5 m |

Commented lines in the same file swap the algorithm list for `agent_2D_IA` and `agent_IA`. Those need INTLAB. Uncomment `IntLab()` and add `toolboxes` before using them.

### `examples/setup_monte_carlo.m`

A shorter demonstration: `agent_2D_VO`, `agent_2D_RVO`, and `agent_2D_HRVO`, populations 2 and 4, 5 cycles, 120 s at 0.25 s, `scenario_two_lines`, position sigma 0.2, velocity sigma 0. Pass `directory` and `isParallel` if you use this file as a template. As checked in, it passes `outputPath` and `threadPool`, which do not bind to the Monte Carlo folder or the cycle pool.

## Parallel cycles

```matlab
mc = OMAS_monteCarlo( ..., 'isParallel', true, 'cycles', 20);
mc.EvaluateAllCycles();
```

`EvaluateAllCycles` opens a local pool when `isParallel` is true (`parpool` on the local cluster, 30-minute idle timeout) and closes it after the comparison figures. The inner agent loop stays serial. Do not also set `OMAS_initialise`'s `threadPool`; Monte Carlo mode turns that off so the two pools do not nest.

## Limits and failure handling

- More than 600 objects in the whole matrix is rejected in the constructor.
- A cycle that throws is recorded in `log.txt` and skipped by the mean. If every cycle in a session fails, session analysis returns without a CSV.
- Means divide by the number of valid cycles, not by the number requested.
- Analysis reads cycle folders in directory order. On Windows that order is not guaranteed to match cycle index. The CSV is still one row per valid folder. Do not assume row `i` is cycle `i`.

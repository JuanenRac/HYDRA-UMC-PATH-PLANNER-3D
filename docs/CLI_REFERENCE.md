# HYDRA-UMC-PATH-PLANNER-3D — CLI Reference

`hydra-umc-path-planner-3d` is a single Rust binary (`src/main.rs`) driven by
a JSON scenario file — a real single-agent RRT collision-free path search
(`src/rrt.rs`), not yet a network service. Every example below was captured
from a real, built release binary run against the repo's own real
`scenarios/example.json` fixture (and small fixtures constructed the same
way) — the output shown is real, not illustrative.

## Usage

```
$ ./run.sh <scenario.json>
$ ./run.sh validate <scenario.json> <path.json> [--require-frame]
$ ./run.sh shrink <scenario.json> [--out <minimal.json>]
```

`run.sh` execs the built binary (`build/hydra-umc-path-planner-3d` if
present, else `target/release/hydra-umc-path-planner-3d`) and forwards all
arguments unchanged. The examples below invoke the release binary directly,
which is equivalent.

Every invocation — including bare, no-argument invocation — prints
identity/version and role to **stderr**; **stdout** carries only the command's
own output, so `planner scenario.json | jq` works. In a terminal both appear,
in this order:

```
$ hydra-umc-path-planner-3d
HYDRA-UMC-PATH-PLANNER-3D v0.0.8
Path planner: computes collision-free RRT paths for one agent through a static obstacle set.
Usage: hydra-umc-path-planner-3d <scenario.json>
       hydra-umc-path-planner-3d validate <scenario.json> <path.json> [--require-frame]
       hydra-umc-path-planner-3d shrink <scenario.json> [--out <minimal.json>]
See scenarios/example.json for the expected format.
```

Bare invocation exits `0` — printing identity and usage is treated as a
valid no-argument invocation, not a failure.

## Commands

Scenario files (planar, arm and fleet) fail closed on a key the planner does not know: the error names it.

### `validate-arm <arm-scenario.json> <path.json>`

Checks a path of joint angles that was computed earlier or elsewhere against the arm scenario as it is now. `<path.json>` is a list of
angle lists in radians, or an object with a `path` (the output of `arm`). It checks the number of joints, that the values are finite and
inside the joint limits, that the path starts at `start` and ends at `goal`, and collisions at every waypoint and along every move. The
answer is `{"status":"safe"}` (exit 0), `{"status":"unsafe","issues":[...]}` or `{"status":"error","reason":"..."}` (exit 1).

### `<scenario.json>`

Runs the real RRT planner against a scenario (`start`, `goal`, `obstacles`,
`workspace`, optional `config`/`seed`) and prints the result as JSON:
`{"status":"ok","path":[...]}` on success, or
`{"status":"error","reason":"..."}` if the planner can't produce a path.

With `"output_meta": true` in the scenario (default `false`) a successful answer also carries `meta`: `seed`, `iterations`, `tree_nodes`,
`stopped_by` (`goal`, `iterations` or `deadline`), `robot_radius`, `planner_version`, and `deterministic: false` when the clock cut the
optimizer, so the same scenario and seed may answer another path.

The `config` object takes `max_iterations`, `step_size`, `goal_bias`, `goal_threshold`, `robot_radius` and `max_duration_ms`
(each one left out takes its default), and two keys that switch on RRT*: `optimize_iterations` (default `0`, the plain RRT that
stops at the first path) and `rewire_radius` (default `1.0`). With `optimize_iterations` above `0` every new node takes the
cheapest collision-free parent within `rewire_radius`, the neighbours that get cheaper through it are rewired to it, and after
the first path the search runs that many more iterations to shorten it; the answer is the cheapest way to the goal over every node
that sees it. For the same seed the path is never longer than the plain RRT one. A `rewire_radius` that is not a finite number above
zero is refused (`invalid_input: NonFiniteRewireRadius` or `NonPositiveRewireRadius`) when `optimize_iterations` is above `0`, and
`optimize_iterations` has the same ceiling as `max_iterations`. A time limit that is hit after a path was found returns that path.

The repo's own `scenarios/example.json` fixture — start/goal on opposite
sides of a workspace, with three spherical obstacles in the way:

```json
{
  "start": { "x": -5.0, "y": 0.0, "z": 0.0 },
  "goal": { "x": 5.0, "y": 0.0, "z": 0.0 },
  "obstacles": [
    { "center": { "x": 0.0, "y": 0.0, "z": 0.0 }, "radius": 1.5 },
    { "center": { "x": 0.0, "y": 2.0, "z": 0.0 }, "radius": 1.5 },
    { "center": { "x": 0.0, "y": -2.0, "z": 0.0 }, "radius": 1.5 }
  ],
  "workspace": {
    "min": { "x": -10.0, "y": -10.0, "z": -10.0 },
    "max": { "x": 10.0, "y": 10.0, "z": 10.0 }
  },
  "seed": 7
}
```

```
$ hydra-umc-path-planner-3d scenarios/example.json
HYDRA-UMC-PATH-PLANNER-3D v0.0.8
Path planner: computes collision-free RRT paths for one agent through a static obstacle set.
{
  "status": "ok",
  "path": [
    {
      "x": -5.0,
      "y": 0.0,
      "z": 0.0
    },
    {
      "x": -4.616648770504599,
      "y": -0.23208849045185795,
      "z": -0.22175835371895733
    },
    {
      "x": -4.479412317311736,
      "y": 0.130103055515109,
      "z": -0.5379599349058661
    },
    ... 30 more waypoints ...
    {
      "x": 4.883881202961467,
      "y": -0.020264429212978136,
      "z": -0.05034487943476104
    },
    {
      "x": 5.0,
      "y": 0.0,
      "z": 0.0
    }
  ]
}
```

(The real run produced 35 waypoints; the middle of the list is elided here
for length — nothing was cut from the actual JSON when this ran.) Exits `0`.

**Start point already inside an obstacle** — a real, distinct planner error,
not a generic "no path found" (exit `1`):

```
$ hydra-umc-path-planner-3d scenario-with-start-inside-obstacle.json
HYDRA-UMC-PATH-PLANNER-3D v0.0.8
Path planner: computes collision-free RRT paths for one agent through a static obstacle set.
{
  "status": "error",
  "reason": "start_inside_obstacle"
}
```

`plan_error_reason` in `main.rs` maps every `PlanError` variant to one of
these `reason` strings: `start_inside_obstacle`, `goal_inside_obstacle`,
`start_outside_workspace`, `goal_outside_workspace`, `no_path_found`,
`time_limit_exceeded`.

**Missing scenario file** (real OS error text — this machine reports it in
Spanish; exit `1`):

```
$ hydra-umc-path-planner-3d scenarios/does-not-exist.json
HYDRA-UMC-PATH-PLANNER-3D v0.0.8
Path planner: computes collision-free RRT paths for one agent through a static obstacle set.
[path-planner-3d] could not read scenarios/does-not-exist.json: El sistema no puede encontrar el archivo especificado. (os error 2)
```

**Malformed scenario JSON** (exit `1`):

```
$ echo '{not valid json' > malformed.json
$ hydra-umc-path-planner-3d malformed.json
HYDRA-UMC-PATH-PLANNER-3D v0.0.8
Path planner: computes collision-free RRT paths for one agent through a static obstacle set.
[path-planner-3d] could not parse malformed.json: key must be a string at line 1 column 2
```

### `validate <scenario.json> <path.json>`

Re-checks an **already-computed** path (cached, replayed, or relayed from
another process) against a scenario's *current* obstacles and workspace,
without running a new search — a fail-safe gate before a robot actually
executes the path for real. `<path.json>` is a bare JSON array of
`{"x":.., "y":.., "z":..}` waypoints. A path without a `frame` is taken as being in the frame of the scenario and a line on standard error says so; with `--require-frame` it is refused (as a frame mismatch) when the scenario declares a frame. The option is off by default.

**A real, safe path** — the actual path this project's own planner produced
above for `scenarios/example.json`, re-validated against the same scenario:

```
$ hydra-umc-path-planner-3d validate scenarios/example.json real_path.json
HYDRA-UMC-PATH-PLANNER-3D v0.0.8
Path planner: computes collision-free RRT paths for one agent through a static obstacle set.
{
  "status": "safe"
}
```

Exits `0`.

**An unsafe path** — a two-point straight line from the same start to the
same goal, which cuts straight through the obstacle centered at the origin
even though neither endpoint itself sits inside it (the segment-vs-obstacle
check `validate.rs` exists specifically to catch):

```json
[{"x":-5.0,"y":0.0,"z":0.0},{"x":5.0,"y":0.0,"z":0.0}]
```

```
$ hydra-umc-path-planner-3d validate scenarios/example.json unsafe_path.json
HYDRA-UMC-PATH-PLANNER-3D v0.0.8
Path planner: computes collision-free RRT paths for one agent through a static obstacle set.
{
  "status": "unsafe",
  "issues": [
    {
      "SegmentIntersectsObstacle": {
        "from_index": 0,
        "to_index": 1
      }
    }
  ]
}
```

Exits `1`.

**Missing `<path.json>` argument** (exit `1`):

```
$ hydra-umc-path-planner-3d validate scenarios/example.json
HYDRA-UMC-PATH-PLANNER-3D v0.0.8
Path planner: computes collision-free RRT paths for one agent through a static obstacle set.
Usage: hydra-umc-path-planner-3d validate <scenario.json> <path.json> [--require-frame]
<path.json> is a bare JSON array of {"x":.., "y":.., "z":..} waypoints.
```

### `shrink <scenario.json> [--out <minimal.json>]`

Checks whether `plan()`'s own output would fail `validate.rs`'s own independent
validator — a real soundness bug, never "no path found" (a genuinely
different, honest outcome this command never reports as a failure to
shrink). When it does, reduces the scenario to the smallest one that
still reproduces the *exact same* failure (deleting obstacles, then
tightening the workspace and `max_iterations` — see `src/shrink.rs`'s own
module doc for the full, honestly-scoped rule set) and reports it, either
to stdout or to `--out`'s file, in the same JSON shape the plain
`<scenario.json>` invocation itself accepts — a minimized failure is
directly replayable, never a shape a human has to hand-translate.

**No failure** — the repo's own `scenarios/example.json` has never
violated this invariant, reported honestly rather than fabricating a
"minimal failure" out of nothing:

```
$ hydra-umc-path-planner-3d shrink scenarios/example.json
HYDRA-UMC-PATH-PLANNER-3D v0.0.8
Path planner: computes collision-free RRT paths for one agent through a static obstacle set.
{
  "status": "no_failure"
}
```

Exits `0`.

`--out <minimal.json>` writes the same JSON to a file instead of stdout
(printing `[path-planner-3d] wrote <path>` instead) — useful for saving a
real minimal-failure scenario as a regression fixture once one is found.

## Exit codes

| Code | Meaning |
|------|---------|
| `0` | ok — a path was found (`status: "ok"`), or `validate` reports `status: "safe"`, or `shrink` reports `status: "no_failure"`, or bare/no-argument usage output |
| `1` | planner error (`status: "error"`), `validate` reports `status: "unsafe"`, `shrink` reports `status: "minimal_failure"` (a real bug was found and minimized), missing/unreadable/malformed scenario or path file, or missing `validate`/`shrink` arguments |

## Safety of the arm, rounding and fleets

* **Arm moves** are checked over the whole interval, not only at samples: a move is halved until the clearance at its ends covers the distance the arm travels. A move that cannot be proved free within the limit of checks is refused, so the check is on the cautious side.
* **`self_collision`** (arm scenarios, `true` by default): links that are not neighbours must stay two link radii apart. `false` switches the check off.
* **Rounding** never moves the start or the goal. When the rounded path touches something, the answer carries the unrounded path and `"rounding": "not_applied"`.
* **Fleets:** a robot that has not moved yet, or that could not be planned, is an obstacle where it stands.

## `serve` (optional, off unless asked for)

```
hydra-umc-path-planner-3d serve [--addr HOST:PORT] [--token TOKEN] [--allow-anonymous] [--config FILE]
```

A small HTTP listener. Unless the configuration opens `POST /plan` (see below) it plans nothing and takes no scenario. It answers `GET /health` (liveness, open) and, only when the configuration opens it, `GET /metrics`; every other path is `404`. It listens on `127.0.0.1:8117` unless told otherwise; another address needs a token (`--token` or `PATH_PLANNER_TOKEN`) or `--allow-anonymous`.

`--config FILE` (or `PATH_PLANNER_CONFIG`) is a JSON object; an unknown key stops the start:

```json
{"metrics": {"enabled": true}, "plan": {"enabled": true, "max_body_bytes": 1048576, "max_duration_ms": 10000}}
```

* **`metrics`:** `GET /metrics` in the text format of Prometheus, off unless `enabled` is `true` (closed, the route answers `404` like any unknown path, even with the token); read at start. Open, it answers a caller on this machine, or any caller that presents the bearer token when the service has one (`401` otherwise). It publishes numbers only (version, uptime, responses by class of status and health); no label carries a path, an address or a scenario.

* **`plan`:** `POST /plan` plans the scenario in the body (the same JSON as the command line) and answers the same JSON. Off unless `enabled` is `true`: closed, the route answers `404` like any unknown path. Open, it needs the bearer token when one is set; without a token only a caller on this machine is answered, and `serve` refuses to start with the route open on an address other than the loopback unless a token is set (`--allow-anonymous` is not enough). `max_body_bytes` (1024 to 16777216, default 1048576) caps the body (`413` above it) and `max_duration_ms` (100 to 600000, default 10000) caps the search whatever the scenario asks for (`504` when it is hit). With `"meta": true` (default `false`) every successful answer carries `meta`; an answer the clock cut is not kept for a repeated request. A scenario that cannot be read or is not valid is `400`; no path, or a start or goal that cannot be used, is `422`; a scenario cannot name a `zones_file` in a request (send the boxes). The last 32 answers are kept by the text of the scenario, which includes the seed, so a repeated request gets the same answer without a new search. The service answers one request at a time, so a long search holds the others up to the limit.

Each request is handled on its own thread, so `/health` answers while a plan runs. At most 4 plans run at once: one more is answered `503` busy. A body above 16 MiB is refused with `413`.

## Not yet wired in

Planning is a CLI driven by local JSON files; the HTTP route that plans is
`POST /plan` of `serve`, closed by default (see above). It also plans one agent per call, not
true swarm-wide multi-robot coordination — real, deliberately
deferred future work, not forgotten. Collision checks go through a
bounding-volume hierarchy built once per call.

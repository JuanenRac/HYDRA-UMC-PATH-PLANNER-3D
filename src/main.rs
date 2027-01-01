// HYDRA-UMC-PATH-PLANNER-3D - entry point
// Copyright (C) 2026 JuanenRac (Electro Hobby 3D) <electrohobby3d@gmail.com>
// GPL-3.0-or-later - see LICENSE
//
// Real single-agent RRT collision-free path search (src/rrt.rs), driven
// by a JSON scenario file - not yet a network service. Why a CLI first:
// exposing this over HTTP or the ecosystem's shared gRPC contract
// (hydra.common.v1, see HYDRA-UMC-ORCHESTRATOR/proto/) is a real
// decision (which protocol, what message shape) that deserves its own
// pass once a real caller (HYDRA-UMC-JOB-DISPATCHER) is ready to
// integrate against it. Proving the planning algorithm itself correct,
// with a scriptable interface that's still genuinely usable today, came
// first.
//
// What this does NOT do yet, honestly: multi-robot synchronized
// planning (one agent per call, not the swarm-wide 32+ robot
// coordination the README describes), RRT* rewiring for path
// optimality, and octree-accelerated collision checks at scale - real,
// deliberately deferred future work, not forgotten.

mod arm;
mod fleet;
mod geometry;
mod host_guard;
mod kdtree;
mod obstacle;
mod rng;
mod rrt;
mod semantics;
mod server;
mod service_metrics;
mod shrink;
mod validate;
mod zones;

#[cfg(test)]
mod corpus;

use geometry::Vec3;
use obstacle::{Obstacle, Solid};
use rrt::{plan_counted, PlanError, PlannerConfig, SearchStats, Workspace};
use serde::{Deserialize, Serialize};
use shrink::{planner_output_is_unsafe, shrink_scenario};
use std::env;
use std::fs;
use std::process::ExitCode;
use validate::{check_endpoints, check_frame_required, validate_path_with_boxes, PathSafetyIssue};

const VERSION: &str = env!("CARGO_PKG_VERSION");

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Scenario {
    start: Vec3,
    goal: Vec3,
    #[serde(default)]
    obstacles: Vec<Obstacle>,
    /// Box obstacles (opposite corners `min` and `max`, in metres), next to the spheres.
    #[serde(default)]
    boxes: Vec<Solid>,
    /// A zones file of HYDRA-UMC-SAFETY-ZONES: its danger zones (boxes) are avoided like `boxes` (see zones.rs). A relative path is read from the working directory.
    #[serde(default)]
    zones_file: Option<String>,
    workspace: Workspace,
    #[serde(default)]
    config: Option<PlannerConfig>,
    #[serde(default)]
    seed: Option<u64>,
    #[serde(default)]
    frame: Option<String>,
    /// Decimals of the coordinates in the result (0 to 12). Absent: the coordinates are written as computed. The unit of every coordinate is the metre.
    #[serde(default)]
    output_decimals: Option<u8>,
    /// Adds `meta` to a successful answer: the seed, the iterations, why the search stopped. Off by default.
    #[serde(default)]
    output_meta: bool,
}

/// With what a path was obtained and why the search stopped.
#[derive(Serialize)]
struct PlanMeta {
    seed: u64,
    iterations: u32,
    tree_nodes: usize,
    /// "goal", "iterations" or "deadline"
    stopped_by: &'static str,
    robot_radius: f64,
    planner_version: &'static str,
    /// Only when the clock cut the search: the same scenario and seed may give another path.
    #[serde(skip_serializing_if = "Option::is_none")]
    deterministic: Option<bool>,
}

impl PlanMeta {
    fn new(stats: SearchStats, seed: u64, robot_radius: f64) -> Self {
        PlanMeta {
            seed,
            iterations: stats.iterations,
            tree_nodes: stats.tree_nodes,
            stopped_by: stats.stopped_by,
            robot_radius,
            planner_version: VERSION,
            deterministic: (stats.stopped_by == "deadline").then_some(false),
        }
    }
}

/// The highest number of decimals `output_decimals` accepts.
const MAX_OUTPUT_DECIMALS: u8 = 12;

/// The inner waypoints of `path` with `decimals` decimals; the start and the goal are never moved.
fn round_path(path: &[Vec3], decimals: u8) -> Vec<Vec3> {
    let scale = 10f64.powi(i32::from(decimals));
    let round = |v: f64| (v * scale).round() / scale;
    let last = path.len().saturating_sub(1);
    path.iter()
        .enumerate()
        .map(|(index, &p)| {
            if index == 0 || index == last {
                p
            } else {
                Vec3 {
                    x: round(p.x),
                    y: round(p.y),
                    z: round(p.z),
                }
            }
        })
        .collect()
}

/// The path to give out: rounded when asked for and still safe, otherwise as computed. The second value is `Some("not_applied")` when rounding
/// was asked for and refused because the rounded path no longer passes the validator.
fn output_path(
    path: Vec<Vec3>,
    decimals: Option<u8>,
    obstacles: &[Obstacle],
    boxes: &[Solid],
    workspace: &Workspace,
    robot_radius: f64,
) -> (Vec<Vec3>, Option<&'static str>) {
    let Some(decimals) = decimals else {
        return (path, None);
    };
    let rounded = round_path(&path, decimals);
    if validate_path_with_boxes(&rounded, obstacles, boxes, workspace, robot_radius).is_empty() {
        (rounded, None)
    } else {
        eprintln!(
            "[path-planner-3d] the path rounded to {decimals} decimals is not safe: it is written as computed"
        );
        (path, Some("not_applied"))
    }
}

impl Scenario {
    /// The boxes of the scenario: its own `boxes` and the danger zones of its `zones_file`.
    fn all_boxes(&self) -> Result<Vec<Solid>, String> {
        let mut boxes = self.boxes.clone();
        if let Some(path) = &self.zones_file {
            let text = fs::read_to_string(path)
                .map_err(|e| format!("could not read the zones file {path}: {e}"))?;
            boxes.extend(zones::danger_boxes(&text)?);
        }
        Ok(boxes)
    }

    /// Fills in the same defaults the bare invocation already applies
    /// (`config` -> `PlannerConfig::default()`, `seed` -> `1`), turning
    /// this sparse, hand-authorable shape into shrink.rs's always-fully-
    /// resolved one.
    fn resolve(self) -> shrink::Scenario {
        shrink::Scenario {
            start: self.start,
            goal: self.goal,
            obstacles: self.obstacles,
            workspace: self.workspace,
            config: self.config.unwrap_or_default(),
            seed: self.seed.unwrap_or(1),
            frame: self.frame,
        }
    }
}

#[derive(Serialize)]
#[serde(tag = "status")]
enum PlanOutcome {
    #[serde(rename = "ok")]
    Ok {
        path: Vec<Vec3>,
        #[serde(skip_serializing_if = "Option::is_none")]
        frame: Option<String>,
        #[serde(skip_serializing_if = "Option::is_none")]
        meta: Option<PlanMeta>,
        /// "not_applied" when `output_decimals` would have made the path unsafe
        #[serde(skip_serializing_if = "Option::is_none")]
        rounding: Option<&'static str>,
    },
    #[serde(rename = "error")]
    Error { reason: String },
}

const MAX_FRAME_NAME_LEN: usize = 64;

/// The frame name a scenario declares, if any. It is a label carried into
/// the result so a caller can check the path is in the frame it expects; it
/// never changes a coordinate. An empty or over-long name is refused rather
/// than passed on.
fn checked_frame(frame: Option<&str>) -> Result<Option<String>, String> {
    match frame {
        None => Ok(None),
        Some(name) if name.trim().is_empty() => Err("frame must not be empty".to_string()),
        Some(name) if name.len() > MAX_FRAME_NAME_LEN => {
            Err(format!("frame must be at most {MAX_FRAME_NAME_LEN} bytes"))
        }
        Some(name) => Ok(Some(name.to_string())),
    }
}

fn plan_error_reason(e: PlanError) -> String {
    match e {
        PlanError::StartInsideObstacle => "start_inside_obstacle".to_string(),
        PlanError::GoalInsideObstacle => "goal_inside_obstacle".to_string(),
        PlanError::StartOutsideWorkspace => "start_outside_workspace".to_string(),
        PlanError::GoalOutsideWorkspace => "goal_outside_workspace".to_string(),
        PlanError::NoPathFound => "no_path_found".to_string(),
        PlanError::TimeLimitExceeded => "time_limit_exceeded".to_string(),
        // carries the real, specific reason (which numeric
        // input was invalid) instead of a single generic label - an
        // operator seeing this in the JSON output can tell exactly what
        // to fix in the scenario file.
        PlanError::InvalidInput(reason) => format!("invalid_input: {reason:?}"),
    }
}

#[derive(Serialize)]
#[serde(tag = "status")]
enum ValidateOutcome {
    #[serde(rename = "safe")]
    Safe {
        #[serde(skip_serializing_if = "Option::is_none")]
        frame: Option<String>,
    },
    #[serde(rename = "unsafe")]
    Unsafe { issues: Vec<PathSafetyIssue> },
}

/// A path file: the bare array of waypoints, or an object with a `path` and
/// the `frame` they are in (the output of the planner is one, so it can be
/// handed back as it is; its other fields are ignored).
#[derive(Deserialize)]
#[serde(untagged)]
enum PathFile {
    Bare(Vec<Vec3>),
    Framed {
        path: Vec<Vec3>,
        #[serde(default)]
        frame: Option<String>,
    },
}

/// Validates an ALREADY-COMPUTED path (e.g. cached/replayed, or relayed
/// from another process) against a scenario's CURRENT obstacles and
/// workspace, without running a new search - a fail-safe re-check
/// before a robot actually executes the path for real. New subcommand
/// alongside the unchanged bare `<scenario.json>` invocation.
fn run_validate(scenario_path: &str, path_path: &str, require_frame: bool) -> ExitCode {
    let scenario_raw = match fs::read_to_string(scenario_path) {
        Ok(raw) => raw,
        Err(e) => {
            eprintln!("[path-planner-3d] could not read {scenario_path}: {e}");
            return ExitCode::FAILURE;
        }
    };
    let scenario: Scenario = match serde_json::from_str(&scenario_raw) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("[path-planner-3d] could not parse {scenario_path}: {e}");
            return ExitCode::FAILURE;
        }
    };

    let path_raw = match fs::read_to_string(path_path) {
        Ok(raw) => raw,
        Err(e) => {
            eprintln!("[path-planner-3d] could not read {path_path}: {e}");
            return ExitCode::FAILURE;
        }
    };
    let (path, path_frame): (Vec<Vec3>, Option<String>) = match serde_json::from_str(&path_raw) {
        Ok(PathFile::Bare(path)) => (path, None),
        Ok(PathFile::Framed { path, frame }) => (path, frame),
        Err(e) => {
            eprintln!("[path-planner-3d] could not parse {path_path}: {e}");
            return ExitCode::FAILURE;
        }
    };

    let frame = match checked_frame(scenario.frame.as_deref()) {
        Ok(frame) => frame,
        Err(reason) => {
            eprintln!("[path-planner-3d] invalid scenario {scenario_path}: {reason}");
            return ExitCode::FAILURE;
        }
    };
    let robot_radius = scenario.config.unwrap_or_default().robot_radius;
    let boxes = match scenario.all_boxes() {
        Ok(boxes) => boxes,
        Err(reason) => {
            eprintln!("[path-planner-3d] invalid scenario {scenario_path}: {reason}");
            return ExitCode::FAILURE;
        }
    };
    let mut issues = validate_path_with_boxes(
        &path,
        &scenario.obstacles,
        &boxes,
        &scenario.workspace,
        robot_radius,
    );
    issues.extend(check_endpoints(&path, scenario.start, scenario.goal));
    if path_frame.is_none() && frame.is_some() && !require_frame {
        eprintln!(
            "[path-planner-3d] the path declares no frame but the scenario is in {:?}: it is taken as being in that frame (add --require-frame to refuse it)",
            frame
        );
    }
    let frame_issues = check_frame_required(path_frame.as_deref(), frame.as_deref(), require_frame);
    if !frame_issues.is_empty() {
        eprintln!(
            "[path-planner-3d] the path is in frame {:?} but the scenario is in {:?}",
            path_frame, frame
        );
    }
    issues.extend(frame_issues);
    let is_safe = issues.is_empty();
    let outcome = if is_safe {
        ValidateOutcome::Safe { frame }
    } else {
        ValidateOutcome::Unsafe { issues }
    };

    match serde_json::to_string_pretty(&outcome) {
        Ok(json) => println!("{json}"),
        Err(e) => {
            eprintln!("[path-planner-3d] could not serialize result: {e}");
            return ExitCode::FAILURE;
        }
    }

    if is_safe {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

#[derive(Serialize)]
#[serde(tag = "status")]
enum ShrinkOutcome {
    /// this project's own literal acceptance point, made explicit rather than
    /// implied: a scenario that never actually violated the planner's
    /// own safety invariant has nothing to shrink - reported honestly,
    /// never fabricated into a fake "minimal failure".
    #[serde(rename = "no_failure")]
    NoFailure,
    #[serde(rename = "minimal_failure")]
    MinimalFailure {
        issues: Vec<PathSafetyIssue>,
        scenario: Box<shrink::Scenario>,
    },
}

/// ("Verificador independiente y reduccion de casos fallidos"): given
/// a scenario where `plan()`'s own output fails its own independent
/// validator (a real soundness bug, not "no path found" - see
/// shrink::planner_output_is_unsafe's own doc), reduces it to the
/// smallest scenario that still reproduces the EXACT SAME failure and
/// reports it - to stdout, or to `out_path` when given, always in the
/// same JSON shape the plain CLI invocation itself accepts, so the
/// minimized case is directly replayable.
/// Plans several robots in the order of their priority (see fleet.rs): the earlier robots' paths are kept clear by the later ones, in space and,
/// with a `timing` section, in time (each robot then also gets the time it departs and the time it arrives).
fn run_fleet(fleet_path: &str) -> ExitCode {
    let raw = match fs::read_to_string(fleet_path) {
        Ok(raw) => raw,
        Err(e) => {
            eprintln!("[path-planner-3d] could not read {fleet_path}: {e}");
            return ExitCode::FAILURE;
        }
    };
    let fleet: fleet::Fleet = match serde_json::from_str(&raw) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("[path-planner-3d] could not parse {fleet_path}: {e}");
            return ExitCode::FAILURE;
        }
    };
    let plans = fleet::plan_fleet_scheduled(&fleet);
    let all_ok = plans.iter().all(|plan| plan.result.is_ok());
    let robots: Vec<serde_json::Value> = plans
        .into_iter()
        .map(|plan| match plan.result {
            Ok(path) => match plan.schedule {
                Some(schedule) => serde_json::json!({"id": plan.id, "status": "ok", "path": path,
                    "departs_at": schedule.departs_at, "arrives_at": schedule.arrives_at}),
                None => serde_json::json!({"id": plan.id, "status": "ok", "path": path}),
            },
            Err(e) => {
                serde_json::json!({"id": plan.id, "status": "error", "reason": plan_error_reason(e)})
            }
        })
        .collect();
    let outcome =
        serde_json::json!({"status": if all_ok { "ok" } else { "partial" }, "robots": robots});
    match serde_json::to_string_pretty(&outcome) {
        Ok(json) => println!("{json}"),
        Err(e) => {
            eprintln!("[path-planner-3d] could not serialize result: {e}");
            return ExitCode::FAILURE;
        }
    }
    if all_ok {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

/// The plan for a scenario given as text, for `POST /plan`: the HTTP status and the JSON body. The search is capped at `max_duration_ms`
/// whatever the scenario asks for; a scenario cannot name a zones file (a request must not make the service read a path of its own).
///
/// The last value is whether the answer may be kept and given again: one that depends on the clock may not.
fn plan_scenario_text(text: &str, max_duration_ms: u64, always_meta: bool) -> (u16, String, bool) {
    let fail = |status: u16, reason: String| -> (u16, String, bool) {
        let outcome = PlanOutcome::Error { reason };
        (
            status,
            serde_json::to_string(&outcome).unwrap_or_else(|_| "{}".to_string()),
            status != 504,
        )
    };
    let scenario: Scenario = match serde_json::from_str(text) {
        Ok(s) => s,
        Err(e) => {
            return fail(
                400,
                format!("invalid_input: could not parse the scenario: {e}"),
            )
        }
    };
    if scenario.zones_file.is_some() {
        return fail(
            400,
            "invalid_input: zones_file is not accepted in a request; send the boxes".to_string(),
        );
    }
    let frame = match checked_frame(scenario.frame.as_deref()) {
        Ok(frame) => frame,
        Err(reason) => return fail(400, format!("invalid_input: {reason}")),
    };
    if scenario
        .output_decimals
        .is_some_and(|d| d > MAX_OUTPUT_DECIMALS)
    {
        return fail(
            400,
            format!("invalid_input: output_decimals must be between 0 and {MAX_OUTPUT_DECIMALS}"),
        );
    }
    let mut config = scenario.config.unwrap_or_default();
    config.max_duration_ms = Some(
        config
            .max_duration_ms
            .map_or(max_duration_ms, |asked| asked.min(max_duration_ms)),
    );
    let seed = scenario.seed.unwrap_or(1);
    let robot_radius = config.robot_radius;
    match plan_counted(
        scenario.start,
        scenario.goal,
        &scenario.obstacles,
        &scenario.boxes,
        scenario.workspace,
        config,
        seed,
    ) {
        Ok((path, stats)) => {
            let (path, rounding) = output_path(
                path,
                scenario.output_decimals,
                &scenario.obstacles,
                &scenario.boxes,
                &scenario.workspace,
                robot_radius,
            );
            let outcome = PlanOutcome::Ok {
                path,
                rounding,
                frame,
                meta: (always_meta || scenario.output_meta)
                    .then(|| PlanMeta::new(stats, seed, robot_radius)),
            };
            (
                200,
                serde_json::to_string(&outcome).unwrap_or_else(|_| "{}".to_string()),
                stats.stopped_by != "deadline",
            )
        }
        Err(e) => {
            let status = match &e {
                PlanError::TimeLimitExceeded => 504,
                PlanError::InvalidInput(_) => 400,
                _ => 422,
            };
            fail(status, plan_error_reason(e))
        }
    }
}

/// Plans for an arm in the space of its joint angles (see arm.rs); the path is a list of angle vectors in radians.
fn run_arm(arm_path: &str) -> ExitCode {
    let raw = match fs::read_to_string(arm_path) {
        Ok(raw) => raw,
        Err(e) => {
            eprintln!("[path-planner-3d] could not read {arm_path}: {e}");
            return ExitCode::FAILURE;
        }
    };
    let scenario: arm::ArmScenario = match serde_json::from_str(&raw) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("[path-planner-3d] could not parse {arm_path}: {e}");
            return ExitCode::FAILURE;
        }
    };
    let result = arm::plan_arm(&scenario);
    let outcome = match &result {
        Ok(path) => serde_json::json!({"status": "ok", "path": path}),
        Err(e) => serde_json::json!({"status": "error", "reason": e.reason()}),
    };
    match serde_json::to_string_pretty(&outcome) {
        Ok(json) => println!("{json}"),
        Err(e) => {
            eprintln!("[path-planner-3d] could not serialize result: {e}");
            return ExitCode::FAILURE;
        }
    }
    if result.is_ok() {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

/// A file with a path of joint angles: the bare list, or an object with a `path` (the output of `arm` is one; its other fields are ignored).
#[derive(Deserialize)]
#[serde(untagged)]
enum ArmPathFile {
    Bare(Vec<Vec<f64>>),
    Wrapped { path: Vec<Vec<f64>> },
}

/// Checks an already computed path of joint angles against an arm scenario (see `arm::validate_arm_path`).
fn run_validate_arm(arm_path: &str, path_path: &str) -> ExitCode {
    let read =
        |file: &str| fs::read_to_string(file).map_err(|e| format!("could not read {file}: {e}"));
    let loaded = read(arm_path).and_then(|raw| {
        serde_json::from_str::<arm::ArmScenario>(&raw)
            .map_err(|e| format!("could not parse {arm_path}: {e}"))
    });
    let waypoints = read(path_path).and_then(|raw| match serde_json::from_str(&raw) {
        Ok(ArmPathFile::Bare(path)) | Ok(ArmPathFile::Wrapped { path }) => Ok(path),
        Err(e) => Err(format!("could not parse {path_path}: {e}")),
    });
    let (scenario, path) = match (loaded, waypoints) {
        (Ok(scenario), Ok(path)) => (scenario, path),
        (Err(reason), _) | (_, Err(reason)) => {
            eprintln!("[path-planner-3d] {reason}");
            return ExitCode::FAILURE;
        }
    };
    let (outcome, safe) = match arm::validate_arm_path(&scenario, &path) {
        Ok(issues) if issues.is_empty() => (serde_json::json!({"status": "safe"}), true),
        Ok(issues) => (
            serde_json::json!({"status": "unsafe", "issues": issues}),
            false,
        ),
        Err(e) => (
            serde_json::json!({"status": "error", "reason": e.reason()}),
            false,
        ),
    };
    println!("{outcome:#}");
    if safe {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn run_shrink(scenario_path: &str, out_path: Option<&str>) -> ExitCode {
    let raw = match fs::read_to_string(scenario_path) {
        Ok(raw) => raw,
        Err(e) => {
            eprintln!("[path-planner-3d] could not read {scenario_path}: {e}");
            return ExitCode::FAILURE;
        }
    };
    let scenario: Scenario = match serde_json::from_str(&raw) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("[path-planner-3d] could not parse {scenario_path}: {e}");
            return ExitCode::FAILURE;
        }
    };
    if !scenario.boxes.is_empty() || scenario.zones_file.is_some() {
        eprintln!(
            "[path-planner-3d] shrink does not handle box obstacles yet: {scenario_path} has a boxes list or a zones file"
        );
        return ExitCode::FAILURE;
    }
    let resolved = scenario.resolve();

    let outcome = match planner_output_is_unsafe(&resolved) {
        None => ShrinkOutcome::NoFailure,
        Some(_) => {
            let minimal = shrink_scenario(resolved, |s| planner_output_is_unsafe(s).is_some());
            // Re-derive the issues against the ACTUAL minimized scenario
            // (never reuse the original scenario's issue list) - the
            // real failure that survives shrinking is the one worth
            // reporting, and shrinking obstacles/workspace can change
            // which specific segments/waypoints it names.
            let issues = planner_output_is_unsafe(&minimal)
                .expect("shrink_scenario's own contract: its result must still satisfy is_failure");
            ShrinkOutcome::MinimalFailure {
                issues,
                scenario: Box::new(minimal),
            }
        }
    };

    let json = match serde_json::to_string_pretty(&outcome) {
        Ok(json) => json,
        Err(e) => {
            eprintln!("[path-planner-3d] could not serialize result: {e}");
            return ExitCode::FAILURE;
        }
    };

    match out_path {
        Some(path) => {
            if let Err(e) = fs::write(path, &json) {
                eprintln!("[path-planner-3d] could not write {path}: {e}");
                return ExitCode::FAILURE;
            }
            println!("[path-planner-3d] wrote {path}");
        }
        None => println!("{json}"),
    }

    match outcome {
        ShrinkOutcome::NoFailure => ExitCode::SUCCESS,
        // A real failure was found (and minimized) - non-zero so a CI
        // script invoking this directly notices, same convention the
        // bare invocation's own PlanOutcome::Error already uses.
        ShrinkOutcome::MinimalFailure { .. } => ExitCode::FAILURE,
    }
}

fn main() -> ExitCode {
    // The identity lines go to stderr: stdout carries the JSON result only,
    // so `planner scenario.json | jq` and a caller that reads the output
    // need not strip anything.
    eprintln!("HYDRA-UMC-PATH-PLANNER-3D v{VERSION}");
    eprintln!("Path planner: computes collision-free RRT paths for one agent through a static obstacle set.");

    let mut args: Vec<String> = env::args().collect();
    // Off unless asked for: one exit status (1) for every failure, as before. With --exit-codes a caller can tell the causes apart.
    let distinct_codes = args.iter().skip(1).any(|a| a == "--exit-codes");
    args.retain(|a| a != "--exit-codes");

    // serve is the only way the program listens on a network, and it is never started without being asked for.
    if args.get(1).map(String::as_str) == Some("serve") {
        return server::serve_command(&args[2..]);
    }

    if args.get(1).map(String::as_str) == Some("validate") {
        let (Some(scenario_path), Some(path_path)) = (args.get(2), args.get(3)) else {
            eprintln!("Usage: hydra-umc-path-planner-3d validate <scenario.json> <path.json> [--require-frame]");
            eprintln!(
                "<path.json> is a bare JSON array of {{\"x\":.., \"y\":.., \"z\":..}} waypoints."
            );
            return ExitCode::FAILURE;
        };
        let mut require_frame = false;
        for extra in &args[4..] {
            if extra == "--require-frame" {
                require_frame = true;
            } else {
                eprintln!("[path-planner-3d] unknown option for validate: {extra}");
                return ExitCode::FAILURE;
            }
        }
        return run_validate(scenario_path, path_path, require_frame);
    }

    if args.get(1).map(String::as_str) == Some("fleet") {
        let Some(fleet_path) = args.get(2) else {
            eprintln!("Usage: hydra-umc-path-planner-3d fleet <fleet.json>");
            eprintln!("<fleet.json> has the workspace, the fixed obstacles and the robots in the order of their priority.");
            return ExitCode::FAILURE;
        };
        return run_fleet(fleet_path);
    }

    if args.get(1).map(String::as_str) == Some("shrink") {
        let Some(scenario_path) = args.get(2) else {
            eprintln!(
                "Usage: hydra-umc-path-planner-3d shrink <scenario.json> [--out <minimal.json>]"
            );
            return ExitCode::FAILURE;
        };
        let out_path = if args.get(3).map(String::as_str) == Some("--out") {
            match args.get(4) {
                Some(p) => Some(p.as_str()),
                None => {
                    eprintln!("--out requires a file path");
                    return ExitCode::FAILURE;
                }
            }
        } else {
            None
        };
        return run_shrink(scenario_path, out_path);
    }

    if args.get(1).map(String::as_str) == Some("validate-arm") {
        let (Some(arm_path), Some(path_path), None) = (args.get(2), args.get(3), args.get(4))
        else {
            eprintln!(
                "Usage: hydra-umc-path-planner-3d validate-arm <arm-scenario.json> <path.json>"
            );
            return ExitCode::FAILURE;
        };
        return run_validate_arm(arm_path, path_path);
    }

    if args.get(1).map(String::as_str) == Some("arm") {
        let Some(arm_path) = args.get(2) else {
            eprintln!("Usage: hydra-umc-path-planner-3d arm <arm-scenario.json>");
            eprintln!("<arm-scenario.json> has the chain of joints, the start and goal angles in radians and the obstacles.");
            return ExitCode::FAILURE;
        };
        return run_arm(arm_path);
    }

    let Some(scenario_path) = args.get(1) else {
        eprintln!("Usage: hydra-umc-path-planner-3d <scenario.json>   (\"-\" reads the scenario from standard input; add --exit-codes for 1 no path, 2 invalid input, 3 time limit)");
        eprintln!("       hydra-umc-path-planner-3d validate <scenario.json> <path.json> [--require-frame]");
        eprintln!("       hydra-umc-path-planner-3d shrink <scenario.json> [--out <minimal.json>]");
        eprintln!("       hydra-umc-path-planner-3d validate-arm <arm-scenario.json> <path.json>");
        eprintln!("       hydra-umc-path-planner-3d serve [--addr HOST:PORT] [--token TOKEN] [--allow-anonymous] [--config FILE]   (off unless asked for; GET /health, and GET /metrics only when the configuration opens it)");
        eprintln!("See scenarios/example.json for the expected format.");
        return ExitCode::SUCCESS; // printing identity and usage is a valid no-arg invocation, not a failure
    };

    // "-" reads the scenario from standard input, so a caller can plan without a file in between.
    let read = if scenario_path == "-" {
        let mut text = String::new();
        std::io::Read::read_to_string(&mut std::io::stdin(), &mut text).map(|_| text)
    } else {
        fs::read_to_string(scenario_path)
    };
    let raw = match read {
        Ok(raw) => raw,
        Err(e) => {
            eprintln!("[path-planner-3d] could not read {scenario_path}: {e}");
            return failure_code("invalid_input", distinct_codes);
        }
    };

    let scenario: Scenario = match serde_json::from_str(&raw) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("[path-planner-3d] could not parse {scenario_path}: {e}");
            return failure_code("invalid_input", distinct_codes);
        }
    };

    let frame = match checked_frame(scenario.frame.as_deref()) {
        Ok(frame) => frame,
        Err(reason) => {
            let outcome = PlanOutcome::Error {
                reason: format!("invalid_input: {reason}"),
            };
            match serde_json::to_string_pretty(&outcome) {
                Ok(json) => println!("{json}"),
                Err(e) => eprintln!("[path-planner-3d] could not serialize result: {e}"),
            }
            return failure_code("invalid_input", distinct_codes);
        }
    };
    if scenario
        .output_decimals
        .is_some_and(|d| d > MAX_OUTPUT_DECIMALS)
    {
        let outcome = PlanOutcome::Error {
            reason: format!(
                "invalid_input: output_decimals must be between 0 and {MAX_OUTPUT_DECIMALS}"
            ),
        };
        if let Ok(json) = serde_json::to_string_pretty(&outcome) {
            println!("{json}");
        }
        return failure_code("invalid_input", distinct_codes);
    }
    let output_decimals = scenario.output_decimals;
    let config = scenario.config.unwrap_or_default();
    let seed = scenario.seed.unwrap_or(1);

    let boxes = match scenario.all_boxes() {
        Ok(boxes) => boxes,
        Err(reason) => {
            let outcome = PlanOutcome::Error {
                reason: format!("invalid_input: {reason}"),
            };
            if let Ok(json) = serde_json::to_string_pretty(&outcome) {
                println!("{json}");
            }
            return failure_code("invalid_input", distinct_codes);
        }
    };

    let robot_radius = config.robot_radius;
    let output_meta = scenario.output_meta;
    let outcome = match plan_counted(
        scenario.start,
        scenario.goal,
        &scenario.obstacles,
        &boxes,
        scenario.workspace,
        config,
        seed,
    ) {
        Ok((path, stats)) => {
            let (path, rounding) = output_path(
                path,
                output_decimals,
                &scenario.obstacles,
                &boxes,
                &scenario.workspace,
                robot_radius,
            );
            PlanOutcome::Ok {
                path,
                rounding,
                frame,
                meta: output_meta.then(|| PlanMeta::new(stats, seed, robot_radius)),
            }
        }
        Err(e) => PlanOutcome::Error {
            reason: plan_error_reason(e),
        },
    };

    let is_ok = matches!(outcome, PlanOutcome::Ok { .. });
    let failure_reason = match &outcome {
        PlanOutcome::Error { reason } => reason.clone(),
        PlanOutcome::Ok { .. } => String::new(),
    };
    match serde_json::to_string_pretty(&outcome) {
        Ok(json) => println!("{json}"),
        Err(e) => {
            eprintln!("[path-planner-3d] could not serialize result: {e}");
            return ExitCode::FAILURE;
        }
    }

    if is_ok {
        ExitCode::SUCCESS
    } else {
        failure_code(&failure_reason, distinct_codes)
    }
}

/// The exit status of a failed plan. Without `--exit-codes` it is always 1. With it: 1 no path was found, 2 the input was invalid
/// (an unreadable or malformed scenario, or a start or goal that cannot be used), 3 the time limit was hit.
fn failure_code(reason: &str, distinct: bool) -> ExitCode {
    if !distinct {
        return ExitCode::FAILURE;
    }
    match reason {
        "no_path_found" => ExitCode::from(1),
        "time_limit_exceeded" => ExitCode::from(3),
        _ => ExitCode::from(2),
    }
}

#[cfg(test)]
mod exit_code_tests {
    use super::*;

    #[test]
    fn without_the_switch_every_failure_is_one() {
        for reason in [
            "no_path_found",
            "time_limit_exceeded",
            "invalid_input",
            "start_inside_obstacle",
        ] {
            assert_eq!(
                format!("{:?}", failure_code(reason, false)),
                format!("{:?}", ExitCode::FAILURE)
            );
        }
    }

    #[test]
    fn with_the_switch_the_cause_is_told_apart() {
        assert_eq!(
            format!("{:?}", failure_code("no_path_found", true)),
            format!("{:?}", ExitCode::from(1))
        );
        assert_eq!(
            format!("{:?}", failure_code("time_limit_exceeded", true)),
            format!("{:?}", ExitCode::from(3))
        );
        assert_eq!(
            format!("{:?}", failure_code("goal_inside_obstacle", true)),
            format!("{:?}", ExitCode::from(2))
        );
        assert_eq!(
            format!("{:?}", failure_code("invalid_input", true)),
            format!("{:?}", ExitCode::from(2))
        );
    }
}

#[cfg(test)]
mod frame_tests {
    use super::*;

    #[test]
    fn no_frame_is_allowed_and_stays_absent() {
        assert_eq!(checked_frame(None), Ok(None));
    }

    #[test]
    fn a_named_frame_is_carried_unchanged() {
        assert_eq!(
            checked_frame(Some("robot_base")),
            Ok(Some("robot_base".to_string()))
        );
    }

    #[test]
    fn an_empty_or_over_long_frame_is_refused() {
        assert!(checked_frame(Some("")).is_err());
        assert!(checked_frame(Some("   ")).is_err());
        assert!(checked_frame(Some(&"x".repeat(MAX_FRAME_NAME_LEN + 1))).is_err());
        assert!(checked_frame(Some(&"x".repeat(MAX_FRAME_NAME_LEN))).is_ok());
    }

    #[test]
    fn the_frame_appears_in_the_output_only_when_given() {
        let with = serde_json::to_value(PlanOutcome::Ok {
            path: vec![],
            rounding: None,
            frame: Some("world".into()),
            meta: None,
        })
        .unwrap();
        assert_eq!(with["frame"], "world");
        let without = serde_json::to_value(PlanOutcome::Ok {
            path: vec![],
            rounding: None,
            frame: None,
            meta: None,
        })
        .unwrap();
        assert!(without.get("frame").is_none());
    }

    #[test]
    fn a_misspelt_or_unsupported_key_of_a_scenario_is_refused_by_name() {
        let base = r#""start":{"x":0,"y":0,"z":0},"goal":{"x":1,"y":0,"z":0},
            "workspace":{"min":{"x":-2,"y":-2,"z":-2},"max":{"x":2,"y":2,"z":2}}"#;
        for (extra, name) in [
            (r#""obstacle":[]"#, "obstacle"),
            (r#""config":{"robot_radious":0.2}"#, "robot_radious"),
            (
                r#""obstacles":[{"center":{"x":0,"y":0,"z":0},"radius":1,"margin":2}]"#,
                "margin",
            ),
        ] {
            let raw = format!("{{{base},{extra}}}");
            let error = serde_json::from_str::<Scenario>(&raw).err().expect(name);
            assert!(error.to_string().contains(name), "{error}");
        }
        let solid = format!(
            r#"{{{base},"boxes":[{{"min":{{"x":0,"y":0,"z":0}},"max":{{"x":1,"y":1,"z":1}},"inflate":1}}]}}"#
        );
        assert!(serde_json::from_str::<Scenario>(&solid).is_err());
    }

    #[test]
    fn a_scenario_file_may_declare_a_frame() {
        let raw = r#"{"start":{"x":0,"y":0,"z":0},"goal":{"x":1,"y":0,"z":0},
            "workspace":{"min":{"x":-2,"y":-2,"z":-2},"max":{"x":2,"y":2,"z":2}},"frame":"table"}"#;
        let scenario: Scenario = serde_json::from_str(raw).unwrap();
        assert_eq!(scenario.resolve().frame.as_deref(), Some("table"));
    }
}

#[cfg(test)]
mod output_path_tests {
    use super::*;

    fn cube() -> Workspace {
        Workspace {
            min: Vec3::new(-5.0, -5.0, -5.0),
            max: Vec3::new(5.0, 5.0, 5.0),
        }
    }

    #[test]
    fn rounding_never_moves_the_start_or_the_goal() {
        let path = vec![
            Vec3::new(0.04, 0.0, 0.0),
            Vec3::new(1.04, 1.04, 0.0),
            Vec3::new(2.04, 0.0, 0.0),
        ];
        let (given, rounding) = output_path(path.clone(), Some(1), &[], &[], &cube(), 0.1);
        assert_eq!(rounding, None);
        assert_eq!(given[0], path[0]);
        assert_eq!(given[1], Vec3::new(1.0, 1.0, 0.0));
        assert_eq!(given[2], path[2]);
    }

    #[test]
    fn a_rounding_that_would_cross_an_obstacle_is_not_applied() {
        // the middle waypoint passes over the sphere; rounded to whole metres it lands inside it
        let path = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.4, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
        ];
        let sphere = [Obstacle::new(Vec3::new(1.0, 0.0, 0.0), 0.2)];
        assert!(validate_path_with_boxes(&path, &sphere, &[], &cube(), 0.1).is_empty());
        let (given, rounding) = output_path(path.clone(), Some(0), &sphere, &[], &cube(), 0.1);
        assert_eq!(given, path);
        assert_eq!(rounding, Some("not_applied"));
    }
}

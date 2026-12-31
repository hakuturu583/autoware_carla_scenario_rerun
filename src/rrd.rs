//! Writing a parsed trajectory log as a Rerun recording.
//!
//! Everything temporal goes through `send_columns`, one call per entity and
//! component group, on two timelines: `frame` (the CARLA frame, a sequence)
//! and `sim_time` (the scenario clock, seconds). What does not change is
//! logged static, once. The layout follows ACS's in-process recorder:
//!
//! | entity | what |
//! |---|---|
//! | `/` | `ViewCoordinates` right-handed, z up (static) |
//! | `info` | the run: map, episode, format version, warm-up (static markdown) |
//! | `world/actors` | every vehicle and walker, a `Boxes3D` batch per tick; sizes, labels (`id type_id role`) and colours when the set of actors changes |
//! | `world/actors/velocity` | their velocities, `Arrows3D` from the box centres |
//! | `world/actors/events` | spawned / gone (at the `actor_gone` record's frame when there is one), `TextLog` |
//! | `world/ego/pose` | the ego's position and yaw (`Transform3D`): the chase view follows it |
//! | `world/ego/driven_path` | the ego's path (static `LineStrips3D`, a point every 0.5 m) |
//! | `world/ego/plan`, `world/ego/plan/points` | the ego's debug markers (`markers` records), held until the next |
//! | `world/ego/plan/previous` | while a plan is drawn, the one drawn before it (the previous `markers` record), grey: how far the new plan moved |
//! | `plan_profile/speed` | the current plan's speed against its time ahead (green), and the previous plan's (grey) when it is the step before, `LineStrips2D`; cleared with the markers |
//! | `plan/inference_seconds`, `plan/debug/<name>` | how long the policy took, and the diagnostics it surfaced, per plan (`Scalars`) |
//! | `scenario/turn_indicator` | the turn indicators the policy commanded (`StateChange`; a plan with no command leaves them) |
//! | `ego/speed_mps`, `ego/control` | the ego's speed, and throttle/steer/brake (`Scalars`) |
//! | `metrics/<key>` | each metric the run computed once it was over, per frame it was computed for (`metric` records, `Scalars`; NaN where it read nothing) |
//! | `metric_states/<key>` | each boolean or enum (string) metric the run computed, as states (`StateChange`, wherever it changed; `(no value)` where it read nothing) |
//! | `world/traffic_lights` | the light heads, wireframe boxes (static) |
//! | `world/traffic_lights/bulbs` | three bulbs per head (red, yellow, green), the one the state names lit |
//! | `world/traffic_lights/tags` | each light's Lanelet2 id (else `carla <id>`) and state, written above it in the light's colour |
//! | `world/traffic_lights/stops` | their stop-line waypoints (static `Points3D`) |
//! | `world/traffic_lights/stop_tags` | each stop-line waypoint's light, by name (static) |
//! | `world/traffic_lights/states` | the state changes, `TextLog` |
//! | `conditions/<role>/<index>` | 1 while a pass, fail or invalid condition is satisfied, 0 while not (`condition` records, carried forward) |
//! | `scenario/progress` | running, then the verdict (`StateChange`, for the state timeline view) |
//! | `scenario/actions/<label>` | each action's lifecycle (standby, start, running, end, complete), from the `action` records (`StateChange`) |
//! | `scenario/conditions/<role>/<label>` | satisfied / not satisfied, from the `condition` records (`StateChange`) |
//! | `scenario/traffic_lights/<id>` | each light's state over time (`StateChange`) |
//! | `scenario/events` | adversities, timed waypoint arrivals, collisions between other road users, walkers fallen, spawns and despawns, `TextLog` (a collision or a fall WARN) |
//! | `result`, `result/log`, `result/passed` | the verdict |
//! | `map/lanelet2/lane_boundaries`, `map/lanelet2/stop_lines` | the Lanelet2 map (static) |
//! | `map/lanelet2/crosswalks` | its crosswalks, filled (`Mesh3D`, static) |
//! | `diagnostics/...` | what the conversion skipped or could not find, `TextLog` WARN (static) |

use std::collections::{BTreeMap, HashMap, HashSet};
use std::path::Path;

use rerun::{
    Arrows3D, Boxes3D, Color, LineStrips2D, LineStrips3D, Mesh3D, Points3D, Quaternion, Scalars,
    SeriesLines, StateChange, StateConfiguration, TextDocument, TextLog, TimeColumn, Transform3D,
    ViewCoordinates,
};

use crate::generated as g;
use crate::map::{BoundaryKind, MapGeometry};
use crate::parse::{or_nan, vector, LightState, Parsed, Record, Ticks};
use crate::scene::{box_center, point32, quaternion};
use crate::{RecordingStream, RecordingStreamBuilder};

/// The application id recordings are made under (ACS's in-process recorder's).
pub const APPLICATION_ID: &str = "autoware_carla_scenario";
/// How far the ego moves between two points of its driven path, metres.
pub const DRIVEN_PATH_STEP_M: f64 = 0.5;
/// `role_name` values taken for the ego.
pub const EGO_ROLES: [&str; 2] = ["ego", "hero"];

const EGO_COLOR: [u8; 3] = [255, 64, 64];
const VEHICLE_COLOR: [u8; 3] = [64, 160, 255];
const WALKER_COLOR: [u8; 3] = [255, 200, 0];
const DRIVEN_PATH_COLOR: [u8; 3] = [255, 128, 0];
const STOP_LINE_COLOR: [u8; 3] = [255, 255, 255];
/// Dimmer than the painted lane lines.
const CROSSWALK_COLOR: [u8; 3] = [110, 110, 110];
const HOUSING_COLOR: [u8; 3] = [150, 150, 150];
/// The bulbs off: red, yellow, green, dimmed.
const BULB_DIM: [[u8; 3]; 3] = [[70, 0, 0], [70, 56, 0], [0, 62, 0]];
/// How far above a light's highest head its id and state are written, metres.
const LIGHT_TAG_HEIGHT_M: f64 = 0.8;
const RUNNING_COLOR: [u8; 3] = [64, 160, 255];
const PASSED_COLOR: [u8; 3] = [0, 200, 80];
const FAILED_COLOR: [u8; 3] = [230, 50, 50];
/// An invalid run is not a failure of the ego: not red. Lighter than [`UNSATISFIED_COLOR`].
const INVALID_COLOR: [u8; 3] = [185, 190, 200];
const START_COLOR: [u8; 3] = [255, 200, 0];
const END_COLOR: [u8; 3] = [255, 140, 0];
const UNSATISFIED_COLOR: [u8; 3] = [90, 90, 90];
/// A plan, as ACS draws its markers (`TRAJECTORY_COLOR`), and the one before it.
const PLAN_COLOR: [u8; 3] = [0, 255, 0];
const PREVIOUS_PLAN_COLOR: [u8; 3] = [160, 160, 160];
const TURN_LEFT_COLOR: [u8; 3] = [255, 170, 0];
const TURN_RIGHT_COLOR: [u8; 3] = [0, 170, 255];
const METRIC_TRUE_COLOR: [u8; 3] = [255, 170, 0];
const METRIC_FALSE_COLOR: [u8; 3] = [90, 90, 90];
const NO_VALUE_COLOR: [u8; 3] = [40, 40, 40];

fn rgb(c: [u8; 3]) -> Color {
    Color::from_rgb(c[0], c[1], c[2])
}

fn light_color(state: LightState) -> Color {
    rgb(match state {
        LightState::Red => [255, 0, 0],
        LightState::Yellow => [255, 200, 0],
        LightState::Green => [0, 220, 0],
        LightState::Off => [60, 60, 60],
        LightState::Unknown => [128, 128, 128],
    })
}

fn boundary_style(kind: BoundaryKind) -> ([u8; 3], f32) {
    match kind {
        BoundaryKind::Solid => ([220, 220, 220], 0.06),
        BoundaryKind::Dashed => ([160, 160, 160], 0.05),
        BoundaryKind::Curb => ([120, 120, 140], 0.08),
        BoundaryKind::Virtual => ([70, 70, 70], 0.03),
    }
}

/// The map to draw, placed in the recording's frame by `offset`
/// (`[ox, oy, z_offset]`, see [`crate::map`]).
pub struct MapLayer<'a> {
    pub geometry: &'a MapGeometry,
    pub offset: [f64; 3],
}

/// How far apart the points of the ego's path `draw_radius_m` measures from are, m.
const REACH_PATH_STEP_M: f64 = 2.0;

/// What the recording is made from, besides the parsed file.
pub struct Inputs<'a> {
    /// The recording id: the run's file stem.
    pub recording_id: &'a str,
    /// The verdict, when the file carries none (`_result.json`).
    pub result: Option<&'a g::ResultRecord>,
    pub map: Option<MapLayer<'a>>,
    /// Problems to show under `diagnostics` (as `(entity name, text)`).
    pub warnings: &'a [(String, String)],
    /// Write only what is this near the ego's trajectory, m; `None`: all of it.
    pub draw_radius_m: Option<f64>,
    /// Show the traffic lights' labels as the recording opens.
    pub traffic_light_labels: bool,
}

/// What was written.
#[derive(Clone, Debug, Default)]
pub struct Written {
    pub entities: usize,
}

type RrResult<T> = Result<T, String>;

fn err(e: impl std::fmt::Display) -> String {
    format!("rerun: {e}")
}

struct Writer {
    rec: RecordingStream,
    entities: usize,
}

impl Writer {
    fn columns<I>(&mut self, path: &str, frames: &[i64], times: &[f64], columns: I) -> RrResult<()>
    where
        I: IntoIterator<Item = rerun::SerializedComponentColumn>,
    {
        debug_assert_eq!(frames.len(), times.len());
        if frames.is_empty() {
            return Ok(());
        }
        self.entities += 1;
        self.rec
            .send_columns(
                path,
                [
                    TimeColumn::new_sequence("frame", frames.iter().copied()),
                    TimeColumn::new_duration_secs("sim_time", times.iter().copied()),
                ],
                columns,
            )
            .map_err(err)
    }

    fn fixed(&mut self, path: &str, archetype: &impl rerun::AsComponents) -> RrResult<()> {
        self.entities += 1;
        self.rec.log_static(path, archetype).map_err(err)
    }
}

/// Writes `parsed` to the recording file `out`.
pub fn write(out: &Path, parsed: &Parsed, inputs: &Inputs<'_>) -> RrResult<Written> {
    let rec = RecordingStreamBuilder::new(APPLICATION_ID)
        .recording_id(inputs.recording_id)
        .save(out)
        .map_err(err)?;
    let mut w = Writer { rec, entities: 0 };
    w.fixed("/", &ViewCoordinates::RIGHT_HAND_Z_UP())?;

    let mut actors: HashMap<u32, &g::ActorRecord> = HashMap::new();
    let mut lights: Vec<&g::TrafficLightRecord> = Vec::new();
    let mut markers: Vec<&g::MarkersRecord> = Vec::new();
    let mut plans: Vec<&g::PlanRecord> = Vec::new();
    let mut metrics: Vec<&g::MetricRecord> = Vec::new();
    let mut gone: Vec<&g::ActorGoneRecord> = Vec::new();
    let mut conditions: BTreeMap<(String, u64), Vec<&g::ConditionRecord>> = BTreeMap::new();
    let mut actions: BTreeMap<(String, u64), Vec<&g::ActionRecord>> = BTreeMap::new();
    let mut events: Vec<&Record> = Vec::new();
    let mut world = None;
    let mut map_record = None;
    let mut warmup = None;
    let mut result = None;
    for located in &parsed.records {
        match &located.record {
            Record::World(r) => world = world.or(Some(r)),
            Record::Map(r) => map_record = map_record.or(Some(&**r)),
            Record::Warmup(r) => warmup = warmup.or(Some(r)),
            Record::TrafficLight(r) => lights.push(r),
            Record::Actor(r) => {
                actors.entry(r.id.0).or_insert(r);
            }
            Record::ActorGone(r) => gone.push(r),
            Record::Markers(r) => markers.push(r),
            Record::Plan(r) => plans.push(r),
            Record::Metric(r) => metrics.push(r),
            Record::Condition(r) => {
                let role = match r.role {
                    g::ConditionRecordRole::Pass => "pass",
                    g::ConditionRecordRole::Fail => "fail",
                    g::ConditionRecordRole::Invalid => "invalid",
                };
                conditions
                    .entry((role.to_string(), r.index))
                    .or_default()
                    .push(r);
            }
            Record::Action(r) => {
                actions
                    .entry((r.phase.to_string(), r.index))
                    .or_default()
                    .push(r);
            }
            Record::Adversity(_)
            | Record::WaypointArrival(_)
            | Record::Collision(_)
            | Record::WalkerFallen(_)
            | Record::Spawn(_)
            | Record::Despawn(_) => events.push(&located.record),
            Record::Result(r) => result = Some(r),
            // Parsed, not drawn yet.
            Record::RearAxle(_) | Record::TurnIndicators(_) => {}
        }
    }
    let result = result.or(inputs.result);
    let kinds = metric_kinds(metrics.iter().copied());

    write_info(&mut w, parsed, world, map_record, warmup)?;
    let ticks = &parsed.ticks;
    let ego = ego_id(parsed, &actors);
    crate::layout::send(
        &w.rec,
        APPLICATION_ID,
        inputs.recording_id,
        ego.is_some(),
        !plans.is_empty(),
        kinds.kinds.values().any(|k| *k == MetricKind::Number),
        kinds.kinds.values().any(|k| *k != MetricKind::Number),
        inputs.traffic_light_labels,
    )?;
    let reach = ego.zip(inputs.draw_radius_m).map(|(ego, radius)| Reach {
        ego,
        radius,
        path: ego_path(ticks, ego),
    });
    let names = light_names(&lights, inputs.map.as_ref());
    let kept: Option<HashSet<u32>> = reach.as_ref().map(|reach| {
        lights
            .iter()
            .filter(|l| light_place(l).is_some_and(|[x, y]| reach.near_path([x, y, 0.0])))
            .map(|l| l.id.0)
            .collect()
    });
    if let Some(kept) = &kept {
        lights.retain(|l| kept.contains(&l.id.0));
    }
    write_actors(&mut w, ticks, &actors, &gone, reach.as_ref())?;
    if let Some(ego) = ego {
        write_ego(&mut w, ticks, ego)?;
    }
    write_lights(&mut w, ticks, &lights, &names, kept.as_ref())?;
    write_markers(&mut w, &markers)?;
    let cleared: Vec<&g::MarkersRecord> = markers
        .iter()
        .copied()
        .filter(|m| m.polylines.is_empty())
        .collect();
    write_plans(&mut w, &plans, &cleared)?;
    write_metrics(&mut w, &metrics, &kinds)?;
    write_conditions(&mut w, ticks, &conditions)?;
    if let Some(result) = result {
        write_result(&mut w, ticks, result)?;
    }
    write_progress(&mut w, ticks, result)?;
    write_condition_states(&mut w, &conditions)?;
    write_action_states(&mut w, &actions)?;
    write_light_states(&mut w, ticks, &names, kept.as_ref())?;
    write_events(
        &mut w,
        events.iter().filter_map(|r| event(r, &actors)).collect(),
    )?;
    if let Some(map) = &inputs.map {
        write_map(&mut w, map, reach.as_ref())?;
    }
    for (name, text) in inputs.warnings {
        w.fixed(
            &format!("diagnostics/{name}"),
            &TextLog::new(text.as_str()).with_level(rerun::TextLogLevel::WARN),
        )?;
    }
    w.rec.flush_blocking().map_err(err)?;
    Ok(Written {
        entities: w.entities,
    })
}

/// The first actor whose role is an ego's.
fn ego_id(parsed: &Parsed, actors: &HashMap<u32, &g::ActorRecord>) -> Option<u32> {
    parsed
        .records
        .iter()
        .find_map(|l| match &l.record {
            Record::Actor(a) if EGO_ROLES.contains(&a.role.to_lowercase().as_str()) => Some(a.id.0),
            _ => None,
        })
        .filter(|id| actors.contains_key(id))
}

fn write_info(
    w: &mut Writer,
    parsed: &Parsed,
    world: Option<&g::WorldRecord>,
    map: Option<&g::MapRecord>,
    warmup: Option<&g::WarmupRecord>,
) -> RrResult<()> {
    let mut md = String::from("# Run\n\n");
    if let Some(world) = world {
        md.push_str(&format!(
            "- CARLA map: `{}`\n- episode: {}\n- format version: {}\n",
            world.map,
            world.episode.0,
            world.schema_version.map_or(1, |v| v.get())
        ));
    }
    if let Some(map) = map {
        md.push_str(&format!(
            "- map source: {}\n",
            map.source.as_deref().unwrap_or("-")
        ));
        if let Some(l2) = &map.lanelet2 {
            md.push_str(&format!(
                "- Lanelet2: `{}` (sha256 {})\n",
                l2.path, *l2.sha256
            ));
        }
        if let Some(od) = &map.opendrive {
            md.push_str(&format!("- OpenDRIVE: `{}`\n", od.path));
        }
    }
    if let Some(warmup) = warmup {
        md.push_str(&format!(
            "- warm-up: {} ticks, frames {:?}..{}\n",
            warmup.ticks,
            warmup.start_frame.as_ref().map(|f| f.0),
            warmup.end_frame.0
        ));
    }
    md.push_str(&format!(
        "- ticks: {}\n- lines: {}\n",
        parsed.ticks.len(),
        parsed.lines
    ));
    w.fixed(
        "info",
        &TextDocument::new(md).with_media_type(rerun::MediaType::markdown()),
    )
}

fn actor_color(a: Option<&g::ActorRecord>) -> Color {
    rgb(match a {
        Some(a) if EGO_ROLES.contains(&a.role.to_lowercase().as_str()) => EGO_COLOR,
        Some(a) if a.type_id.starts_with("walker.") => WALKER_COLOR,
        _ => VEHICLE_COLOR,
    })
}

fn actor_label(id: u32, a: Option<&g::ActorRecord>) -> String {
    match a {
        Some(a) if a.role.is_empty() => format!("{id} {}", *a.type_id),
        Some(a) => format!("{id} {} {}", *a.type_id, a.role),
        None => format!("{id}"),
    }
}

/// The actor columns of one row of `world/actors`: the tick's rows, or (for
/// an `actor_gone` between written ticks) the previous tick's, less the gone.
struct ActorRows {
    frames: Vec<i64>,
    times: Vec<f64>,
    lengths: Vec<usize>,
    centers: Vec<[f32; 3]>,
    quats: Vec<Quaternion>,
    vectors: Vec<[f32; 3]>,
    change_frames: Vec<i64>,
    change_times: Vec<f64>,
    change_lengths: Vec<usize>,
    half_sizes: Vec<[f32; 3]>,
    labels: Vec<String>,
    colors: Vec<Color>,
    ev_frames: Vec<i64>,
    ev_times: Vec<f64>,
    ev_texts: Vec<String>,
    previous: Vec<u32>,
}

impl ActorRows {
    fn row(
        &mut self,
        ticks: &Ticks,
        actors: &HashMap<u32, &g::ActorRecord>,
        (frame, t): (i64, f64),
        rows: impl Iterator<Item = usize>,
        recorded_gone: &HashSet<u32>,
    ) {
        let mut ids = Vec::new();
        for r in rows {
            let id = ticks.actor_id[r];
            let [roll, pitch, yaw] = ticks.rotation[r];
            let q = quaternion(roll, pitch, yaw);
            let offset = actors.get(&id).map_or([0.0; 3], |a| {
                vector(&a.center).map(|c| if c.is_nan() { 0.0 } else { c })
            });
            let c = box_center(ticks.position[r], q, offset);
            self.centers.push([c[0] as f32, c[1] as f32, c[2] as f32]);
            self.quats.push(Quaternion::from_xyzw([
                q[0] as f32,
                q[1] as f32,
                q[2] as f32,
                q[3] as f32,
            ]));
            self.vectors.push(point32(ticks.velocity[r]));
            ids.push(id);
        }
        self.frames.push(frame);
        self.times.push(t);
        self.lengths.push(ids.len());
        if ids == self.previous {
            return;
        }
        self.change_frames.push(frame);
        self.change_times.push(t);
        self.change_lengths.push(ids.len());
        for id in &ids {
            let a = actors.get(id).copied();
            let e = a.map_or([0.5; 3], |a| {
                vector(&a.extent).map(|e| if e.is_nan() { 0.5 } else { e })
            });
            self.half_sizes
                .push([e[0] as f32, e[1] as f32, e[2] as f32]);
            self.labels.push(actor_label(*id, a));
            self.colors.push(actor_color(a));
        }
        // Spawned and gone, from who is on the road; an `actor_gone` record
        // says when itself.
        let spawned: Vec<u32> = ids
            .iter()
            .filter(|id| !self.previous.contains(id))
            .copied()
            .collect();
        for id in spawned {
            self.event(
                frame,
                t,
                format!("spawned {}", actor_label(id, actors.get(&id).copied())),
            );
        }
        let gone: Vec<u32> = self
            .previous
            .iter()
            .filter(|id| !ids.contains(id) && !recorded_gone.contains(id))
            .copied()
            .collect();
        for id in gone {
            self.event(
                frame,
                t,
                format!("gone {}", actor_label(id, actors.get(&id).copied())),
            );
        }
        self.previous = ids;
    }

    fn event(&mut self, frame: i64, t: f64, text: String) {
        self.ev_frames.push(frame);
        self.ev_times.push(t);
        self.ev_texts.push(text);
    }
}

fn write_actors(
    w: &mut Writer,
    ticks: &Ticks,
    actors: &HashMap<u32, &g::ActorRecord>,
    gone: &[&g::ActorGoneRecord],
    reach: Option<&Reach>,
) -> RrResult<()> {
    let n = ticks.actor_id.len();
    if n == 0 {
        return Ok(());
    }
    let mut a = ActorRows {
        frames: Vec::with_capacity(ticks.len()),
        times: Vec::with_capacity(ticks.len()),
        lengths: Vec::with_capacity(ticks.len()),
        centers: Vec::with_capacity(n),
        quats: Vec::with_capacity(n),
        vectors: Vec::with_capacity(n),
        change_frames: Vec::new(),
        change_times: Vec::new(),
        change_lengths: Vec::new(),
        half_sizes: Vec::new(),
        labels: Vec::new(),
        colors: Vec::new(),
        ev_frames: Vec::new(),
        ev_times: Vec::new(),
        ev_texts: Vec::new(),
        previous: Vec::new(),
    };
    let recorded_gone: HashSet<u32> = gone.iter().map(|g| g.id.0).collect();
    let mut gone = gone.to_vec();
    gone.sort_by_key(|g| g.frame.0);
    let mut next_gone = 0;
    for i in 0..ticks.len() {
        let frame = ticks.frame[i];
        // Gone on a tick the log left out (no vehicle or walker in it, or
        // before this one): the box goes then, not at the next written tick.
        while next_gone < gone.len() && gone[next_gone].frame.0 <= frame {
            let record = gone[next_gone];
            next_gone += 1;
            let label = actor_label(record.id.0, actors.get(&record.id.0).copied());
            a.event(record.frame.0, record.t, format!("gone {label}"));
            if record.frame.0 < frame && i > 0 && a.previous.contains(&record.id.0) {
                let left: Vec<usize> = ticks
                    .actors(i - 1)
                    .filter(|r| {
                        let id = ticks.actor_id[*r];
                        !gone[..next_gone]
                            .iter()
                            .any(|g| g.id.0 == id && g.frame.0 <= record.frame.0)
                    })
                    .collect();
                a.row(
                    ticks,
                    actors,
                    (record.frame.0, record.t),
                    left.into_iter(),
                    &recorded_gone,
                );
            }
        }
        a.row(
            ticks,
            actors,
            (frame, ticks.t[i]),
            ticks.actors(i).filter(|r| {
                reach.is_none_or(|reach| {
                    ticks.actor_id[*r] == reach.ego || reach.near_path(ticks.position[*r])
                })
            }),
            &recorded_gone,
        );
    }
    for record in &gone[next_gone..] {
        let label = actor_label(record.id.0, actors.get(&record.id.0).copied());
        a.event(record.frame.0, record.t, format!("gone {label}"));
    }
    let boxes = Boxes3D::update_fields()
        .with_centers(a.centers.iter().copied())
        .with_quaternions(a.quats)
        .columns(a.lengths.iter().copied())
        .map_err(err)?;
    w.columns("world/actors", &a.frames, &a.times, boxes)?;
    let looks = Boxes3D::update_fields()
        .with_half_sizes(a.half_sizes)
        .with_labels(a.labels)
        .with_colors(a.colors)
        .columns(a.change_lengths.iter().copied())
        .map_err(err)?;
    w.columns("world/actors", &a.change_frames, &a.change_times, looks)?;
    let arrows = Arrows3D::update_fields()
        .with_origins(a.centers)
        .with_vectors(a.vectors)
        .columns(a.lengths.iter().copied())
        .map_err(err)?;
    w.columns("world/actors/velocity", &a.frames, &a.times, arrows)?;
    let events = TextLog::update_fields()
        .with_many_text(a.ev_texts)
        .columns_of_unit_batches()
        .map_err(err)?;
    w.columns("world/actors/events", &a.ev_frames, &a.ev_times, events)
}

fn write_ego(w: &mut Writer, ticks: &Ticks, ego: u32) -> RrResult<()> {
    let (mut frames, mut times, mut speeds) = (Vec::new(), Vec::new(), Vec::new());
    let (mut translations, mut rotations) = (Vec::new(), Vec::new());
    let mut path: Vec<[f64; 3]> = Vec::new();
    for i in 0..ticks.len() {
        for r in ticks.actors(i) {
            if ticks.actor_id[r] != ego {
                continue;
            }
            let [vx, vy, vz] = ticks.velocity[r];
            frames.push(ticks.frame[i]);
            times.push(ticks.t[i]);
            speeds.push((vx * vx + vy * vy + vz * vz).sqrt());
            let p = crate::scene::point(ticks.position[r]);
            // The yaw alone: a chase eye that rolls and pitches with the car
            // shakes.
            let q = quaternion(0.0, 0.0, ticks.rotation[r][2]);
            translations.push([p[0] as f32, p[1] as f32, p[2] as f32]);
            rotations.push(Quaternion::from_xyzw([
                q[0] as f32,
                q[1] as f32,
                q[2] as f32,
                q[3] as f32,
            ]));
            let far = path.last().is_none_or(|last| {
                let d = [p[0] - last[0], p[1] - last[1], p[2] - last[2]];
                (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() >= DRIVEN_PATH_STEP_M
            });
            if far {
                path.push(p);
            }
        }
    }
    let pose = Transform3D::update_fields()
        .with_many_translation(translations)
        .with_many_quaternion(rotations)
        .columns_of_unit_batches()
        .map_err(err)?;
    w.columns(crate::layout::EGO_POSE, &frames, &times, pose)?;
    w.columns(
        "ego/speed_mps",
        &frames,
        &times,
        Scalars::new(speeds)
            .columns_of_unit_batches()
            .map_err(err)?,
    )?;
    if path.len() >= 2 {
        let strip: Vec<[f32; 3]> = path
            .iter()
            .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32])
            .collect();
        w.fixed(
            "world/ego/driven_path",
            &LineStrips3D::new([strip])
                .with_colors([rgb(DRIVEN_PATH_COLOR)])
                .with_radii([0.08]),
        )?;
    }
    let mine: Vec<_> = ticks.controls.iter().filter(|c| c.id == ego).collect();
    if !mine.is_empty() {
        w.fixed(
            "ego/control",
            &SeriesLines::new().with_names(["throttle", "steer", "brake"]),
        )?;
        let frames: Vec<i64> = mine.iter().map(|c| ticks.frame[c.tick as usize]).collect();
        let times: Vec<f64> = mine.iter().map(|c| ticks.t[c.tick as usize]).collect();
        let values: Vec<f64> = mine
            .iter()
            .flat_map(|c| [c.throttle, c.steer, c.brake])
            .collect();
        let columns = Scalars::new(values)
            .columns(std::iter::repeat_n(3, mine.len()))
            .map_err(err)?;
        w.columns("ego/control", &frames, &times, columns)?;
    }
    Ok(())
}

/// How far a Lanelet2 light or stop line may be from a CARLA light's heads
/// or stop waypoints (in plan) to be taken for it, metres.
pub const LIGHT_MATCH_M: f64 = 3.0;

/// Distance in plan from `p` to the polyline `line`.
fn plan_distance(p: [f64; 3], line: &[[f64; 3]]) -> f64 {
    let d = |a: [f64; 3], b: [f64; 3]| {
        let (vx, vy) = (b[0] - a[0], b[1] - a[1]);
        let len2 = vx * vx + vy * vy;
        let t = if len2 > 0.0 {
            (((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (p[0] - a[0] - t * vx).hypot(p[1] - a[1] - t * vy)
    };
    match line {
        [] => f64::INFINITY,
        [a] => d(*a, *a),
        _ => line
            .windows(2)
            .map(|w| d(w[0], w[1]))
            .fold(f64::INFINITY, f64::min),
    }
}

/// What each CARLA light is called: the ids of the Lanelet2 traffic-light
/// regulatory elements that are its (`1234` or `1234,1240`), else
/// `carla <id>`.
///
/// An element is a light's when one of its lights is within
/// [`LIGHT_MATCH_M`] of one of the light's heads, or one of its stop lines of
/// one of the light's stop waypoints; of several lights, the nearest's.
fn light_names(
    lights: &[&g::TrafficLightRecord],
    map: Option<&MapLayer<'_>>,
) -> HashMap<u32, String> {
    let mut ids: HashMap<u32, Vec<i64>> = HashMap::new();
    if let Some(map) = map {
        let [ox, oy, oz] = map.offset;
        let place = |line: &Vec<[f64; 3]>| -> Vec<[f64; 3]> {
            line.iter()
                .map(|p| [p[0] - ox, p[1] - oy, p[2] - oz])
                .collect()
        };
        // Each light's id, heads and stop waypoints, in the recording's frame.
        type Points = Vec<[f64; 3]>;
        let carla: Vec<(u32, Points, Points)> = lights
            .iter()
            .map(|l| {
                let heads = l
                    .boxes
                    .iter()
                    .map(|b| crate::scene::point([b.0 .0, b.0 .1, b.0 .2].map(or_nan)))
                    .collect();
                let stops = l
                    .stops
                    .iter()
                    .map(|s| crate::scene::point([s.0 .0, s.0 .1, s.0 .2].map(or_nan)))
                    .collect();
                (l.id.0, heads, stops)
            })
            .collect();
        for element in &map.geometry.traffic_lights {
            let bulbs: Vec<Vec<[f64; 3]>> = element.lights.iter().map(place).collect();
            let stop_lines: Vec<Vec<[f64; 3]>> = element.stop_lines.iter().map(place).collect();
            let nearest = |points: &[[f64; 3]], lines: &[Vec<[f64; 3]>]| {
                points
                    .iter()
                    .flat_map(|p| lines.iter().map(|l| plan_distance(*p, l)))
                    .fold(f64::INFINITY, f64::min)
            };
            let best = carla
                .iter()
                .map(|(id, heads, stops)| {
                    let d = nearest(heads, &bulbs).min(nearest(stops, &stop_lines));
                    (d, *id)
                })
                .filter(|(d, _)| *d <= LIGHT_MATCH_M)
                .min_by(|a, b| a.0.total_cmp(&b.0));
            if let Some((_, id)) = best {
                ids.entry(id).or_default().push(element.id);
            }
        }
    }
    lights
        .iter()
        .map(|l| {
            let id = l.id.0;
            let name = match ids.get(&id) {
                Some(found) => found
                    .iter()
                    .map(|e| e.to_string())
                    .collect::<Vec<_>>()
                    .join(","),
                None => format!("carla {id}"),
            };
            (id, name)
        })
        .collect()
}

/// A light's name, for a light the log did not describe too.
fn light_name(names: &HashMap<u32, String>, id: u32) -> String {
    names
        .get(&id)
        .cloned()
        .unwrap_or_else(|| format!("carla {id}"))
}

/// A light head's three bulbs, top to bottom: red, yellow, green; the one
/// the state names lit, the others dim.
fn bulb_colors(state: LightState) -> [Color; 3] {
    let dim = [rgb(BULB_DIM[0]), rgb(BULB_DIM[1]), rgb(BULB_DIM[2])];
    let lit = |i: usize| {
        let mut c = dim;
        c[i] = light_color(state);
        c
    };
    match state {
        LightState::Red => lit(0),
        LightState::Yellow => lit(1),
        LightState::Green => lit(2),
        LightState::Off => dim,
        LightState::Unknown => [light_color(state); 3],
    }
}

/// A light head, if all of it is known: x, y, z, its half sizes and its yaw.
fn head(b: &g::LightBox) -> Option<[f64; 7]> {
    let numbers = <[_; 7]>::from(b.0).map(or_nan);
    numbers.iter().all(|n| n.is_finite()).then_some(numbers)
}

/// Where a light is on the ground: its location, or, with that unknown, its
/// first known head.
fn light_place(light: &g::TrafficLightRecord) -> Option<[f64; 2]> {
    let [x, y, _] = vector(&light.location);
    let heads = light.boxes.iter().filter_map(head).map(|h| [h[0], h[1]]);
    std::iter::once([x, y])
        .chain(heads)
        .find(|p| p.iter().all(|c| c.is_finite()))
}

/// The lights, but for what is unknown of them (`null` in the log): a head or
/// a stop waypoint is left out, and the tag of a light that is nowhere.
fn write_lights(
    w: &mut Writer,
    ticks: &Ticks,
    lights: &[&g::TrafficLightRecord],
    names: &HashMap<u32, String>,
    kept: Option<&HashSet<u32>>,
) -> RrResult<()> {
    if lights.is_empty() {
        return Ok(());
    }
    let (mut centers, mut half_sizes, mut quats) = (Vec::new(), Vec::new(), Vec::new());
    let (mut bulbs, mut bulb_radii) = (Vec::new(), Vec::new());
    let (mut tags, mut stops, mut stop_labels) = (Vec::new(), Vec::new(), Vec::new());
    // Each light, how many heads it has, and whether it has a tag.
    let mut heads: Vec<(u32, usize, bool)> = Vec::new();
    for light in lights {
        let mut n = 0;
        let mut top = vector(&light.location)[2];
        for [x, y, z, ex, ey, ez, yaw] in light.boxes.iter().filter_map(head) {
            n += 1;
            centers.push(point32([x, y, z]));
            half_sizes.push([ex as f32, ey as f32, ez as f32]);
            let q = quaternion(0.0, 0.0, yaw);
            quats.push(Quaternion::from_xyzw([
                q[0] as f32,
                q[1] as f32,
                q[2] as f32,
                q[3] as f32,
            ]));
            // Three bulbs stacked in the head, a third of its height apart.
            let radius = (ex.min(ey).min(ez / 3.0) * 0.9) as f32;
            for k in [1.0, 0.0, -1.0] {
                bulbs.push(point32([x, y, z + k * ez * 2.0 / 3.0]));
                bulb_radii.push(radius);
            }
            top = top.max(z + ez);
        }
        let place = light_place(light).filter(|_| top.is_finite());
        if let Some([x, y]) = place {
            tags.push(point32([x, y, top + LIGHT_TAG_HEIGHT_M]));
        }
        heads.push((light.id.0, n, place.is_some()));
        for s in &light.stops {
            let [x, y, z] = [s.0 .0, s.0 .1, s.0 .2].map(or_nan);
            if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                continue;
            }
            stops.push(point32([x, y, z + 0.05]));
            stop_labels.push(names[&light.id.0].clone());
        }
    }
    if !centers.is_empty() {
        w.fixed(
            "world/traffic_lights",
            &Boxes3D::from_centers_and_half_sizes(centers, half_sizes)
                .with_quaternions(quats)
                .with_colors([rgb(HOUSING_COLOR)])
                .with_fill_mode(rerun::FillMode::MajorWireframe),
        )?;
        // Static but for the colours, which are the lights' states: a static
        // component would hide every temporal one.
        w.fixed(
            "world/traffic_lights/bulbs",
            &Points3D::new(bulbs).with_radii(bulb_radii),
        )?;
    }
    // Where each light's id and state is written; the text and its colour
    // (the light's) change with the state.
    let tagged = tags.len();
    if tagged > 0 {
        w.fixed(
            "world/traffic_lights/tags",
            &Points3D::new(tags)
                .with_radii([0.05])
                .with_show_labels(true),
        )?;
    }
    if !stops.is_empty() {
        // The labels are an entity of their own, so that they can be hidden
        // (layout::LIGHT_LABELS) and the stop lines still be seen.
        w.fixed(
            "world/traffic_lights/stop_tags",
            &Points3D::new(stops.iter().copied())
                .with_colors([rgb(STOP_LINE_COLOR)])
                .with_radii([0.05])
                .with_labels(stop_labels)
                .with_show_labels(true),
        )?;
        w.fixed(
            "world/traffic_lights/stops",
            &Points3D::new(stops)
                .with_colors([rgb(STOP_LINE_COLOR)])
                .with_radii([0.25]),
        )?;
    }
    let total: usize = heads.iter().map(|(_, n, _)| n).sum();
    let mut state: HashMap<u32, LightState> = HashMap::new();
    let (mut frames, mut times, mut colors, mut texts) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let (mut labels, mut label_colors) = (Vec::new(), Vec::new());
    let mut k = 0;
    while k < ticks.lights.len() {
        let tick = ticks.lights[k].tick;
        let mut changed = Vec::new();
        while k < ticks.lights.len() && ticks.lights[k].tick == tick {
            let c = ticks.lights[k];
            k += 1;
            if kept.is_some_and(|kept| !kept.contains(&c.id)) {
                continue;
            }
            state.insert(c.id, c.state);
            changed.push(format!("{}={:?}", light_name(names, c.id), c.state));
        }
        if changed.is_empty() {
            continue;
        }
        frames.push(ticks.frame[tick as usize]);
        times.push(ticks.t[tick as usize]);
        for (id, n, tag) in &heads {
            let s = state.get(id).copied().unwrap_or(LightState::Unknown);
            for _ in 0..*n {
                colors.extend(bulb_colors(s));
            }
            if *tag {
                labels.push(format!("{} {s}", names[id]));
                label_colors.push(light_color(s));
            }
        }
        texts.push(changed.join(", "));
    }
    if total > 0 {
        let columns = Points3D::update_fields()
            .with_colors(colors)
            .columns(std::iter::repeat_n(3 * total, frames.len()))
            .map_err(err)?;
        w.columns("world/traffic_lights/bulbs", &frames, &times, columns)?;
    }
    if tagged > 0 {
        let columns = Points3D::update_fields()
            .with_labels(labels)
            .with_colors(label_colors)
            .columns(std::iter::repeat_n(tagged, frames.len()))
            .map_err(err)?;
        w.columns("world/traffic_lights/tags", &frames, &times, columns)?;
    }
    let columns = TextLog::update_fields()
        .with_many_text(texts)
        .columns_of_unit_batches()
        .map_err(err)?;
    w.columns("world/traffic_lights/states", &frames, &times, columns)
}

/// What `draw_radius_m` keeps: what comes this near the ego's whole trajectory.
struct Reach {
    ego: u32,
    radius: f64,
    /// Where the ego has been, CARLA's frame, points [`REACH_PATH_STEP_M`] apart.
    path: Vec<[f64; 3]>,
}

impl Reach {
    /// Whether a point in CARLA's frame comes within the radius of the ego's path.
    fn near_path(&self, p: [f64; 3]) -> bool {
        self.near_segment(p, p)
    }

    /// Whether a segment in CARLA's frame comes within the radius of the ego's
    /// path, though neither of its ends may.
    fn near_segment(&self, a: [f64; 3], b: [f64; 3]) -> bool {
        match self.path.as_slice() {
            [] => false,
            [only] => segments_distance(a, b, *only, *only) <= self.radius,
            path => path
                .windows(2)
                .any(|q| segments_distance(a, b, q[0], q[1]) <= self.radius),
        }
    }

    /// Whether an area, given by its outline in CARLA's frame, comes within the
    /// radius of the ego's path, or has the path inside it.
    fn near_area(&self, outline: &[[f64; 3]]) -> bool {
        // A path that comes near no edge crosses none: all of it is inside, or none.
        edges(outline).any(|(a, b)| self.near_segment(*a, *b))
            || self.path.first().is_some_and(|p| contains(outline, p))
    }
}

/// The distance on the ground from a point to a segment.
fn point_segment_distance(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let length2 = dx * dx + dy * dy;
    let s = if length2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p[0] - a[0] - s * dx).hypot(p[1] - a[1] - s * dy)
}

/// The distance on the ground between two segments: nothing where they cross,
/// else the least from an end of one to the other.
fn segments_distance(a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]) -> f64 {
    let side = |p: [f64; 3], q: [f64; 3], r: [f64; 3]| {
        (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    };
    if side(a, b, c) * side(a, b, d) < 0.0 && side(c, d, a) * side(c, d, b) < 0.0 {
        return 0.0;
    }
    point_segment_distance(a, c, d)
        .min(point_segment_distance(b, c, d))
        .min(point_segment_distance(c, a, b))
        .min(point_segment_distance(d, a, b))
}

/// Whether two points are within `radius` of each other on the ground.
fn on_ground_within(a: [f64; 3], b: [f64; 3], radius: f64) -> bool {
    (a[0] - b[0]).hypot(a[1] - b[1]) <= radius
}

/// The ego's path, thinned: a radius is far longer than the step.
fn ego_path(ticks: &Ticks, ego: u32) -> Vec<[f64; 3]> {
    let mut path: Vec<[f64; 3]> = Vec::new();
    let mut last = None;
    for i in 0..ticks.len() {
        for r in ticks.actors(i) {
            if ticks.actor_id[r] != ego {
                continue;
            }
            let p = ticks.position[r];
            // Unknown on this tick.
            if !(p[0].is_finite() && p[1].is_finite()) {
                continue;
            }
            last = Some(p);
            if path
                .last()
                .is_none_or(|q| !on_ground_within(*q, p, REACH_PATH_STEP_M))
            {
                path.push(p);
            }
        }
    }
    if let Some(p) = last {
        path.push(p);
    }
    path
}

/// The runs of consecutive segments of `points` that `keep` keeps.
fn runs_within<T: Copy>(points: &[T], keep: impl Fn(&T, &T) -> bool) -> Vec<Vec<T>> {
    let mut runs = Vec::new();
    let mut run: Vec<T> = Vec::new();
    for pair in points.windows(2) {
        if keep(&pair[0], &pair[1]) {
            if run.is_empty() {
                run.push(pair[0]);
            }
            run.push(pair[1]);
        } else if !run.is_empty() {
            runs.push(std::mem::take(&mut run));
        }
    }
    if !run.is_empty() {
        runs.push(run);
    }
    runs
}

/// A polyline's points, but for those not wholly known (`null` in the log), as
/// the framework leaves them out of a plan's.
fn strip(line: &g::Polyline) -> Vec<[f32; 3]> {
    line.points
        .iter()
        .map(vector)
        .filter(|p| p.iter().all(|c| c.is_finite()))
        .map(point32)
        .collect()
}

fn write_markers(w: &mut Writer, markers: &[&g::MarkersRecord]) -> RrResult<()> {
    if markers.is_empty() {
        return Ok(());
    }
    let frames: Vec<i64> = markers.iter().map(|m| m.frame.0).collect();
    let times: Vec<f64> = markers.iter().map(|m| m.t).collect();
    let (mut strips, mut colors, mut radii, mut lengths) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let (mut points, mut point_colors, mut point_radii, mut point_lengths) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for m in markers {
        lengths.push(m.polylines.len());
        let mut dots = 0;
        for line in &m.polylines {
            let strip = strip(line);
            let (r, g_, b) = line.color.0;
            colors.push(Color::from_rgb(r, g_, b));
            radii.push((line.thickness / 2.0) as f32);
            if line.point_size > 0.0 {
                dots += strip.len();
                point_colors.extend(std::iter::repeat_n(Color::from_rgb(r, g_, b), strip.len()));
                point_radii.extend(std::iter::repeat_n(
                    (line.point_size / 2.0) as f32,
                    strip.len(),
                ));
                points.extend(strip.iter().copied());
            }
            strips.push(strip);
        }
        point_lengths.push(dots);
    }
    // An empty row clears what the previous one drew: markers hold until the
    // next record, and a record without polylines shows none.
    let columns = LineStrips3D::update_fields()
        .with_strips(strips)
        .with_colors(colors)
        .with_radii(radii)
        .columns(lengths)
        .map_err(err)?;
    w.columns("world/ego/plan", &frames, &times, columns)?;
    let columns = Points3D::update_fields()
        .with_positions(points)
        .with_colors(point_colors)
        .with_radii(point_radii)
        .columns(point_lengths)
        .map_err(err)?;
    w.columns("world/ego/plan/points", &frames, &times, columns)?;

    // While a plan is drawn, the one drawn before it, grey: stepping through
    // the run shows how far each new plan moved from the last.
    let (mut strips, mut lengths) = (Vec::new(), Vec::new());
    for (i, m) in markers.iter().enumerate() {
        let before: &[g::Polyline] = match i {
            0 => &[],
            _ if m.polylines.is_empty() => &[],
            _ => &markers[i - 1].polylines,
        };
        lengths.push(before.len());
        strips.extend(before.iter().map(strip));
    }
    let n = strips.len();
    let columns = LineStrips3D::update_fields()
        .with_strips(strips)
        .with_colors(std::iter::repeat_n(rgb(PREVIOUS_PLAN_COLOR), n))
        .with_radii(std::iter::repeat_n(0.04f32, n))
        .columns(lengths)
        .map_err(err)?;
    w.columns("world/ego/plan/previous", &frames, &times, columns)
}

/// A scenario event, as `scenario/events` logs it.
struct Event {
    frame: i64,
    t: f64,
    text: String,
    /// A collision or a fall: logged as a warning.
    warn: bool,
}

/// A number as `text` tells it, or `unknown` (`null` in the log).
fn known(number: Option<f64>, text: impl Fn(f64) -> String) -> String {
    number.map_or_else(|| "unknown".to_string(), text)
}

/// `label: text`, or `text` alone for what has no label.
fn labelled(label: &str, text: String) -> String {
    if label.is_empty() {
        text
    } else {
        format!("{label}: {text}")
    }
}

/// An entity a spawn or despawn names, and its actor as `world/actors` labels it.
fn entity_name(
    entity: &str,
    id: Option<&g::ActorId>,
    actors: &HashMap<u32, &g::ActorRecord>,
) -> String {
    match id {
        Some(id) => format!(
            "{entity} ({})",
            actor_label(id.0, actors.get(&id.0).copied())
        ),
        None => entity.to_string(),
    }
}

/// The event `record` is, or `None` for a record that is no event.
fn event(record: &Record, actors: &HashMap<u32, &g::ActorRecord>) -> Option<Event> {
    let (frame, t, text, warn) = match record {
        Record::Adversity(r) => {
            let mut text = format!(
                "adversity {} by {} at {} (p {:.3}, q {:.3}, weight {:.3}, {})",
                r.kind,
                r.agent,
                r.location,
                r.probability,
                r.is_probability,
                r.weight,
                if r.avoidable {
                    "avoidable"
                } else {
                    "unavoidable"
                },
            );
            if !r.victims.is_empty() {
                text.push_str(&format!(", victims {}", r.victims.join(" ")));
            }
            let response = r.response.to_string();
            if !response.is_empty() {
                text.push_str(&format!(", response {response}"));
            }
            (r.frame.0, r.t, labelled(&r.label, text), false)
        }
        Record::WaypointArrival(r) => {
            let text = format!(
                "{} reached waypoint {} ({} target, {} mode) at {:.2} s, {:+.2} s from {:.2} s",
                r.entity, r.vertex, r.kind, r.mode, r.actual_t, r.error_s, r.target_t
            );
            (r.frame.0, r.t, labelled(&r.label, text), false)
        }
        Record::Collision(r) => {
            let [a, b] = &r.actors;
            let [ia, ib] = &r.ids;
            let mut text = format!(
                "collision {}: {a} ({}) and {b} ({}), impulse {}",
                r.phase,
                ia.0,
                ib.0,
                known(r.impulse, |i| format!("{i:.1} N*s"))
            );
            if let Some(duration) = r.duration {
                text.push_str(&format!(", lasted {duration:.2} s"));
            }
            if r.ego {
                text.push_str(", the ego");
            }
            (r.frame.0, r.t, text, true)
        }
        Record::WalkerFallen(r) => {
            let text = format!(
                "walker {} {} fell (dropped {}, tilted {})",
                r.id.0,
                r.role,
                known(r.drop, |d| format!("{d:.2} m")),
                known(r.tilt, |t| format!("{t:.0} deg"))
            );
            (r.frame.0, r.t, text, true)
        }
        Record::Spawn(r) => {
            let text = format!("spawned {}", entity_name(&r.entity, r.id.as_ref(), actors));
            (r.frame.0, r.t, labelled(&r.label, text), false)
        }
        Record::Despawn(r) => {
            let text = format!(
                "despawned {} ({})",
                entity_name(&r.entity, r.id.as_ref(), actors),
                r.reason
            );
            (r.frame.0, r.t, labelled(&r.label, text), false)
        }
        _ => return None,
    };
    Some(Event {
        frame,
        t,
        text,
        warn,
    })
}

/// The scenario's events, in the order they happened, as one `TextLog`.
fn write_events(w: &mut Writer, mut events: Vec<Event>) -> RrResult<()> {
    events.sort_by_key(|e| e.frame);
    let frames: Vec<i64> = events.iter().map(|e| e.frame).collect();
    let times: Vec<f64> = events.iter().map(|e| e.t).collect();
    let levels: Vec<&str> = events
        .iter()
        .map(|e| {
            if e.warn {
                rerun::TextLogLevel::WARN
            } else {
                rerun::TextLogLevel::INFO
            }
        })
        .collect();
    let columns = TextLog::update_fields()
        .with_many_text(events.into_iter().map(|e| e.text))
        .with_many_level(levels)
        .columns_of_unit_batches()
        .map_err(err)?;
    w.columns("scenario/events", &frames, &times, columns)
}

/// A speed profile: `(dt, m/s)` points.
type Profile = Vec<[f32; 2]>;

/// One row of `plan_profile/speed`: the profiles drawn from `frame` on.
struct ProfileRow<'a> {
    frame: i64,
    t: f64,
    lines: Vec<(&'a Profile, [u8; 3])>,
}

/// A plan's speed against its time ahead: `(dt, m/s)` between each two
/// points, at their middle; nothing between two points planned for one time.
fn speed_profile(plan: &g::PlanRecord) -> Profile {
    plan.points
        .windows(2)
        .filter_map(|pair| {
            let (ta, xa, ya, za, _) = pair[0].0;
            let (tb, xb, yb, zb, _) = pair[1].0;
            let dt = tb - ta;
            (dt > 1e-6).then(|| {
                let d = ((xb - xa).powi(2) + (yb - ya).powi(2) + (zb - za).powi(2)).sqrt();
                [((ta + tb) / 2.0) as f32, (d / dt) as f32]
            })
        })
        .collect()
}

/// A series of scalars: the frames and times of its values.
#[derive(Default)]
struct Series {
    frames: Vec<i64>,
    times: Vec<f64>,
    values: Vec<f64>,
}

/// The `plan` records: the speed profiles (cleared with the markers,
/// `cleared`), the policy's timings and diagnostics, and its turn indicator
/// commands.
fn write_plans(
    w: &mut Writer,
    plans: &[&g::PlanRecord],
    cleared: &[&g::MarkersRecord],
) -> RrResult<()> {
    if plans.is_empty() {
        return Ok(());
    }
    let frames: Vec<i64> = plans.iter().map(|p| p.frame.0).collect();
    let times: Vec<f64> = plans.iter().map(|p| p.t).collect();

    // Each plan's speed over the one before it, when that is the plan just
    // before it in the same session; markers cleared without a plan clear it.
    let profiles: Vec<Profile> = plans.iter().map(|p| speed_profile(p)).collect();
    let mut rows: Vec<ProfileRow> = Vec::new();
    for (i, p) in plans.iter().enumerate() {
        let mut lines = Vec::new();
        if i > 0 && plans[i - 1].step.get() + 1 == p.step.get() {
            lines.push((&profiles[i - 1], PREVIOUS_PLAN_COLOR));
        }
        lines.push((&profiles[i], PLAN_COLOR));
        rows.push(ProfileRow {
            frame: p.frame.0,
            t: p.t,
            lines,
        });
    }
    for m in cleared {
        if !frames.contains(&m.frame.0) {
            rows.push(ProfileRow {
                frame: m.frame.0,
                t: m.t,
                lines: Vec::new(),
            });
        }
    }
    rows.sort_by_key(|r| r.frame);
    let row_frames: Vec<i64> = rows.iter().map(|r| r.frame).collect();
    let row_times: Vec<f64> = rows.iter().map(|r| r.t).collect();
    let lengths: Vec<usize> = rows.iter().map(|r| r.lines.len()).collect();
    let (strips, colors): (Vec<Profile>, Vec<Color>) = rows
        .iter()
        .flat_map(|r| &r.lines)
        .map(|(strip, color)| ((*strip).clone(), rgb(*color)))
        .unzip();
    let columns = LineStrips2D::update_fields()
        .with_strips(strips)
        .with_colors(colors)
        .columns(lengths)
        .map_err(err)?;
    w.columns("plan_profile/speed", &row_frames, &row_times, columns)?;

    w.fixed(
        "plan/inference_seconds",
        &SeriesLines::new().with_names(["inference seconds"]),
    )?;
    let columns = Scalars::new(
        plans
            .iter()
            .map(|p| p.inference_seconds.unwrap_or(f64::NAN)),
    )
    .columns_of_unit_batches()
    .map_err(err)?;
    w.columns("plan/inference_seconds", &frames, &times, columns)?;

    // One series per diagnostic, over the plans that surfaced it.
    let mut debug: BTreeMap<&str, Series> = BTreeMap::new();
    for p in plans {
        for (name, value) in &p.debug_scalars {
            let series = debug.entry(name.as_str()).or_default();
            series.frames.push(p.frame.0);
            series.times.push(p.t);
            series.values.push(value.unwrap_or(f64::NAN));
        }
    }
    let lanes = lane_names(
        debug
            .keys()
            .map(|name| (String::new(), *name, "_".to_string()))
            .collect(),
    );
    for ((name, series), lane) in debug.iter().zip(&lanes) {
        let path = format!("plan/debug/{lane}");
        w.fixed(&path, &SeriesLines::new().with_names([*name]))?;
        let columns = Scalars::new(series.values.iter().copied())
            .columns_of_unit_batches()
            .map_err(err)?;
        w.columns(&path, &series.frames, &series.times, columns)?;
    }

    // The indicators change only when a command does; 0 commands nothing.
    let (mut frames, mut times, mut states) = (Vec::new(), Vec::new(), Vec::new());
    for p in plans {
        let state = match p.turn_indicator {
            0 => continue,
            1 => "off",
            2 => "left",
            3 => "right",
            _ => "unknown",
        };
        if states.last().map(String::as_str) != Some(state) {
            frames.push(p.frame.0);
            times.push(p.t);
            states.push(state.to_string());
        }
    }
    write_states(
        w,
        "scenario/turn_indicator",
        &[
            ("off", "off".into(), UNSATISFIED_COLOR),
            ("left", "left".into(), TURN_LEFT_COLOR),
            ("right", "right".into(), TURN_RIGHT_COLOR),
            ("unknown", "unknown".into(), FAILED_COLOR),
        ],
        &frames,
        &times,
        states,
    )
}

/// What a metric's values are: the kind of its first value that is not null.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MetricKind {
    /// Numbers: a series, `metrics/<key>`.
    Number,
    /// Yes/no: a state timeline, `metric_states/<key>`.
    Boolean,
    /// Strings naming the metric's state (an enum): a state timeline,
    /// `metric_states/<key>`.
    Enum,
}

impl MetricKind {
    fn of(value: &g::MetricRecordValuesValue) -> Option<MetricKind> {
        match value {
            g::MetricRecordValuesValue::Null => None,
            g::MetricRecordValuesValue::Number(_) => Some(MetricKind::Number),
            g::MetricRecordValuesValue::Boolean(_) => Some(MetricKind::Boolean),
            g::MetricRecordValuesValue::String(_) => Some(MetricKind::Enum),
        }
    }

    fn name(self) -> &'static str {
        match self {
            MetricKind::Number => "a number",
            MetricKind::Boolean => "a boolean",
            MetricKind::Enum => "a string",
        }
    }
}

/// Values of a metric that are not of its kind: how many, and the frame of
/// the first, with its kind.
#[derive(Clone, Debug)]
pub struct MetricMismatch {
    pub count: u64,
    pub first_frame: i64,
    pub first_kind: MetricKind,
}

/// Each metric's kind (a metric with no value but null is a number: a series
/// of NaN), and the values that are not of it -- drawn as no value.
#[derive(Clone, Debug, Default)]
pub struct MetricKinds {
    pub kinds: BTreeMap<String, MetricKind>,
    pub mismatched: BTreeMap<String, MetricMismatch>,
}

/// The kinds of the metrics of `metrics`, in frame order.
pub fn metric_kinds<'a>(metrics: impl IntoIterator<Item = &'a g::MetricRecord>) -> MetricKinds {
    let mut sorted: Vec<&g::MetricRecord> = metrics.into_iter().collect();
    sorted.sort_by_key(|m| m.frame.0);
    let mut out = MetricKinds::default();
    for m in &sorted {
        for (key, value) in &m.values {
            let Some(kind) = MetricKind::of(value) else {
                continue;
            };
            let first = *out.kinds.entry(key.clone()).or_insert(kind);
            if first != kind {
                out.mismatched
                    .entry(key.clone())
                    .and_modify(|x| x.count += 1)
                    .or_insert(MetricMismatch {
                        count: 1,
                        first_frame: m.frame.0,
                        first_kind: kind,
                    });
            }
        }
    }
    // A metric that was only ever null: a series of NaN.
    for m in &sorted {
        for key in m.values.keys() {
            out.kinds.entry(key.clone()).or_insert(MetricKind::Number);
        }
    }
    out
}

impl MetricMismatch {
    /// The warning that says so, for `key` of kind `kind`.
    pub fn warning(&self, key: &str, kind: MetricKind) -> String {
        format!(
            "metric `{key}` is {}, but {} of its value(s) are not (the first, {} at frame {}): drawn as no value",
            kind.name(),
            self.count,
            self.first_kind.name(),
            self.first_frame
        )
    }
}

/// A boolean or enum metric's states, where they changed.
#[derive(Default)]
struct States {
    frames: Vec<i64>,
    times: Vec<f64>,
    values: Vec<String>,
}

/// What the state timeline shows for a value of a boolean or enum metric
/// that is null, or not of its kind.
const NO_VALUE: &str = "(no value)";
/// The colours of an enum metric's states, in the order they first appear.
const ENUM_COLORS: [[u8; 3]; 8] = [
    [64, 160, 255],
    [255, 170, 0],
    [0, 200, 80],
    [230, 50, 50],
    [170, 100, 255],
    [0, 200, 200],
    [255, 100, 180],
    [200, 200, 60],
];

/// The `metric` records, each metric by its kind ([`metric_kinds`]): a
/// number's as a series, `metrics/<key>`, over the frames it was computed
/// for (NaN where it read nothing); a boolean's or an enum's as a state
/// timeline, `metric_states/<key>`, a state change wherever it changed.
fn write_metrics(
    w: &mut Writer,
    metrics: &[&g::MetricRecord],
    kinds: &MetricKinds,
) -> RrResult<()> {
    let mut sorted: Vec<&g::MetricRecord> = metrics.to_vec();
    sorted.sort_by_key(|m| m.frame.0);
    let mut series: BTreeMap<&str, Series> = BTreeMap::new();
    let mut states: BTreeMap<&str, States> = BTreeMap::new();
    for m in &sorted {
        for (key, value) in &m.values {
            let kind = kinds.kinds.get(key).copied().unwrap_or(MetricKind::Number);
            match kind {
                MetricKind::Number => {
                    let s = series.entry(key.as_str()).or_default();
                    s.frames.push(m.frame.0);
                    s.times.push(m.t);
                    s.values.push(match value {
                        g::MetricRecordValuesValue::Number(v) => *v,
                        _ => f64::NAN,
                    });
                }
                MetricKind::Boolean | MetricKind::Enum => {
                    let state = match (kind, value) {
                        (MetricKind::Boolean, g::MetricRecordValuesValue::Boolean(b)) => {
                            b.to_string()
                        }
                        (MetricKind::Enum, g::MetricRecordValuesValue::String(s)) => s.clone(),
                        _ => NO_VALUE.to_string(),
                    };
                    let s = states.entry(key.as_str()).or_default();
                    // A state change only where it changed.
                    if s.values.last() != Some(&state) {
                        s.frames.push(m.frame.0);
                        s.times.push(m.t);
                        s.values.push(state);
                    }
                }
            }
        }
    }
    for (key, s) in &series {
        let path = format!("metrics/{key}");
        w.fixed(&path, &SeriesLines::new().with_names([*key]))?;
        let columns = Scalars::new(s.values.iter().copied())
            .columns_of_unit_batches()
            .map_err(err)?;
        w.columns(&path, &s.frames, &s.times, columns)?;
    }
    for (
        key,
        States {
            frames,
            times,
            values,
        },
    ) in states
    {
        let mut styles: Vec<(&str, String, [u8; 3])> = Vec::new();
        if kinds.kinds.get(key) == Some(&MetricKind::Boolean) {
            styles.push(("true", "true".into(), METRIC_TRUE_COLOR));
            styles.push(("false", "false".into(), METRIC_FALSE_COLOR));
        } else {
            let mut seen: Vec<&str> = Vec::new();
            for v in &values {
                if v != NO_VALUE && !seen.contains(&v.as_str()) {
                    seen.push(v);
                }
            }
            for (i, v) in seen.into_iter().enumerate() {
                styles.push((v, v.to_string(), ENUM_COLORS[i % ENUM_COLORS.len()]));
            }
        }
        styles.push((NO_VALUE, "no value".into(), NO_VALUE_COLOR));
        let path = format!("metric_states/{key}");
        write_states(w, &path, &styles, &frames, &times, values.clone())?;
    }
    Ok(())
}

fn write_conditions(
    w: &mut Writer,
    ticks: &Ticks,
    conditions: &BTreeMap<(String, u64), Vec<&g::ConditionRecord>>,
) -> RrResult<()> {
    for ((role, index), records) in conditions {
        let path = format!("conditions/{role}/{index}");
        let label = &records[0].label;
        w.fixed(
            &path,
            &SeriesLines::new().with_names([format!("{role}[{index}] {label}")]),
        )?;
        // The records say when the state changed; the series holds it on
        // every tick after, as the run checked it.
        let (mut frames, mut times, mut values) = (Vec::new(), Vec::new(), Vec::new());
        let mut next = 0;
        let mut current: Option<f64> = None;
        let push = |frame: i64,
                    t: f64,
                    v: f64,
                    frames: &mut Vec<i64>,
                    times: &mut Vec<f64>,
                    values: &mut Vec<f64>| {
            if frames.last() == Some(&frame) {
                *values.last_mut().unwrap() = v;
            } else {
                frames.push(frame);
                times.push(t);
                values.push(v);
            }
        };
        for i in 0..ticks.len() {
            while next < records.len() && records[next].frame.0 <= ticks.frame[i] {
                let r = records[next];
                let v = f64::from(u8::from(r.satisfied));
                push(r.frame.0, r.t, v, &mut frames, &mut times, &mut values);
                current = Some(v);
                next += 1;
            }
            if let Some(v) = current {
                push(
                    ticks.frame[i],
                    ticks.t[i],
                    v,
                    &mut frames,
                    &mut times,
                    &mut values,
                );
            }
        }
        for r in &records[next..] {
            let v = f64::from(u8::from(r.satisfied));
            push(r.frame.0, r.t, v, &mut frames, &mut times, &mut values);
        }
        let columns = Scalars::new(values)
            .columns_of_unit_batches()
            .map_err(err)?;
        w.columns(&path, &frames, &times, columns)?;
    }
    Ok(())
}

/// The run's verdict: the record's, or, in one written before it had any,
/// `invalid` if the run did not pass and an invalid condition held.
fn verdict(result: &g::ResultRecord) -> g::ResultRecordVerdict {
    use g::ResultRecordVerdict::{Failed, Invalid, Passed};
    let invalid = || {
        let mut conditions = result.conditions.iter();
        conditions.any(|c| c.role == "invalid" && c.satisfied)
    };
    match result.verdict {
        Some(verdict) => verdict,
        None if result.passed => Passed,
        None if invalid() => Invalid,
        None => Failed,
    }
}

fn write_result(w: &mut Writer, ticks: &Ticks, result: &g::ResultRecord) -> RrResult<()> {
    let verdict = verdict(result).to_string().to_uppercase();
    let mut md = format!(
        "# {verdict}\n\n{}\n\nElapsed: {:.2} s (simulated)\n\n| role | condition | satisfied | message |\n|---|---|---|---|\n",
        result.message, result.elapsed_seconds
    );
    for c in &result.conditions {
        md.push_str(&format!(
            "| {} | {} | {} | {} |\n",
            c.role,
            c.label,
            c.satisfied,
            c.message.replace('|', "\\|")
        ));
    }
    w.fixed(
        "result",
        &TextDocument::new(md).with_media_type(rerun::MediaType::markdown()),
    )?;
    let (frame, t) = match (ticks.frame.last(), ticks.t.last()) {
        (Some(f), Some(t)) => (*f, *t),
        _ => (0, result.elapsed_seconds),
    };
    let level = if result.passed {
        rerun::TextLogLevel::INFO
    } else {
        rerun::TextLogLevel::WARN
    };
    let columns = TextLog::update_fields()
        .with_text(format!("{verdict}: {}", result.message))
        .with_level(level)
        .columns_of_unit_batches()
        .map_err(err)?;
    w.columns("result/log", &[frame], &[t], columns)?;
    let columns = Scalars::new([f64::from(u8::from(result.passed))])
        .columns_of_unit_batches()
        .map_err(err)?;
    w.columns("result/passed", &[frame], &[t], columns)
}

/// Logs `states` on `path` as a `StateChange` per row, with how the state
/// timeline view shows each value (`(value, label, colour)`, static).
fn write_states(
    w: &mut Writer,
    path: &str,
    styles: &[(&str, String, [u8; 3])],
    frames: &[i64],
    times: &[f64],
    states: Vec<String>,
) -> RrResult<()> {
    if frames.is_empty() {
        return Ok(());
    }
    w.fixed(
        path,
        &StateConfiguration::new()
            .with_values(styles.iter().map(|(v, _, _)| *v))
            .with_labels(styles.iter().map(|(_, l, _)| l.as_str()))
            .with_colors(styles.iter().map(|(_, _, c)| rgb(*c))),
    )?;
    let columns = StateChange::update_fields()
        .with_state(states)
        .columns_of_unit_batches()
        .map_err(err)?;
    w.columns(path, frames, times, columns)
}

/// The run as a whole: running from its first tick, then its verdict.
fn write_progress(w: &mut Writer, ticks: &Ticks, result: Option<&g::ResultRecord>) -> RrResult<()> {
    let (Some(&first), Some(&t0)) = (ticks.frame.first(), ticks.t.first()) else {
        return Ok(());
    };
    let (mut frames, mut times, mut states) = (vec![first], vec![t0], vec!["running".to_string()]);
    if let Some(result) = result {
        let verdict = verdict(result).to_string();
        // At the last tick: the run's verdict is what its end decided.
        let (frame, t) = (*ticks.frame.last().unwrap(), *ticks.t.last().unwrap());
        if frame == first {
            states[0] = verdict;
        } else {
            frames.push(frame);
            times.push(t);
            states.push(verdict);
        }
    }
    write_states(
        w,
        "scenario/progress",
        &[
            ("running", "running".into(), RUNNING_COLOR),
            ("passed", "PASSED".into(), PASSED_COLOR),
            ("failed", "FAILED".into(), FAILED_COLOR),
            ("invalid", "INVALID".into(), INVALID_COLOR),
        ],
        &frames,
        &times,
        states,
    )
}

/// Each action's lifecycle state, OpenSCENARIO's: standby, the tick it
/// started on, running, the tick it ended on, complete.
fn write_action_states(
    w: &mut Writer,
    actions: &BTreeMap<(String, u64), Vec<&g::ActionRecord>>,
) -> RrResult<()> {
    let lanes = lane_names(
        actions
            .iter()
            .map(|((phase, index), records)| {
                (
                    String::new(),
                    records[0].label.as_str(),
                    format!("{phase}_{index}"),
                )
            })
            .collect(),
    );
    for ((_, records), lane) in actions.iter().zip(&lanes) {
        let (mut frames, mut times, mut states) = (Vec::new(), Vec::new(), Vec::new());
        for r in records {
            let state = r.state.to_string();
            if frames.last() == Some(&r.frame.0) {
                *states.last_mut().unwrap() = state;
            } else {
                frames.push(r.frame.0);
                times.push(r.t);
                states.push(state);
            }
        }
        write_states(
            w,
            &format!("scenario/actions/{lane}"),
            &[
                ("standbyState", "standby".into(), UNSATISFIED_COLOR),
                ("startTransition", "start".into(), START_COLOR),
                ("runningState", "running".into(), RUNNING_COLOR),
                ("endTransition", "end".into(), END_COLOR),
                ("completeState", "complete".into(), PASSED_COLOR),
            ],
            &frames,
            &times,
            states,
        )?;
    }
    Ok(())
}

/// A condition's lane name: its label (the view names a lane by its entity
/// path), with what a path part would have to escape -- spaces, brackets --
/// as `_`: `ego stopped AND green` -> `ego_stopped_AND_green`. `None` for a
/// label with nothing left.
fn condition_lane(label: &str) -> Option<String> {
    let mut name = String::new();
    let mut gap = false;
    for c in label.chars() {
        if c.is_alphanumeric() || matches!(c, '-' | '.') {
            if gap && !name.is_empty() {
                name.push('_');
            }
            name.push(c);
            gap = false;
        } else {
            gap = true;
        }
    }
    (!name.is_empty()).then_some(name)
}

/// The lanes of `items` (`(group, label, place)`, a group being a path
/// prefix), one each and no two alike: `group` and the label's
/// [`condition_lane`] name; its `place` too (`name_place`) when another of
/// the group has that name, the place alone without one. A name that is still
/// taken -- another's label reads `0` or `cut_in_1` -- gets `_2`, `_3`, ...:
/// two histories in one lane would read as one.
fn lane_names(items: Vec<(String, &str, String)>) -> Vec<String> {
    let bases: Vec<Option<String>> = items
        .iter()
        .map(|(group, label, _)| condition_lane(label).map(|n| format!("{group}{n}")))
        .collect();
    let mut used = std::collections::HashSet::new();
    items
        .iter()
        .zip(&bases)
        .map(|((group, _, place), base)| {
            let name = match base {
                Some(n) if bases.iter().filter(|b| *b == base).count() > 1 => {
                    format!("{n}_{place}")
                }
                Some(n) => n.clone(),
                None => format!("{group}{place}"),
            };
            let mut lane = name.clone();
            let mut k = 2;
            while !used.insert(lane.clone()) {
                lane = format!("{name}_{k}");
                k += 1;
            }
            lane
        })
        .collect()
}

/// Each condition's state as the run checked it: a pass condition satisfied is
/// green, a fail condition satisfied red, an invalid condition satisfied
/// `INVALID`, in light grey.
fn write_condition_states(
    w: &mut Writer,
    conditions: &BTreeMap<(String, u64), Vec<&g::ConditionRecord>>,
) -> RrResult<()> {
    let lanes = lane_names(
        conditions
            .iter()
            .map(|((role, index), records)| {
                (
                    format!("{role}/"),
                    records[0].label.as_str(),
                    index.to_string(),
                )
            })
            .collect(),
    );
    for (((role, _), records), lane) in conditions.iter().zip(&lanes) {
        let (label, color) = match role.as_str() {
            "fail" => ("satisfied", FAILED_COLOR),
            "invalid" => ("INVALID", INVALID_COLOR),
            _ => ("satisfied", PASSED_COLOR),
        };
        let (mut frames, mut times, mut states) = (Vec::new(), Vec::new(), Vec::new());
        for r in records {
            let state = if r.satisfied {
                "satisfied"
            } else {
                "not_satisfied"
            };
            // Two records on a frame: the later is the state the tick ended in.
            if frames.last() == Some(&r.frame.0) {
                *states.last_mut().unwrap() = state.to_string();
            } else {
                frames.push(r.frame.0);
                times.push(r.t);
                states.push(state.to_string());
            }
        }
        write_states(
            w,
            &format!("scenario/conditions/{lane}"),
            &[
                ("satisfied", label.into(), color),
                ("not_satisfied", "not satisfied".into(), UNSATISFIED_COLOR),
            ],
            &frames,
            &times,
            states,
        )?;
    }
    Ok(())
}

/// Each traffic light's state, from the ticks that change one.
fn write_light_states(
    w: &mut Writer,
    ticks: &Ticks,
    names: &HashMap<u32, String>,
    kept: Option<&HashSet<u32>>,
) -> RrResult<()> {
    type Lane = (Vec<i64>, Vec<f64>, Vec<String>);
    let mut lanes: BTreeMap<u32, Lane> = BTreeMap::new();
    for c in &ticks.lights {
        if kept.is_some_and(|kept| !kept.contains(&c.id)) {
            continue;
        }
        let (frames, times, states) = lanes.entry(c.id).or_default();
        frames.push(ticks.frame[c.tick as usize]);
        times.push(ticks.t[c.tick as usize]);
        states.push(c.state.to_string());
    }
    let state_names: Vec<(LightState, String)> = [
        LightState::Red,
        LightState::Yellow,
        LightState::Green,
        LightState::Off,
        LightState::Unknown,
    ]
    .into_iter()
    .map(|s| (s, s.to_string()))
    .collect();
    let styles: Vec<(&str, String, [u8; 3])> = state_names
        .iter()
        .map(|(s, name)| {
            let [r, g_, b, _] = light_color(*s).to_array();
            (name.as_str(), name.clone(), [r, g_, b])
        })
        .collect();
    for (id, (frames, times, states)) in lanes {
        write_states(
            w,
            &format!(
                "scenario/traffic_lights/{}",
                light_name(names, id).replace([',', ' '], "_")
            ),
            &styles,
            &frames,
            &times,
            states,
        )?;
    }
    Ok(())
}

/// The edges of a polygon, including the closing one.
fn edges(polygon: &[[f64; 3]]) -> impl Iterator<Item = (&[f64; 3], &[f64; 3])> {
    polygon.iter().zip(polygon.iter().cycle().skip(1))
}

/// Whether `p` is inside `polygon` on the ground (even-odd rule).
fn contains(polygon: &[[f64; 3]], p: &[f64; 3]) -> bool {
    edges(polygon)
        .filter(|(a, b)| {
            (a[1] > p[1]) != (b[1] > p[1])
                && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0])
        })
        .count()
        % 2
        == 1
}

/// Twice the signed area of a triangle on the ground: positive if it turns left.
fn turn(a: &[f64; 3], b: &[f64; 3], c: &[f64; 3]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// Whether `p` is in the triangle or on its edge, but not one of its corners.
fn blocks([a, b, c]: [&[f64; 3]; 3], p: &[f64; 3]) -> bool {
    let is_corner = [a, b, c].iter().any(|q| q[..2] == p[..2]);
    !is_corner && turn(a, b, p) >= 0.0 && turn(b, c, p) >= 0.0 && turn(c, a, p) >= 0.0
}

/// Triangles (indices of corners) filling `polygon`, which may be concave: ear clipping.
fn triangulate(polygon: &[[f64; 3]]) -> Vec<[usize; 3]> {
    if !polygon.iter().flatten().all(|c| c.is_finite()) {
        return Vec::new();
    }
    let mut corners: Vec<usize> = (0..polygon.len()).collect();
    // Counterclockwise, so that convex corners turn left.
    let area: f64 = edges(polygon).map(|(a, b)| turn(&polygon[0], a, b)).sum();
    if area < 0.0 {
        corners.reverse();
    }
    let mut triangles = Vec::new();
    while corners.len() >= 3 {
        let n = corners.len();
        let triangle = |i: usize| [corners[(i + n - 1) % n], corners[i], corners[(i + 1) % n]];
        let size = |i: usize| {
            let [a, b, c] = triangle(i).map(|k| &polygon[k]);
            turn(a, b, c)
        };
        // An ear can be cut off: it is flat, or convex with no other corner in it.
        let is_ear = |&i: &usize| {
            let points = triangle(i).map(|k| &polygon[k]);
            size(i) == 0.0 || size(i) > 0.0 && !corners.iter().any(|&k| blocks(points, &polygon[k]))
        };
        // Only an outline crossing itself may have none.
        let ear = (0..n).find(is_ear).unwrap_or(0);
        if size(ear) > 0.0 {
            triangles.push(triangle(ear));
        }
        corners.remove(ear);
    }
    triangles
}

fn write_map(w: &mut Writer, map: &MapLayer<'_>, reach: Option<&Reach>) -> RrResult<()> {
    let [ox, oy, oz] = map.offset;
    let place = |p: &[f64; 3]| [(p[0] - ox) as f32, (p[1] - oy) as f32, (p[2] - oz) as f32];
    // The map is in the recording's frame: y flipped from CARLA's.
    let carla = |p: &[f64; 3]| [p[0] - ox, -(p[1] - oy), p[2] - oz];
    let keep = |a: &[f64; 3], b: &[f64; 3]| {
        reach.is_none_or(|reach| reach.near_segment(carla(a), carla(b)))
    };
    let g = map.geometry;
    let mut strips: Vec<Vec<[f32; 3]>> = Vec::new();
    let (mut colors, mut radii): (Vec<Color>, Vec<f32>) = (Vec::new(), Vec::new());
    for b in &g.lane_boundaries {
        let (c, r) = boundary_style(b.kind);
        for run in runs_within(&b.points, keep) {
            strips.push(run.iter().map(place).collect());
            colors.push(rgb(c));
            radii.push(r);
        }
    }
    if !strips.is_empty() {
        w.fixed(
            "map/lanelet2/lane_boundaries",
            &LineStrips3D::new(strips)
                .with_colors(colors)
                .with_radii(radii),
        )?;
    }
    let lines: Vec<Vec<[f32; 3]>> = g
        .stop_lines
        .iter()
        .flat_map(|s| runs_within(s, keep))
        .map(|run| run.iter().map(place).collect())
        .collect();
    if !lines.is_empty() {
        w.fixed(
            "map/lanelet2/stop_lines",
            &LineStrips3D::new(lines)
                .with_colors([rgb(STOP_LINE_COLOR)])
                .with_radii([0.15]),
        )?;
    }
    let mut corners: Vec<[f32; 3]> = Vec::new();
    let mut triangles: Vec<[u32; 3]> = Vec::new();
    for crosswalk in &g.crosswalks {
        let near = reach.is_none_or(|reach| {
            let outline: Vec<_> = crosswalk.polygon.iter().map(carla).collect();
            reach.near_area(&outline)
        });
        if !near {
            continue;
        }
        // One that cannot be filled (a corner without a position) must not leave
        // its corners in the mesh the others share.
        let filled = triangulate(&crosswalk.polygon);
        if filled.is_empty() {
            continue;
        }
        let first = corners.len();
        corners.extend(crosswalk.polygon.iter().map(place));
        triangles.extend(filled.into_iter().map(|t| t.map(|i| (first + i) as u32)));
    }
    if !triangles.is_empty() {
        w.fixed(
            "map/lanelet2/crosswalks",
            &Mesh3D::new(corners)
                .with_triangle_indices(triangles)
                .with_albedo_factor(*rgb(CROSSWALK_COLOR)),
        )?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{condition_lane, light_names, runs_within, triangulate, turn, MapLayer, Reach};
    use crate::generated as g;
    use crate::map::{MapGeometry, TrafficLightElement};

    fn light(id: u32, head: [f64; 3], stop: [f64; 3]) -> g::TrafficLightRecord {
        serde_json::from_value(serde_json::json!({
            "type": "traffic_light", "id": id, "opendrive_id": "1", "location": head,
            "boxes": [[head[0], head[1], head[2], 0.2, 0.2, 0.6, 90.0]],
            "stops": [[stop[0], stop[1], stop[2], 0.0]],
        }))
        .unwrap()
    }

    fn filled_area(polygon: &[[f64; 3]]) -> f64 {
        triangulate(polygon)
            .into_iter()
            .map(|[a, b, c]| turn(&polygon[a], &polygon[b], &polygon[c]) / 2.0)
            .sum()
    }

    #[test]
    fn a_polygon_is_filled_from_any_corner_either_way_round() {
        // 9 m by 3 m with a 3 m by 1 m notch, one corner twice.
        let corners = [
            [0.0, 0.0],
            [9.0, 0.0],
            [9.0, 0.0],
            [9.0, 3.0],
            [6.0, 3.0],
            [6.0, 2.0],
            [3.0, 2.0],
            [3.0, 3.0],
            [0.0, 3.0],
        ]
        .map(|[x, y]| [x, y, 0.0]);
        for first in 0..corners.len() {
            for reversed in [false, true] {
                let mut polygon = corners.to_vec();
                polygon.rotate_left(first);
                if reversed {
                    polygon.reverse();
                }
                assert_eq!(filled_area(&polygon), 24.0);
                for t in triangulate(&polygon) {
                    let [x, y] =
                        [0, 1].map(|c| t.iter().map(|&i| polygon[i][c]).sum::<f64>() / 3.0);
                    assert!(!(x > 3.0 && x < 6.0 && y > 2.0), "{t:?}");
                }
            }
        }
    }

    #[test]
    fn a_polygon_without_an_area_fills_nothing() {
        for polygon in [
            vec![],
            vec![[1.0; 3]],
            vec![[1.0; 3]; 4],
            vec![[0.0, 0.0, 0.0], [5.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
            vec![[0.0, 0.0, 0.0], [5.0, 0.0, 0.0], [f64::NAN; 3]],
        ] {
            assert!(triangulate(&polygon).is_empty());
        }
    }

    #[test]
    fn runs_are_the_consecutive_segments_kept() {
        let points: Vec<i32> = (0..10).collect();
        let runs = runs_within(&points, |a, _| matches!(*a, 2 | 3 | 7));
        assert_eq!(runs, vec![vec![2, 3, 4], vec![7, 8]]);
        assert_eq!(runs_within(&points, |_, _| false), Vec::<Vec<i32>>::new());
        assert_eq!(runs_within(&points, |_, _| true), vec![points.clone()]);
    }

    #[test]
    fn a_long_segment_passing_by_is_near_though_its_ends_are_not() {
        let reach = Reach {
            ego: 1,
            radius: 5.0,
            path: vec![[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
        };
        // Across the path, ends 100 m off.
        assert!(reach.near_segment([1.0, -100.0, 0.0], [1.0, 100.0, 0.0]));
        // Parallel, 4 m off.
        assert!(reach.near_segment([-100.0, 4.0, 0.0], [100.0, 4.0, 0.0]));
        // Parallel, 6 m off.
        assert!(!reach.near_segment([-100.0, 6.0, 0.0], [100.0, 6.0, 0.0]));
        // In line, the near end 6 m past the path's end.
        assert!(!reach.near_segment([8.0, 0.0, 0.0], [100.0, 0.0, 0.0]));
        assert!(reach.near_path([7.0, 0.0, 0.0]));
        assert!(!reach.near_path([7.5, 0.0, 0.0]));
    }

    #[test]
    fn an_area_around_the_whole_path_is_near() {
        let reach = |path: Vec<[f64; 3]>| Reach {
            ego: 1,
            radius: 1.0,
            path,
        };
        // An L, its notch at x > 10 and y > 10.
        let area = [
            [0.0, 0.0],
            [20.0, 0.0],
            [20.0, 10.0],
            [10.0, 10.0],
            [10.0, 20.0],
            [0.0, 20.0],
        ]
        .map(|[x, y]| [x, y, 0.0]);
        // Inside, 5 m from the nearest edge: standing, and moving.
        assert!(reach(vec![[5.0, 5.0, 0.0]]).near_area(&area));
        assert!(reach(vec![[5.0, 5.0, 0.0], [5.0, 15.0, 0.0]]).near_area(&area));
        // Outside, near an edge.
        assert!(reach(vec![[-0.5, 5.0, 0.0]]).near_area(&area));
        // Outside, near none: beside it, and in the notch.
        assert!(!reach(vec![[-5.0, 5.0, 0.0]]).near_area(&area));
        assert!(!reach(vec![[15.0, 15.0, 0.0]]).near_area(&area));
        assert!(!reach(vec![]).near_area(&area));
    }

    #[test]
    fn lights_are_named_by_their_lanelet2_elements() {
        // CARLA's y is flipped in the recording, and the map is placed by
        // its offset: a map point (x, y) lands at (x - 10, y - 20).
        let a = light(77, [30.0, 5.0, 5.0], [25.0, 3.0, 0.0]);
        let b = light(78, [-40.0, 0.0, 5.0], [-35.0, 0.0, 0.0]);
        let c = light(79, [100.0, 100.0, 5.0], [95.0, 100.0, 0.0]);
        let element =
            |id, lights: Vec<Vec<[f64; 3]>>, stops: Vec<Vec<[f64; 3]>>| TrafficLightElement {
                id,
                lights,
                stop_lines: stops,
            };
        let geometry = MapGeometry {
            traffic_lights: vec![
                // By its light, 0.5 m from 77's head.
                element(
                    1001,
                    vec![vec![[40.5, 14.0, 6.0], [40.5, 16.0, 6.0]]],
                    vec![],
                ),
                // By its stop line, across 77's stop waypoint.
                element(
                    1002,
                    vec![],
                    vec![vec![[35.0, 15.0, 1.0], [35.0, 19.0, 1.0]]],
                ),
                // Nearer 78 than 77.
                element(1003, vec![vec![[-29.0, 20.0, 6.0]]], vec![]),
                // Nobody's: 50 m from every light.
                element(1004, vec![vec![[90.0, 15.0, 6.0]]], vec![]),
            ],
            ..MapGeometry::default()
        };
        let map = MapLayer {
            geometry: &geometry,
            offset: [10.0, 20.0, 1.0],
        };
        let names = light_names(&[&a, &b, &c], Some(&map));
        assert_eq!(names[&77], "1001,1002");
        assert_eq!(names[&78], "1003");
        assert_eq!(names[&79], "carla 79");
        assert_eq!(light_names(&[&a], None)[&77], "carla 77");
    }

    #[test]
    fn lanes_never_share_a_name() {
        let lanes = |items: &[(&str, &str, &str)]| {
            super::lane_names(
                items
                    .iter()
                    .map(|(g, l, p)| (g.to_string(), *l, p.to_string()))
                    .collect(),
            )
        };
        // By label; the place for a shared label, or for none.
        assert_eq!(
            lanes(&[
                ("pass/", "goal", "0"),
                ("pass/", "a", "1"),
                ("pass/", "a", "2"),
                ("fail/", "a", "0")
            ]),
            ["pass/goal", "pass/a_1", "pass/a_2", "fail/a"]
        );
        // A label of nothing falls back to its place, which another's label may be.
        assert_eq!(
            lanes(&[("pass/", "()", "0"), ("pass/", "0", "1")]),
            ["pass/0", "pass/0_2"]
        );
        assert_eq!(
            lanes(&[("", "!", "pre_tick_0"), ("", "pre_tick_0", "post_tick_0")]),
            ["pre_tick_0", "pre_tick_0_2"]
        );
        // A suffixed name another label already reads.
        assert_eq!(
            lanes(&[("", "a_1", "x_0"), ("", "a", "1"), ("", "a", "2")]),
            ["a_1", "a_1_2", "a_2"]
        );
    }

    #[test]
    fn condition_lanes_are_named_by_their_labels() {
        assert_eq!(
            condition_lane("reached_goal").as_deref(),
            Some("reached_goal")
        );
        assert_eq!(
            condition_lane("  ego stopped (in zone) AND green ").as_deref(),
            Some("ego_stopped_in_zone_AND_green")
        );
        assert_eq!(condition_lane(" () "), None);
    }
}

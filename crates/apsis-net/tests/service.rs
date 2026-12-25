//! `apsis_net::{service, wire}` against ADR 0046 and its amendment "the service in Rust": the generated `TwinClient`
//! over a loopback `Channel`; a session on `leo-24h` and a second spacecraft (the record's fold is the reference) or
//! built by hand. A runtime per test, built by hand. Only the deadline test waits on a timer. What the ADR leaves open
//! and the tests assume is marked `ASSUMES`.

use apsis_core::subsystem::Failure;
use apsis_core::subsystem::{Quantity, SubsystemState};
use apsis_core::{attitude::Attitude, control::ControlState};
use apsis_core::{estimate::*, filter::*, frame::FrameId, maneuver::*, state::CartesianState};
use apsis_io::scenario::{Format, Scenario, parse};
use apsis_io::{
    session::{Frame, read},
    telemetry::Counts,
};
use apsis_net::proto::{self, failure::Part, input::Input as Msg, observe::Measurement as Meas};
use apsis_net::proto::{event::Event as Ev, outcome::Outcome as Out, twin_client::TwinClient};
use apsis_net::session::{CAPACITY, Drafts, Parts, Prediction, Reply, Session, spawn};
use apsis_net::wire::{self, WireError};
use apsis_net::{ingest::Health, service};
use apsis_sim::branch::{BranchError, Origin, Provenance as Forked};
use apsis_sim::schedule::{self, Action, Event, Fate, Schedule};
use apsis_sim::subsystem::{Change, Crossing as SubsystemCrossing};
use apsis_sim::world::{Phase, SpacecraftId, SpacecraftState, WorldState};
use apsis_sim::{constraint::Violation, run::*, snapshot::digest, twin::*};
use hifitime::{Epoch, TimeScale, Unit};
use nalgebra::{Matrix6, Quaternion, UnitQuaternion, Vector3};
use proptest::prelude::*;
use prost::Message;
use std::path::{Path, PathBuf};
use std::{fs::File, sync::Arc, time::Duration};
use tokio::runtime::{Builder, Runtime};
use tokio::sync::{mpsc, watch};
use tokio_stream::{StreamExt, wrappers::ReceiverStream};
use tonic::transport::{Channel, Endpoint, Server, server::TcpIncoming};
use tonic::{Code, Request, Streaming};

const SECOND: i64 = 1_000_000_000;
type Client = TwinClient<Channel>;
type Sources = Vec<(String, watch::Receiver<Health>)>;

/// `leo-24h` and a second spacecraft, so that samples have two ids per epoch.
fn scenario() -> Scenario {
    let second = "\n[[spacecraft]]\nname = \"b\"\ndry_mass_kg = 500.0\npropellant_mass_kg = 0.0\n\
        initial_state.keplerian = { semi_major_axis_m = 6878000.0, eccentricity = 0.01, inclination_deg = 51.6, \
        raan_deg = 30.0, arg_periapsis_deg = 0.0, true_anomaly_deg = 90.0 }\n";
    let toml = include_str!("../../../scenarios/leo-24h.toml").to_owned() + second;
    parse(&toml, Format::Toml).expect("valid")
}

fn at(ns: i64) -> Epoch {
    Epoch::from_duration(ns * Unit::Nanosecond, TimeScale::ET)
}

fn ns(e: Epoch) -> i64 {
    i64::try_from(e.to_duration_in_time_scale(TimeScale::ET).total_nanoseconds()).expect("fits")
}

fn orbit(i: usize) -> CartesianState {
    scenario().plan.world.state().spacecraft[i].orbit
}

/// One second after the plan's start, in ET ns: a time every input of the script can take.
fn t0() -> i64 {
    ns(orbit(0).epoch) + SECOND
}

fn tweak<T>(mut x: T, f: impl FnOnce(&mut T)) -> T {
    f(&mut x);
    x
}

fn msg(input: Msg) -> proto::Input {
    proto::Input { input: Some(input) }
}

fn frame(f: FrameId) -> proto::Frame {
    proto::Frame { centre: f.centre, orientation: f.orientation }
}

/// `o` at `epoch` ET ns, from the hand-written schema.
fn state(o: CartesianState, epoch: i64) -> proto::State {
    let vec3 = |v: Vector3<f64>| v.as_slice().to_vec();
    proto::State { epoch, frame: Some(frame(o.frame)), r: vec3(o.position), v: vec3(o.velocity) }
}

/// The identity as the lower triangle by rows: ones at 0, 2, 5, 9, 14, 20 (ADR 0044).
fn cov() -> Vec<f64> {
    (0..21).map(|k| f64::from(u8::from([0, 2, 5, 9, 14, 20].contains(&k)))).collect()
}

fn est(o: CartesianState) -> proto::Estimate {
    proto::Estimate { spacecraft: 0, state: Some(state(o, t0())), covariance: cov() }
}

fn obs(m: Meas) -> proto::Observe {
    let (epoch, frame, sigma) = (t0(), Some(frame(orbit(0).frame)), Some(100.0));
    proto::Observe { spacecraft: 0, epoch, frame, sigma, measurement: Some(m) }
}

fn pos() -> proto::Position {
    proto::Position { r: state(orbit(0), 0).r }
}

fn rng() -> proto::Range {
    proto::Range { station: vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0], range: Some(1.0e6) }
}

fn man() -> proto::Maneuver {
    proto::Maneuver { epoch: t0() + 4000 * SECOND, delta_v: vec![0.0, 0.01, 0.0] }
}

fn com() -> proto::Command {
    proto::Command { epoch: t0() + 4000 * SECOND, mode: 65_535 }
}

fn burn() -> proto::Burn {
    let start = t0() + 2000 * SECOND;
    proto::Burn { start, duration: 600 * SECOND, force: vec![0.0, 0.0, 1.0], isp: Some(300.0) }
}

fn event(spacecraft: u32, e: Ev) -> proto::Event {
    proto::Event { spacecraft, axes: proto::Axes::Rtn as i32, event: Some(e) }
}

/// A valid estimate of spacecraft 0 in the state `o`, as the message and as the input it must become.
fn estimate(o: CartesianState) -> (proto::Input, Input) {
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    let state = CartesianState { epoch: at(t0()), ..o };
    let given = EstimatedState { state, covariance, provenance: Provenance::Given };
    (msg(Msg::Estimate(est(o))), Input::Estimate(SpacecraftId(0), given))
}

fn maneuver(spacecraft: u32) -> (proto::Event, Event) {
    let (epoch, delta_v, axes) =
        (at(t0() + 4000 * SECOND), Vector3::new(0.0, 0.01, 0.0), Axes::Rtn);
    let m = ImpulsiveManeuver { epoch, delta_v, axes };
    (event(spacecraft, Ev::Maneuver(man())), Event::Maneuver(SpacecraftId(spacecraft), m))
}

/// Estimate, a schedule, an observe, a cancel and the same cancel again, which the twin refuses.
fn script() -> Vec<(proto::Input, Input)> {
    let (m, em) = maneuver(0);
    let r = orbit(0).position;
    let at_t0 = Observation {
        epoch: at(t0()),
        frame: orbit(0).frame,
        measurement: Measurement::Position { r, sigma: 100.0 },
    };
    vec![
        estimate(orbit(0)),
        (msg(Msg::Schedule(m.clone())), Input::Schedule(em)),
        (msg(Msg::Observe(obs(Meas::Position(pos())))), Input::Observe(SpacecraftId(0), at_t0)),
        (msg(Msg::Cancel(m.clone())), Input::Cancel(em)),
        (msg(Msg::Cancel(m)), Input::Cancel(em)),
    ]
}

/// A server of `session` on `127.0.0.1:0` and a client of it, on a runtime built by hand.
fn connect(session: &Session, sources: Sources) -> (Runtime, Client) {
    let rt = Builder::new_current_thread().enable_all().build().expect("runtime");
    let client = rt.block_on(async {
        let incoming = TcpIncoming::bind("127.0.0.1:0".parse().expect("addr")).expect("binds");
        let url = format!("http://{}", incoming.local_addr().expect("bound"));
        let router = Server::builder().add_service(service::server(session, sources));
        tokio::spawn(router.serve_with_incoming(incoming));
        TwinClient::new(Endpoint::from_shared(url).expect("uri").connect().await.expect("connects"))
    });
    (rt, client)
}

/// A session recording to a file under the target directory, served and connected.
fn live(name: &str) -> (Scenario, Session, PathBuf, Runtime, Client) {
    live_on(name, scenario)
}

/// [`live`] on the scenario `make` gives.
fn live_on(name: &str, make: fn() -> Scenario) -> (Scenario, Session, PathBuf, Runtime, Client) {
    let file = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("service-{name}.rec"));
    let session = spawn(make(), File::create(&file).expect("creates"));
    let (rt, client) = connect(&session, vec![]);
    (make(), session, file, rt, client)
}

/// A session whose twin is the test: it holds the receiver of the inputs, nobody answers.
fn hand() -> (Session, mpsc::Receiver<(Input, Option<Reply>)>) {
    let s = scenario();
    let first = digest(&s.plan, &s.physics).expect("digests");
    let (inputs, taken) = mpsc::channel(CAPACITY);
    let estimate = watch::channel(Arc::new((s.plan, first))).1;
    let prediction = watch::channel(Arc::default()).1;
    let thread = std::thread::spawn(|| Ok(()));
    let (drafts, scenario) = (Drafts::default(), Arc::new(scenario()));
    (Session { inputs, estimate, prediction, drafts, thread, scenario }, taken)
}

/// Ends the server and the client, then the session, and reads what it recorded.
fn finish(rt: Runtime, client: Client, session: Session, file: &Path, s: &Scenario) -> Vec<Frame> {
    drop((client, rt));
    drop(session.inputs);
    session.thread.join().expect("no panic").expect("recorded");
    read(File::open(file).expect("opens"), &s.plan, &s.physics).expect("reads")
}

async fn submit(c: &mut Client, m: proto::Input) -> Option<Out> {
    c.submit(m).await.expect("answered").into_inner().outcome
}

/// `CAPACITY` distinct inputs, queued without a reply.
fn fill(session: &Session) -> Vec<Input> {
    let make = |i: i64| {
        let delta_v = Vector3::zeros();
        let m = ImpulsiveManeuver { epoch: at(t0() + i), delta_v, axes: Axes::Rtn };
        Input::Cancel(Event::Maneuver(SpacecraftId(0), m))
    };
    let queued: Vec<_> = (0..).take(CAPACITY).map(make).collect();
    for input in &queued {
        session.inputs.try_send((input.clone(), None)).expect("room");
    }
    queued
}

/// Lets the server and the client tasks run, with no clock.
async fn settle() {
    for _ in 0..100 {
        tokio::task::yield_now().await;
    }
}

#[test]
fn outcomes_over_grpc_equal_the_folded_record() {
    let (s, session, file, rt, mut client) = live("outcomes");
    let script = script();
    let outcomes = rt.block_on(async {
        let mut outcomes = vec![];
        for (m, _) in &script {
            outcomes.push(submit(&mut client, m.clone()).await.expect("an outcome"));
        }
        outcomes
    });
    let frames = finish(rt, client, session, &file, &s);
    assert_eq!(
        frames.iter().map(|f| f.0.clone()).collect::<Vec<_>>(),
        script.iter().map(|x| x.1.clone()).collect::<Vec<_>>()
    );
    let mut twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &s.process_noise);
    let folded: Vec<_> = frames
        .iter()
        .map(|(input, _)| match twin.apply(input) {
            Ok(()) => Out::Plan(digest(twin.plan(), &s.physics).expect("digests").to_vec()),
            Err(e) => Out::Refused(e.to_string()),
        })
        .collect();
    assert_eq!(outcomes, folded);
    assert!(folded.iter().any(|o| matches!(o, Out::Plan(d) if d.len() == 32)));
    assert!(folded.iter().any(|o| matches!(o, Out::Refused(_))));
}

proptest! {
    #[test]
    fn state_bits_round_trip_without_a_socket(
        bits in prop::array::uniform6(prop_oneof![
            1 => Just(1_u64 << 63),
            8 => any::<u64>().prop_filter("finite", |b| f64::from_bits(*b).is_finite()),
        ]),
        epoch in any::<i64>(),
        (centre, orientation) in (any::<i32>(), any::<i32>()),
    ) {
        // ASSUMES: any i32 pair is a frame; -0.0 (the first arm) keeps its sign.
        let [x, y, z, u, v, w] = bits.map(f64::from_bits);
        let (position, velocity) = (Vector3::new(x, y, z), Vector3::new(u, v, w));
        let s = CartesianState { epoch: at(epoch), frame: FrameId { centre, orientation }, position, velocity };
        let back = wire::cartesian(&wire::state(&s).expect("finite")).expect("finite");
        prop_assert_eq!((ns(back.epoch), back.frame), (epoch, s.frame));
        prop_assert_eq!(back.to_vector().map(f64::to_bits), s.to_vector().map(f64::to_bits));
    }
}

#[test]
fn a_non_finite_component_is_not_finite_going_either_way() {
    // ASSUMES: both directions refuse, naming `State.r` or `State.v`.
    for (i, bad) in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, f64::NAN, f64::INFINITY]
        .into_iter()
        .enumerate()
    {
        let mut rv = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0];
        rv[i] = bad;
        let (position, velocity) =
            (Vector3::from_column_slice(&rv[..3]), Vector3::from_column_slice(&rv[3..]));
        let s = CartesianState { position, velocity, ..orbit(0) };
        let sent = proto::State { r: rv[..3].to_vec(), v: rv[3..].to_vec(), ..state(s, 0) };
        let field = ["State.r", "State.v"][i / 3];
        assert_eq!(
            (wire::state(&s), wire::cartesian(&sent)),
            (Err(WireError::NotFinite(field)), Err(WireError::NotFinite(field)))
        );
    }
}

/// Every `INVALID_ARGUMENT` case of the amendment's `WireError` list: what the message must name, and the input.
fn invalid() -> Vec<(&'static str, proto::Input)> {
    let ce = |f: fn(&mut proto::Estimate)| msg(Msg::Estimate(tweak(est(orbit(0)), f)));
    let co = |f: fn(&mut proto::Observe)| msg(Msg::Observe(tweak(obs(Meas::Position(pos())), f)));
    let cp = |f: fn(&mut proto::Position)| msg(Msg::Observe(obs(Meas::Position(tweak(pos(), f)))));
    let cr = |f: fn(&mut proto::Range)| msg(Msg::Observe(obs(Meas::Range(tweak(rng(), f)))));
    let cm =
        |f: fn(&mut proto::Maneuver)| msg(Msg::Schedule(event(0, Ev::Maneuver(tweak(man(), f)))));
    let cb = |f: fn(&mut proto::Burn)| msg(Msg::Schedule(event(0, Ev::Burn(tweak(burn(), f)))));
    let cv = |f: fn(&mut proto::Event)| msg(Msg::Cancel(tweak(event(0, Ev::Maneuver(man())), f)));
    let cc =
        |f: fn(&mut proto::Command)| msg(Msg::Schedule(event(0, Ev::Command(tweak(com(), f)))));
    let cf = |part| msg(Msg::Schedule(event(0, Ev::Failure(proto::Failure { epoch: 0, part }))));
    vec![
        ("Input.input", proto::Input { input: None }),
        ("Command.mode", cc(|x| x.mode = 65_536)),
        ("Failure.part", cf(None)),
        ("Failure.array", cf(Some(Part::Array(1.0)))),
        ("Failure.array", cf(Some(Part::Array(-0.5)))),
        ("Failure.array", cf(Some(Part::Array(f64::NAN)))),
        ("Failure.battery", cf(Some(Part::Battery(1.5)))),
        ("Failure.battery", cf(Some(Part::Battery(f64::INFINITY)))),
        ("Failure.transmitter", cf(Some(Part::Transmitter(false)))),
        ("Failure.thruster", cf(Some(Part::Thruster(false)))),
        ("Failure.wheel", cf(Some(Part::Wheel(256)))),
        ("Failure.couple", cf(Some(Part::Couple(256)))),
        ("Estimate.state", ce(|x| x.state = None)),
        ("State.frame", ce(|x| x.state.as_mut().expect("state").frame = None)),
        ("Observe.frame", co(|x| x.frame = None)),
        ("Observe.measurement", co(|x| x.measurement = None)),
        ("Observe.sigma", co(|x| x.sigma = None)),
        ("Range.range", cr(|x| x.range = None)),
        ("Event.event", cv(|x| x.event = None)),
        ("Burn.isp", cb(|x| x.isp = None)),
        ("State.r", ce(|x| x.state.as_mut().expect("state").r.truncate(2))),
        ("State.v", ce(|x| x.state.as_mut().expect("state").v.push(0.0))),
        ("Estimate.covariance", ce(|x| x.covariance.truncate(20))),
        // ASSUMES: no covariance is a length, not a missing field.
        ("Estimate.covariance", ce(|x| x.covariance.clear())),
        ("Position.r", cp(|x| x.r.truncate(2))),
        ("Range.station", cr(|x| x.station.truncate(5))),
        ("Maneuver.delta_v", cm(|x| x.delta_v.truncate(2))),
        ("Burn.force", cb(|x| x.force.truncate(2))),
        ("State.r", ce(|x| x.state.as_mut().expect("state").r[0] = f64::NAN)),
        ("State.v", ce(|x| x.state.as_mut().expect("state").v[1] = f64::INFINITY)),
        ("Estimate.covariance", ce(|x| x.covariance[3] = f64::NAN)),
        ("Observe.sigma", co(|x| x.sigma = Some(f64::INFINITY))),
        ("Position.r", cp(|x| x.r[2] = f64::NAN)),
        ("Range.station", cr(|x| x.station[0] = f64::NAN)),
        ("Range.range", cr(|x| x.range = Some(f64::NAN))),
        ("Maneuver.delta_v", cm(|x| x.delta_v[0] = f64::INFINITY)),
        ("Burn.force", cb(|x| x.force[1] = f64::NAN)),
        ("Burn.isp", cb(|x| x.isp = Some(f64::NEG_INFINITY))),
        ("Observe.sigma", co(|x| x.sigma = Some(0.0))),
        ("Observe.sigma", co(|x| x.sigma = Some(-1.0))),
        ("Event.axes", cv(|x| x.axes = 2)),
        ("Event.axes", cv(|x| x.axes = -1)),
        ("covariance", ce(|x| x.covariance[0] = -1.0)),
    ]
}

#[test]
fn an_invalid_message_is_invalid_argument_naming_its_field_and_is_not_recorded() {
    let (s, session, file, rt, mut client) = live("invalid");
    let (valid, expected) = estimate(orbit(0));
    rt.block_on(async {
        for (field, input) in invalid() {
            let status = client.submit(input).await.expect_err(field);
            assert_eq!(status.code(), Code::InvalidArgument, "{field}");
            assert!(status.message().contains(field), "{field}: {}", status.message());
        }
        submit(&mut client, valid).await;
    });
    let frames = finish(rt, client, session, &file, &s);
    assert_eq!(frames.iter().map(|f| f.0.clone()).collect::<Vec<_>>(), [expected]);
}

#[test]
fn a_valid_command_and_failure_decode_to_their_events() {
    let (id, epoch) = (SpacecraftId(1), at(t0() + 4000 * SECOND));
    let cases = [
        (Ev::Command(com()), Event::Command(id, epoch, u16::MAX)),
        (fail(Part::Array(0.25)), Event::Failure(id, epoch, Failure::Array(0.25))),
        (fail(Part::Battery(0.0)), Event::Failure(id, epoch, Failure::Battery(0.0))),
        (fail(Part::Transmitter(true)), Event::Failure(id, epoch, Failure::Transmitter)),
        (fail(Part::Thruster(true)), Event::Failure(id, epoch, Failure::Thruster)),
        (fail(Part::Wheel(0)), Event::Failure(id, epoch, Failure::Wheel(0))),
        (fail(Part::Wheel(255)), Event::Failure(id, epoch, Failure::Wheel(255))),
        (fail(Part::Couple(0)), Event::Failure(id, epoch, Failure::Couple(0))),
        (fail(Part::Couple(255)), Event::Failure(id, epoch, Failure::Couple(255))),
    ];
    let (s, session, file, rt, mut client) = live("decode");
    rt.block_on(async {
        for (ev, _) in &cases {
            submit(&mut client, msg(Msg::Schedule(event(1, ev.clone())))).await;
        }
    });
    let frames = finish(rt, client, session, &file, &s);
    let want: Vec<_> = cases.iter().map(|c| Input::Schedule(c.1)).collect();
    assert_eq!(frames.iter().map(|f| f.0.clone()).collect::<Vec<_>>(), want);
}

fn fail(part: Part) -> Ev {
    Ev::Failure(proto::Failure { epoch: t0() + 4000 * SECOND, part: Some(part) })
}

#[test]
fn a_scheduled_command_is_accepted_and_its_plan_cannot_start_a_run() {
    // ASSUMES: the twin takes any in-range event; the plan then fails as an invalid plan when its run starts.
    let (s, session, file, rt, mut client) = live("command");
    let scheduled = msg(Msg::Schedule(event(0, Ev::Command(com()))));
    let outcome = rt.block_on(submit(&mut client, scheduled));
    let plan = session.estimate.borrow().clone();
    assert_eq!(outcome, Some(Out::Plan(plan.1.to_vec())));
    let twin = Twin::new(plan.0.clone(), &s.forces, &s.detectors, &s.pairs, &[]);
    assert_eq!(twin.fork().err(), Some(RunError::InvalidPlan));
    finish(rt, client, session, &file, &s);
}

#[test]
fn a_refused_frame_or_an_unknown_spacecraft_is_an_outcome_and_is_recorded() {
    let (s, session, file, rt, mut client) = live("refused");
    let (moved, moved_in) =
        estimate(CartesianState { frame: FrameId { centre: 301, ..orbit(0).frame }, ..orbit(0) });
    let (stray, stray_in) = maneuver(7);
    let outcomes = rt.block_on(async {
        let first = submit(&mut client, moved).await;
        (first, submit(&mut client, msg(Msg::Schedule(stray))).await)
    });
    let refused = Some(Out::Refused(RunError::Branch(BranchError::Spacecraft).to_string()));
    assert_eq!(outcomes, (refused.clone(), refused));
    let frames = finish(rt, client, session, &file, &s);
    assert_eq!(frames, [(moved_in, None), (Input::Schedule(stray_in), None)]);
}

/// Appends `m` to what a client holds of a prediction, as `apsis.proto` says to.
fn append(held: &mut proto::Prediction, m: proto::Prediction) {
    if m.first == 0 {
        *held = m;
        return;
    }
    assert_eq!((held.samples.len() as u64, &held.plan, held.ended), (m.first, &m.plan, false));
    let before = std::mem::replace(held, m);
    held.first = 0;
    held.samples.splice(0..0, before.samples);
    held.craft.splice(0..0, before.craft);
    held.events.splice(0..0, before.events);
    held.violations.splice(0..0, before.violations);
    held.changes.splice(0..0, before.changes);
    held.outcomes.splice(0..0, before.outcomes);
}

/// The next prediction, its messages appended up to its end.
async fn whole(stream: &mut Streaming<proto::Prediction>) -> proto::Prediction {
    let mut held = proto::Prediction::default();
    while !held.ended {
        append(&mut held, stream.message().await.expect("streams").expect("a message"));
    }
    held
}

/// The parts of the prediction of a session on [`scenario`].
fn finished() -> Parts {
    let done = spawn(scenario(), File::create("/dev/null").expect("opens"));
    drop(done.inputs);
    done.thread.join().expect("no panic").expect("recorded");
    done.prediction.borrow().clone()
}

/// The states of `parts`' samples, by epoch, then id.
fn states(parts: &[Arc<Prediction>]) -> Vec<proto::State> {
    let worlds = parts.iter().flat_map(|p| &p.samples);
    let craft = worlds.flat_map(|w| &w.spacecraft);
    craft.map(|c| wire::state(&c.orbit).expect("fits")).collect()
}

fn sent(p: &proto::Prediction) -> Vec<proto::State> {
    p.samples.iter().filter_map(|e| e.state.clone()).collect()
}

#[test]
fn predictions_arrive_part_by_part_and_a_late_client_gets_them_in_one_message() {
    let parts = finished();
    assert!(parts.len() > 3);
    let (mut session, _taken) = hand();
    let (publish, published) = watch::channel(parts[..1].into());
    session.prediction = published;
    let (rt, mut client) = connect(&session, vec![]);
    rt.block_on(async {
        let mut stream = client.predictions(proto::Empty {}).await.expect("opens").into_inner();
        let mut held = proto::Prediction::default();
        for (from, to) in [(0, 1), (1, 3), (3, parts.len())] {
            publish.send_replace(parts[..to].into());
            let m = stream.message().await.expect("streams").expect("a part");
            let first = states(&parts[..from]).len() as u64;
            assert_eq!((m.first, sent(&m)), (first, states(&parts[from..to])));
            assert_eq!((m.ended, m.stop.as_str()), (to == parts.len(), ""));
            append(&mut held, m);
            // The same parts again add nothing: the next message read is the next part.
            publish.send_replace(parts[..to].into());
            settle().await;
        }
        let mut late = client.predictions(proto::Empty {}).await.expect("opens").into_inner();
        assert_eq!(late.message().await.expect("streams"), Some(held.clone()));
        // Another prediction, its first part not the one seen: it replaces.
        publish.send_replace(finished()[..2].into());
        let newer = stream.message().await.expect("streams").expect("newer");
        assert_eq!((newer.first, sent(&newer)), (0, states(&parts[..2])));
    });
}

/// Values whose bits a careless conversion loses.
const TINY: f64 = f64::MIN_POSITIVE / 2.0;

/// A spacecraft with every part a state can hold.
fn craft() -> SpacecraftState {
    let q = Quaternion::new(0.5, -0.5, 0.5, -0.5);
    SpacecraftState {
        orbit: orbit(0),
        propellant_mass: -0.0,
        covariance: None,
        attitude: Some(Attitude {
            orientation: UnitQuaternion::new_unchecked(q),
            rate: Vector3::new(TINY, -0.0, 1.0),
        }),
        subsystems: Some(SubsystemState {
            mode: u16::MAX,
            energy: Some(-0.0),
            data: Some(TINY),
            temperature: None,
        }),
        control: Some(ControlState {
            momentum: [1.0, -0.0, TINY, 4.0, 5.0, 6.0],
            propellant: -0.0,
            dumping: true,
        }),
        phase: Phase::Free,
    }
}

/// [`craft`] as `apsis.proto` has it.
fn craft_message() -> proto::Craft {
    proto::Craft {
        propellant: Some(-0.0),
        attitude: Some(proto::Attitude {
            q: vec![-0.5, 0.5, -0.5, 0.5],
            rate: vec![TINY, -0.0, 1.0],
        }),
        levels: Some(proto::Levels {
            mode: 65_535,
            energy: Some(-0.0),
            data: Some(TINY),
            temperature: None,
        }),
        control: Some(proto::Control {
            momentum: vec![1.0, -0.0, TINY, 4.0, 5.0, 6.0],
            propellant: Some(-0.0),
            dumping: true,
        }),
    }
}

/// A part that ends on an error, holding one of each thing: a change of each crossing and an outcome of each fate.
fn full_part() -> Prediction {
    let (id, t) = (SpacecraftId(3), at(t0()));
    let changes = [
        SubsystemCrossing::Full(Quantity::Energy),
        SubsystemCrossing::Empty(Quantity::Data),
        SubsystemCrossing::Empty(Quantity::Temperature),
        SubsystemCrossing::Rule(u16::MAX),
    ];
    let change = |crossing| Change { spacecraft: id, epoch: t, crossing, mode: 2 };
    let fates = [
        Fate::Applied,
        Fate::Completed,
        Fate::Depleted,
        Fate::Cut,
        Fate::Open,
        Fate::Failed,
        Fate::Mode(7),
        Fate::Empty,
        Fate::Grounded,
    ];
    let outcome =
        |fate| schedule::Outcome { spacecraft: id, index: 4, start: t, end: at(t0() + 1), fate };
    Prediction {
        provenance: Forked { origin: Origin { plan: [2; 32], fork: Some(t) }, until: Some(t) },
        samples: vec![WorldState { spacecraft: vec![craft()] }],
        events: vec![],
        violations: vec![],
        open: vec![Violation { constraint: 1, start: Some(t), end: None, worst: -TINY, at: t }],
        least: vec![],
        stop: Some(Err(RunError::InvalidPlan)),
        changes: changes.map(change).to_vec(),
        outcomes: Some(fates.map(outcome).to_vec()),
        last: Some(WorldState { spacecraft: vec![craft()] }),
    }
}

/// What `apsis.proto` says of [`full_part`]'s changes and outcomes.
fn full_changes() -> (Vec<proto::Change>, Vec<proto::Flown>) {
    use proto::{Fate as F, change::Crossing as C};
    let crossings = [
        C::Full(proto::Quantity::Energy.into()),
        C::Empty(proto::Quantity::Data.into()),
        C::Empty(proto::Quantity::Temperature.into()),
        C::Rule(65_535),
    ];
    let change = |c| proto::Change { spacecraft: 3, epoch: t0(), mode: 2, crossing: Some(c) };
    let fates = [
        F::Applied,
        F::Completed,
        F::Depleted,
        F::Cut,
        F::Open,
        F::Failed,
        F::Mode,
        F::Empty,
        F::Grounded,
    ];
    let flown = |fate| proto::Flown {
        spacecraft: 3,
        index: 4,
        start: t0(),
        end: t0() + 1,
        fate: i32::from(fate),
        mode: (fate == F::Mode).then_some(7),
    };
    (crossings.map(change).to_vec(), fates.map(flown).to_vec())
}

#[test]
fn every_value_of_a_part_crosses_bit_for_bit() {
    let (mut session, _taken) = hand();
    session.prediction = watch::channel([Arc::new(full_part())].into()).1;
    let (rt, mut client) = connect(&session, vec![]);
    let got = rt.block_on(async {
        let mut stream = client.predictions(proto::Empty {}).await.expect("opens").into_inner();
        stream.message().await.expect("streams").expect("one")
    });
    let estimate = proto::Estimate {
        spacecraft: 0,
        state: Some(wire::state(&orbit(0)).expect("fits")),
        covariance: vec![],
    };
    let (changes, outcomes) = full_changes();
    let open = proto::Violation {
        constraint: 1,
        start: Some(t0()),
        end: None,
        worst: -TINY,
        worst_epoch: t0(),
    };
    let want = proto::Prediction {
        plan: vec![2; 32],
        fork: Some(t0()),
        until: Some(t0()),
        stop: RunError::InvalidPlan.to_string(),
        samples: vec![estimate.clone()],
        ended: true,
        craft: vec![craft_message()],
        open: vec![open],
        changes,
        outcomes,
        last: Some(proto::World { spacecraft: vec![estimate], craft: vec![craft_message()] }),
        ..proto::Prediction::default()
    };
    // Bytes, not `==`, which holds -0.0 equal to 0.0.
    assert_eq!(got.encode_to_vec(), want.encode_to_vec());
}

/// Every event a message can carry, each in a plan's schedule.
fn every_event() -> Vec<Event> {
    let (id, t) = (SpacecraftId(1), at(t0() + 4000 * SECOND));
    let vector = Vector3::new(TINY, -0.0, 1.0);
    let thrust = Thrust { force: vector, isp: 300.0, axes: Axes::Body };
    let duration = 600 * Unit::Second;
    let maneuver = |axes| ImpulsiveManeuver { epoch: t, delta_v: vector, axes };
    let failures = [
        Failure::Array(0.25),
        Failure::Battery(0.5),
        Failure::Transmitter,
        Failure::Thruster,
        Failure::Wheel(255),
        Failure::Couple(255),
    ];
    let mut events = vec![
        Event::Maneuver(id, maneuver(Axes::Inertial)),
        Event::Maneuver(id, maneuver(Axes::Rtn)),
        Event::Maneuver(id, maneuver(Axes::Body)),
        Event::Burn(id, FiniteBurn { start: t, duration, thrust }),
        Event::Command(id, t, u16::MAX),
    ];
    events.extend(failures.map(|f| Event::Failure(id, t, f)));
    events
}

/// A session by hand whose latest plan schedules `events`.
fn scheduling(events: Vec<Event>) -> (Session, Vec<u8>) {
    let (mut session, _taken) = hand();
    let mut plan = scenario().plan;
    plan.schedule = Schedule::new(events);
    session.estimate = watch::channel(Arc::new((plan, [5; 32]))).1;
    let s = scenario();
    (session, digest(&s.plan, &s.physics).expect("digests").to_vec())
}

#[test]
fn a_plans_events_come_back_as_the_events_they_are_with_the_starting_plans_digest() {
    let (session, start) = scheduling(every_event());
    let want = session.estimate.borrow().0.schedule.events().to_vec();
    let (rt, mut client) = connect(&session, vec![]);
    let plan = rt.block_on(async {
        let mut stream = client.estimates(proto::Empty {}).await.expect("opens").into_inner();
        stream.message().await.expect("streams").expect("a plan")
    });
    assert_eq!((plan.digest, plan.start), (vec![5; 32], start));
    // Sent back as an edit, they decode to the same events.
    let (mut back, mut taken) = hand();
    back.scenario = session.scenario.clone();
    let (rt, mut client) = connect(&back, vec![]);
    let got = rt.block_on(async {
        let edit = proto::Edit { remove: plan.events, add: vec![] };
        tokio::spawn(async move { submit(&mut client, msg(Msg::Edit(edit))).await });
        taken.recv().await.expect("open").0
    });
    let Input::Edit(edit) = got else { panic!("{got:?}") };
    assert_eq!(edit.remove, want);
}

#[test]
fn a_launch_step_in_a_plan_is_refused_at_the_wire() {
    let step = Event::Ascent(SpacecraftId(0), at(t0()), Action::Shutdown);
    let (session, _) = scheduling(vec![step]);
    let (rt, mut client) = connect(&session, vec![]);
    let status = rt.block_on(async {
        let mut stream = client.estimates(proto::Empty {}).await.expect("opens").into_inner();
        stream.message().await.expect_err("refused")
    });
    assert_eq!(
        (status.code(), status.message()),
        (Code::InvalidArgument, "Event.event is missing")
    );
}

/// The edit that drops the filed burn for a maneuver, as messages and as the edit they must become.
fn an_edit(filed: proto::Event) -> (proto::Edit, Edit) {
    let (m, em) = maneuver(1);
    let remove = vec![scenario().plan.schedule.events()[0]];
    (proto::Edit { remove: vec![filed], add: vec![m] }, Edit { remove, add: vec![em] })
}

/// The first of the plan's events as the service gives it.
async fn filed(client: &mut Client) -> proto::Event {
    let mut plans = client.estimates(proto::Empty {}).await.expect("opens").into_inner();
    plans.message().await.expect("streams").expect("a plan").events.remove(0)
}

#[test]
fn an_edit_sent_as_an_input_gives_the_plan_the_same_edit_gives_in_process() {
    let (s, session, file, rt, mut client) = live("edit");
    let (outcome, edit) = rt.block_on(async {
        let (message, edit) = an_edit(filed(&mut client).await);
        (submit(&mut client, msg(Msg::Edit(message))).await, edit)
    });
    let mut twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &s.process_noise);
    twin.apply(&Input::Edit(edit.clone())).expect("accepted");
    let want = digest(twin.plan(), &s.physics).expect("digests");
    assert_eq!(outcome, Some(Out::Plan(want.to_vec())));
    let frames = finish(rt, client, session, &file, &s);
    assert_eq!(frames, [(Input::Edit(edit), Some(want))]);
}

/// The draft of `edit` in process, to its end.
fn in_process(rt: &Runtime, session: &Session, edit: Edit) -> Parts {
    let mut draft = session.drafts.open();
    draft.set(edit);
    rt.block_on(async {
        loop {
            draft.drafted.changed().await.expect("open");
            let Some(d) = draft.drafted.borrow_and_update().clone() else { continue };
            let parts = d.outcome.as_ref().expect("accepted").clone();
            if parts.last().is_some_and(|p| p.stop.is_some()) {
                return parts;
            }
        }
    })
}

/// The answers to `edit` up to its prediction's end, appended. Before the first of them there may be more to `older`,
/// none of which ends its prediction.
async fn answer(
    stream: &mut Streaming<proto::Drafted>,
    edit: &proto::Edit,
    older: &proto::Edit,
) -> proto::Drafted {
    let mut held = proto::Prediction::default();
    loop {
        let mut drafted = stream.message().await.expect("streams").expect("an answer");
        if held.samples.is_empty() && drafted.edit.as_ref() == Some(older) {
            assert!(!drafted.grown.expect("accepted").ended);
            continue;
        }
        assert_eq!(drafted.edit.as_ref(), Some(edit));
        append(&mut held, drafted.grown.take().expect("accepted"));
        if held.ended {
            drafted.grown = Some(held);
            return drafted;
        }
    }
}

/// [`scenario`] for 1000 days, sampled every five: a prediction long to compute and small to send.
fn long() -> Scenario {
    let mut s = scenario();
    s.plan.end = orbit(0).epoch + 1000 * Unit::Day;
    s.plan.output = 5 * Unit::Day;
    s
}

#[test]
fn a_draft_over_the_service_is_the_draft_in_process_and_the_newest_edit_wins() {
    let (s, session, file, rt, mut client) = live_on("draft", long);
    let (first, newer) = rt.block_on(async {
        let filed = filed(&mut client).await;
        (an_edit(filed.clone()), proto::Edit { remove: vec![filed], add: vec![] })
    });
    let parts = in_process(&rt, &session, Edit { add: vec![], ..first.1.clone() });
    let (send, edits) = mpsc::channel(1);
    rt.block_on(async {
        let edits = ReceiverStream::new(edits);
        let mut stream = client.draft(edits).await.expect("opens").into_inner();
        send.send(first.0.clone()).await.expect("open");
        let older = stream.message().await.expect("streams").expect("an answer");
        assert_eq!(older.on, digest(&s.plan, &s.physics).expect("digests"));
        assert_eq!(older.edit.as_ref(), Some(&first.0));
        assert!(!older.grown.expect("accepted").ended);
        // While the older edit is still being predicted.
        send.send(newer.clone()).await.expect("open");
        let answered = answer(&mut stream, &newer, &first.0).await;
        let grown = answered.grown.expect("accepted");
        assert_eq!((sent(&grown), answered.refused.as_str()), (states(&parts), ""));
        let fork = parts[0].provenance.origin.fork.map(ns);
        assert_eq!((grown.fork, grown.until.is_some()), (fork, true));
        // The session's plan holds one burn, so twice is one too many.
        let twice = proto::Edit {
            remove: [newer.remove.clone(), newer.remove.clone()].concat(),
            add: vec![],
        };
        send.send(twice.clone()).await.expect("open");
        let refused = stream.message().await.expect("streams").expect("an answer");
        let why = RunError::Branch(BranchError::NoSuchEvent).to_string();
        assert_eq!((refused.edit, refused.refused, refused.grown), (Some(twice), why, None));
        drop(send);
        assert_eq!(stream.message().await.expect("streams"), None);
    });
    // A draft is no input.
    assert_eq!(finish(rt, client, session, &file, &s), []);
}

#[test]
fn an_edit_that_is_no_edit_ends_the_draft_with_invalid_argument() {
    let (s, session, file, rt, mut client) = live("draft-invalid");
    let status = rt.block_on(async {
        let bad = proto::Edit { remove: vec![], add: vec![proto::Event::default()] };
        let edits = tokio_stream::once(bad).chain(tokio_stream::pending());
        let mut stream = client.draft(edits).await.expect("opens").into_inner();
        stream.message().await.expect_err("refused")
    });
    assert_eq!(
        (status.code(), status.message()),
        (Code::InvalidArgument, "Event.event is missing")
    );
    finish(rt, client, session, &file, &s);
}

#[test]
fn the_sessions_end_ends_a_draft_call() {
    // Drafts of no session: closed from the start, as an ended session's are.
    let (session, _taken) = hand();
    let (rt, mut client) = connect(&session, vec![]);
    let last = rt.block_on(async {
        let mut stream = client.draft(tokio_stream::pending()).await.expect("opens").into_inner();
        stream.message().await.expect("ends")
    });
    assert_eq!(last, None);
}

fn origin(s: &Scenario, plan: &Plan) -> Vec<u8> {
    let run = Run::new(plan.clone(), &s.forces, &s.detectors, &s.pairs).expect("valid");
    run.origin().plan.to_vec()
}

#[test]
fn estimates_and_predictions_give_the_current_plan_then_a_newer_one() {
    let (s, session, file, rt, mut client) = live("streams");
    let (m, em) = maneuver(0);
    let published = session.prediction.clone();
    let mut twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &s.process_noise);
    twin.apply(&Input::Schedule(em)).expect("accepted");
    // The plan `p` ran to its end, with samples by epoch, then id: 0, 1 at each.
    let ordered = |p: &proto::Prediction, plan: Vec<u8>| {
        let keys: Vec<_> = p
            .samples
            .iter()
            .map(|e| (e.state.as_ref().expect("state").epoch, e.spacecraft))
            .collect();
        assert_eq!((&p.plan, p.stop.as_str()), (&plan, ""));
        // The session forks each plan afresh: `fork` is its first sample (always set), `until` none (the
        // domain `Provenance` has no change to date). Each is read from the session's own watch.
        let domain = published.borrow()[0].provenance;
        assert!(domain.origin.fork.is_some() && domain.until.is_none());
        assert_eq!((p.fork, p.until), (domain.origin.fork.map(ns), domain.until.map(ns)));
        assert!(
            keys.len() > 200
                && keys[..2].iter().map(|k| k.1).eq([0, 1])
                && keys.windows(2).all(|w| w[0] < w[1])
        );
    };
    rt.block_on(async {
        let mut plans = client.estimates(proto::Empty {}).await.expect("opens").into_inner();
        let mut predictions =
            client.predictions(proto::Empty {}).await.expect("opens").into_inner();
        let first = plans.message().await.expect("streams").expect("a plan");
        assert_eq!(first.digest, digest(&s.plan, &s.physics).expect("digests"));
        let estimate = |i: usize| proto::Estimate {
            spacecraft: 0,
            state: Some(state(orbit(i), ns(orbit(0).epoch))),
            covariance: vec![],
        };
        assert_eq!(first.spacecraft[0], estimate(0));
        ordered(&whole(&mut predictions).await, origin(&s, &s.plan));
        let outcome = submit(&mut client, msg(Msg::Schedule(m))).await;
        let newer = plans.message().await.expect("streams").expect("a newer plan");
        assert_eq!((outcome, newer.digest.len()), (Some(Out::Plan(newer.digest)), 32));
        ordered(&whole(&mut predictions).await, origin(&s, twin.plan()));
    });
    finish(rt, client, session, &file, &s);
}

#[test]
fn health_has_one_source_per_entry_in_order_with_every_counter() {
    let counts = Counts {
        lines: 4,
        delivered: 5,
        late: 6,
        duplicate: 7,
        expired: 8,
        missing: 9,
        invalid: 10,
    };
    let a = Health { counts, connected: true, connections: 1, torn: 2, stale: 3 };
    let (_a, a_rx) = watch::channel(a);
    let (_b, b_rx) = watch::channel(Health::default());
    let got = health(vec![("tcp:a".to_owned(), a_rx), ("file:b".to_owned(), b_rx)]);
    let first = proto::Source {
        transport: "tcp:a".to_owned(),
        connected: true,
        connections: 1,
        torn: 2,
        stale: 3,
        lines: 4,
        delivered: 5,
        late: 6,
        duplicate: 7,
        expired: 8,
        missing: 9,
        invalid: 10,
    };
    assert_eq!(
        got,
        [first, proto::Source { transport: "file:b".to_owned(), ..Default::default() }]
    );
}

fn health(sources: Sources) -> Vec<proto::Source> {
    let (session, _taken) = hand();
    let (rt, mut client) = connect(&session, sources);
    rt.block_on(client.health(proto::Empty {})).expect("answers").into_inner().sources
}

#[test]
fn health_without_ingestions_is_an_empty_list() {
    assert_eq!(health(vec![]), []);
}

#[test]
fn a_submit_to_a_full_channel_waits_and_is_taken_after_those_queued_when_room_is_made() {
    let (session, mut taken) = hand();
    let (rt, mut client) = connect(&session, vec![]);
    let queued = fill(&session);
    let (m, em) = maneuver(0);
    rt.block_on(async {
        let waiting = tokio::spawn(async move { submit(&mut client, msg(Msg::Schedule(m))).await });
        settle().await;
        assert!(!waiting.is_finished());
        for want in queued {
            assert_eq!(taken.recv().await.expect("open").0, want);
        }
        let (input, reply) = taken.recv().await.expect("open");
        assert_eq!(input, Input::Schedule(em));
        reply.expect("a reply wanted").send(Ok([7; 32])).expect("the submit waits");
        assert_eq!(waiting.await.expect("no panic"), Some(Out::Plan(vec![7; 32])));
    });
}

#[test]
fn a_deadline_expiring_while_awaiting_room_is_not_taken_when_room_is_made_later() {
    let (session, mut taken) = hand();
    let (rt, mut client) = connect(&session, vec![]);
    let queued = fill(&session);
    rt.block_on(async {
        let mut request = Request::new(msg(Msg::Schedule(maneuver(0).0)));
        request.set_timeout(Duration::from_millis(50));
        let status = client.submit(request).await.expect_err("expires");
        assert_eq!(status.code(), Code::Cancelled);
        // The client's timer fires before the server's, which may still hold the send: room made at the client's error
        // would take the expired input (ADR 0046, T-0255, 3 runs of 3). Made 100 ms later, the server's has dropped it.
        tokio::time::sleep(Duration::from_millis(100)).await;
        let mut got = vec![taken.recv().await.expect("open").0];
        settle().await;
        while let Ok((input, _)) = taken.try_recv() {
            got.push(input);
        }
        assert_eq!(got, queued);
    });
}

#[test]
fn a_closed_session_is_unavailable() {
    let (session, taken) = hand();
    drop(taken);
    let (rt, mut client) = connect(&session, vec![]);
    let status = rt.block_on(client.submit(estimate(orbit(0)).0)).expect_err("closed");
    assert_eq!(status.code(), Code::Unavailable);
}

#[test]
fn an_epoch_past_two_to_the_63_ns_is_out_of_range() {
    let epoch = Epoch::from_duration(3 * Unit::Century, TimeScale::ET);
    let e = wire::state(&CartesianState { epoch, ..orbit(0) }).expect_err("300 years > 2^63 ns");
    assert_eq!((e, tonic::Status::from(e).code()), (WireError::Epoch, Code::OutOfRange));
}

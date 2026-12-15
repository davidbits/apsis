//! `apsis_net::{service, wire}` against ADR 0046 and its amendment "the service in Rust": the generated `TwinClient`
//! over a loopback `Channel`; a session on `leo-24h` and a second spacecraft (the record's fold is the reference) or
//! built by hand. A runtime per test, built by hand. Only the deadline test waits on a timer. What the ADR leaves open
//! and the tests assume is marked `ASSUMES`.

use apsis_core::{estimate::*, filter::*, frame::FrameId, maneuver::*, state::CartesianState};
use apsis_io::scenario::{Format, Scenario, parse};
use apsis_io::{
    session::{Frame, read},
    telemetry::Counts,
};
use apsis_net::proto::{self, input::Input as Msg, observe::Measurement as Meas};
use apsis_net::proto::{event::Event as Ev, outcome::Outcome as Out, twin_client::TwinClient};
use apsis_net::session::{CAPACITY, Reply, Session, spawn};
use apsis_net::wire::{self, WireError};
use apsis_net::{ingest::Health, service};
use apsis_sim::{branch::BranchError, run::*, schedule::Event, snapshot::digest};
use apsis_sim::{twin::*, world::SpacecraftId};
use hifitime::{Epoch, TimeScale, Unit};
use nalgebra::{Matrix6, Vector3};
use proptest::prelude::*;
use std::path::{Path, PathBuf};
use std::{fs::File, sync::Arc, time::Duration};
use tokio::runtime::{Builder, Runtime};
use tokio::sync::{mpsc, watch};
use tonic::transport::{Channel, Endpoint, Server, server::TcpIncoming};
use tonic::{Code, Request};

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

fn frame(f: FrameId) -> Option<proto::Frame> {
    Some(proto::Frame { centre: f.centre, orientation: f.orientation })
}

/// `o` at `epoch` ET ns, from the hand-written schema.
fn state(o: CartesianState, epoch: i64) -> proto::State {
    let vec3 = |v: Vector3<f64>| v.as_slice().to_vec();
    proto::State { epoch, frame: frame(o.frame), r: vec3(o.position), v: vec3(o.velocity) }
}

/// The identity as the lower triangle by rows: ones at 0, 2, 5, 9, 14, 20 (ADR 0044).
fn cov() -> Vec<f64> {
    (0..21).map(|k| f64::from(u8::from([0, 2, 5, 9, 14, 20].contains(&k)))).collect()
}

fn est(o: CartesianState) -> proto::Estimate {
    proto::Estimate { spacecraft: 0, state: Some(state(o, t0())), covariance: cov() }
}

fn obs(m: Meas) -> proto::Observe {
    let (epoch, frame, sigma) = (t0(), frame(orbit(0).frame), Some(100.0));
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
    let file = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("service-{name}.rec"));
    let session = spawn(scenario(), File::create(&file).expect("creates"));
    let (rt, client) = connect(&session, vec![]);
    (scenario(), session, file, rt, client)
}

/// A session whose twin is the test: it holds the receiver of the inputs, nobody answers.
fn hand() -> (Session, mpsc::Receiver<(Input, Option<Reply>)>) {
    let s = scenario();
    let first = digest(&s.plan, &s.physics).expect("digests");
    let (inputs, taken) = mpsc::channel(CAPACITY);
    let estimate = watch::channel(Arc::new((s.plan, first))).1;
    let prediction = watch::channel(None).1;
    let thread = std::thread::spawn(|| Ok(()));
    (Session { inputs, estimate, prediction, thread }, taken)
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
    queued.iter().for_each(|&i| session.inputs.try_send((i, None)).expect("room"));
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
        frames.iter().map(|f| f.0).collect::<Vec<_>>(),
        script.iter().map(|x| x.1).collect::<Vec<_>>()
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

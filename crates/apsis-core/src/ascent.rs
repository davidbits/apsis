//! Launch vehicles and ascent (ADR 0051).
use crate::atmosphere::{Edge, Jump, height_bound};
use crate::ephemeris::Ephemeris;
use crate::force::{ForceModel, Segment};
use crate::frame::{FrameId, geodetic};
use crate::maneuver::G0;
use crate::propagator::EventFunction;
use hifitime::{Duration, Epoch};
use nalgebra::{Vector3, Vector6};
use serde::{Deserialize, Serialize};
use standard_atmosphere as sa;
use std::sync::Arc;

/// Thrust over one piece of a burn, linear in time from the piece's start.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Firing {
    /// Vacuum thrust at the piece's start, N.
    pub thrust: f64,
    /// Rate of the vacuum thrust, N/s.
    pub slope: f64,
    /// Vacuum specific impulse, s.
    pub isp: f64,
    /// Nozzle exit area, m^2.
    pub exit_area: f64,
}

impl Firing {
    /// Propellant consumed over [0, t] s from the piece's start, kg: (thrust t + slope t^2 / 2) / (isp G0).
    #[must_use]
    pub fn consumed(&self, t: f64) -> f64 {
        (self.thrust * t + 0.5 * self.slope * t * t) / (self.isp * G0)
    }
}

/// An engine, or a cluster firing as one.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Engine {
    /// Vacuum thrust at full throttle, N.
    pub thrust: f64,
    /// Vacuum specific impulse, s.
    pub isp: f64,
    /// Nozzle exit area, m^2.
    pub exit_area: f64,
    /// (s after ignition, fraction in (0, 1]), times rising from 0, linear between knots, the last held.
    /// Empty: full throttle.
    pub throttle: Vec<(f64, f64)>,
}

impl Engine {
    /// The burn as pieces (start in s after ignition, firing), one per throttle knot reached, until `cutoff` s
    /// or until `propellant` kg is gone, whichever is first; the last entry is (end, None). `cutoff` may be
    /// infinite. No piece is empty: a knot at the end starts none. Assumes a valid engine and
    /// `propellant` > 0, `cutoff` > 0.
    #[must_use]
    pub fn firings(&self, propellant: f64, cutoff: f64) -> Vec<(f64, Option<Firing>)> {
        let knots = if self.throttle.is_empty() { &[(0.0, 1.0)] } else { &self.throttle[..] };
        let mut pieces = Vec::new();
        let mut left = propellant;
        for (i, &(start, fraction)) in knots.iter().enumerate() {
            if start >= cutoff {
                break;
            }
            let next = knots.get(i + 1).copied();
            let slope = next.map_or(0.0, |(t, f)| self.thrust * (f - fraction) / (t - start));
            let firing = Firing {
                thrust: self.thrust * fraction,
                slope,
                isp: self.isp,
                exit_area: self.exit_area,
            };
            let span = next.map_or(cutoff, |(t, _)| t.min(cutoff)) - start;
            pieces.push((start, Some(firing)));
            if span.is_infinite() || firing.consumed(span) >= left {
                // Smallest positive root of thrust t + slope t^2 / 2 = isp G0 left, in the cancellation-free form.
                let c = self.isp * G0 * left;
                let t =
                    2.0 * c / (firing.thrust + (firing.thrust.powi(2) + 2.0 * slope * c).sqrt());
                pieces.push((start + t, None));
                return pieces;
            }
            left -= firing.consumed(span);
        }
        pieces.push((cutoff, None));
        pieces
    }
}

/// Aerodynamic coefficients of one configuration over Mach number and angle of attack.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Aero {
    /// Reference area, m^2.
    pub area: f64,
    /// Mach numbers, rising.
    pub mach: Vec<f64>,
    /// Angles of attack, rad, rising.
    pub alpha: Vec<f64>,
    /// Drag coefficients, row-major: `drag[i * alpha.len() + j]` at `mach[i]`, `alpha[j]`.
    pub drag: Vec<f64>,
    /// Lift coefficients, as `drag`; empty: zero.
    pub lift: Vec<f64>,
}

impl Aero {
    /// (drag, lift) coefficients, bilinear between nodes and clamped to the table's edges.
    #[must_use]
    pub fn coefficients(&self, mach: f64, alpha: f64) -> (f64, f64) {
        let (i, i1, u) = bracket(&self.mach, mach);
        let (j, j1, v) = bracket(&self.alpha, alpha);
        let n = self.alpha.len();
        let blend = |table: &[f64]| {
            if table.is_empty() {
                return 0.0;
            }
            let row = |k: usize| table[k * n + j] * (1.0 - v) + table[k * n + j1] * v;
            row(i) * (1.0 - u) + row(i1) * u
        };
        (blend(&self.drag), blend(&self.lift))
    }
}

/// Cell of a rising `axis` holding `x` clamped to it: the node below, the node above and the weight of the latter.
fn bracket(axis: &[f64], x: f64) -> (usize, usize, f64) {
    let last = axis.len() - 1;
    let lo = axis.partition_point(|&a| a <= x).saturating_sub(1).min(last.saturating_sub(1));
    let hi = (lo + 1).min(last);
    if hi == lo {
        (lo, hi, 0.0)
    } else {
        (lo, hi, ((x - axis[lo]) / (axis[hi] - axis[lo])).clamp(0.0, 1.0))
    }
}

/// One guidance programme.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Steering {
    /// (s after liftoff, rad above the horizontal), linear between knots, held at both ends.
    Pitch(Vec<(f64, f64)>),
    /// Thrust along the air-relative velocity.
    GravityTurn,
}

/// What a stack flies by; on the stack's configuration.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Vehicle {
    /// When the vehicle leaves the pad.
    pub liftoff: Epoch,
    /// Azimuth of the pitch plane, rad from the current local north towards east.
    pub azimuth: f64,
    /// Guidance programmes; a command selects one by index, the first from liftoff.
    pub steering: Vec<Steering>,
    /// Coefficients of the whole stack, then after each separation.
    pub aero: Vec<Aero>,
}

/// The vehicle's discrete state over a segment.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Flight {
    /// The engine firing, if one is.
    pub firing: Option<Firing>,
    /// Index into [`Vehicle::steering`].
    pub steering: u32,
    /// Index into [`Vehicle::aero`]: the separations so far.
    pub aero: u32,
}

/// Still air.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Air {
    /// Density, kg/m^3.
    pub density: f64,
    /// Pressure, Pa.
    pub pressure: f64,
    /// Speed of sound, m/s.
    pub sound_speed: f64,
}

/// U.S. Standard Atmosphere 1976 at a geometric `height`, m; `None` above 86 km. Below zero the lowest layer
/// continues.
#[must_use]
pub fn air(height: f64) -> Option<Air> {
    (height <= 86e3).then(|| {
        let h = sa::geopotential_from_geometric(height);
        let temperature = sa::temperature_k_from_geopotential_m(h);
        Air {
            density: sa::density_kg_m3_from_geopotential_m(h),
            pressure: sa::pressure_pa_from_geopotential_m(h),
            sound_speed: (1.4 * sa::R_AIR * temperature).sqrt(),
        }
    })
}

/// Thrust, drag and lift of a launch vehicle on [`Segment::flight`], m/s^2 in J2000 axes, the segment centred on the
/// Earth; nothing, and no lookup, when that is `None`, or without a firing over 86 km and 1 m above the equatorial
/// radius, which is above the air at any latitude. The air turns with the Earth (`v_rel = v - w x r`, w and R of
/// [`Ephemeris::rotation`] into ITRF93) and is [`air`] at the WGS 84 height, none above 86 km: the one edge. Thrust,
/// N, `max(0, thrust + slope t - p exit_area)` along the steering axis; drag `-q S C_D u`, lift `q S C_L n`, `q = rho
/// |v_rel|^2 / 2`, `u = v_rel / |v_rel|`, n the unit normal to u towards the axis, none within 1e-12 rad of alpha 0
/// or pi; all over [`Segment::mass_at`].
///
/// Where the force is computed, so with a firing or not over that bound, it is NaN without the rotation, for a
/// non-finite t or for a steering or aero index the vehicle lacks. Coasting over the bound none of these is read: a bad
/// index adds nothing in silence, so the caller must refuse it at load.
pub struct Ascent {
    ephemeris: Arc<Ephemeris>,
    vehicle: Vehicle,
    edges: [Box<dyn EventFunction>; 1],
}

impl Ascent {
    /// The force of `vehicle`, with the Earth's orientation from `ephemeris`.
    #[must_use]
    pub fn new(ephemeris: Arc<Ephemeris>, vehicle: Vehicle) -> Self {
        let edge = Edge { ephemeris: ephemeris.clone(), jump: Jump::Height(86e3) };
        Self { edges: [Box::new(edge)], ephemeris, vehicle }
    }

    /// The force, N in J2000 axes; `None` where [`Ascent`] adds NaN.
    fn force(&self, s: &Segment, flight: Flight, t: f64, y: &Vector6<f64>) -> Option<Vector3<f64>> {
        let epoch = t.is_finite().then(|| s.epoch + Duration::from_seconds(t))?;
        let (rot, w) = self.ephemeris.rotation(FrameId::EARTH_ITRF93.orientation, epoch).ok()?;
        let (r, v) = (y.fixed_rows::<3>(0), y.fixed_rows::<3>(3));
        let g = geodetic(&(rot * r));
        // Up, east and north at the vehicle, ITRF93.
        let (lat, lon) = (g.latitude, g.longitude);
        let up = Vector3::new(lat.cos() * lon.cos(), lat.cos() * lon.sin(), lat.sin());
        let east = Vector3::new(-lon.sin(), lon.cos(), 0.0);
        let v_rel = v - w.cross(&r);
        let (speed, u) = (v_rel.norm(), v_rel.try_normalize(0.0));
        let x = match self.vehicle.steering.get(flight.steering as usize)? {
            Steering::Pitch(knots) => {
                let since = s.epoch.to_et_duration() - self.vehicle.liftoff.to_et_duration();
                let theta = pitch(knots, since.to_seconds() + t)?;
                let (sin_a, cos_a) = self.vehicle.azimuth.sin_cos();
                let level = cos_a * up.cross(&east) + sin_a * east;
                rot.transpose() * (theta.cos() * level + theta.sin() * up)
            }
            Steering::GravityTurn => u.unwrap_or(rot.transpose() * up),
        };
        let aero = self.vehicle.aero.get(flight.aero as usize)?;
        let air = air(g.height);
        let p = air.map_or(0.0, |air| air.pressure);
        let thrust =
            flight.firing.map_or(0.0, |f| (f.thrust + f.slope * t - p * f.exit_area).max(0.0));
        let Some((air, u)) = air.zip(u) else { return Some(x * thrust) };
        let alpha = x.cross(&u).norm().atan2(x.dot(&u));
        let (drag, lift) = aero.coefficients(speed / air.sound_speed, alpha);
        let qs = 0.5 * air.density * speed * speed * aero.area;
        let normal = (x - u * x.dot(&u)).try_normalize(1e-12).unwrap_or_default();
        Some(x * thrust - u * (qs * drag) + normal * (qs * lift))
    }
}

/// Pitch, rad, at `tau` s after liftoff: linear between `knots`, held at both ends; `None` without knots.
fn pitch(knots: &[(f64, f64)], tau: f64) -> Option<f64> {
    let last = knots.len().checked_sub(1)?;
    let i = knots.partition_point(|&(k, _)| k <= tau);
    let ((t0, p0), (t1, p1)) = (knots[i.saturating_sub(1)], knots[i.min(last)]);
    Some(if i == 0 || i > last { p0 } else { p0 + (p1 - p0) * (tau - t0) / (t1 - t0) })
}

impl ForceModel for Ascent {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        let Some(flight) = s.flight else { return };
        if flight.firing.is_none() && height_bound(y) > 86e3 + 1.0 {
            return;
        }
        *a += self.force(s, flight, t, y).map_or(Vector3::repeat(f64::NAN), |f| f / s.mass_at(t));
    }

    fn edges(&self) -> &[Box<dyn EventFunction>] {
        &self.edges
    }
}

/// The WGS 84 height, m: its falling root is a part's impact (ADR 0051). NaN without the Earth's orientation or
/// for a non-finite t.
pub struct Impact(Edge);

impl Impact {
    /// The height with the Earth's orientation from `ephemeris`.
    #[must_use]
    pub fn new(ephemeris: Arc<Ephemeris>) -> Self {
        Self(Edge { ephemeris, jump: Jump::Height(0.0) })
    }
}

impl EventFunction for Impact {
    fn value(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> f64 {
        self.0.height(s, t, y)
    }

    fn max_check(&self) -> f64 {
        self.0.max_check()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::{Geodetic, WGS84_RADIUS};

    #[test]
    fn the_second_alpha_cell_reads_its_own_columns() {
        // Row 0 nodes 1 and 2 are 20 and 30: 25 at alpha 1.5. 1e-12: one blend of exact inputs, rounding 1e-15.
        let aero = Aero {
            area: 1.0,
            mach: vec![0.0, 1.0],
            alpha: vec![0.0, 1.0, 2.0],
            drag: vec![10.0, 20.0, 30.0, 40.0, 50.0, 60.0],
            lift: vec![],
        };
        approx::assert_relative_eq!(aero.coefficients(0.0, 1.5).0, 25.0, max_relative = 1e-12);
    }

    #[test]
    fn pitch_interpolates_from_a_later_knot_and_holds_at_both_ends() {
        // (s, rad) hand values: 15 s is halfway from (10, 0.5) to (20, 0.3); before the first and after the last, held.
        let knots = [(0.0, 1.0), (10.0, 0.5), (20.0, 0.3)];
        for (tau, want) in [(15.0, 0.4), (-1.0, 1.0), (25.0, 0.3)] {
            assert!(pitch(&knots, tau).is_some_and(|p| (p - want).abs() <= 1e-12 * want), "{tau}");
        }
        assert_eq!(pitch(&[], 0.0), None);
    }

    /// An `Ascent` with no firing and its one `aero` over (0, 0) at 10 km, the air 150 m/s north, J2000.
    fn at_10_km(mach: Vec<f64>, drag: Vec<f64>) -> (Ascent, Segment, Vector6<f64>) {
        let var = |name| std::env::var(format!("APSIS_DATASET_{name}")).expect("run by the gate");
        let [spk, gm, pck, bpc] = ["DE440S", "GM_DE440", "PCK00011", "EARTH_BPC"].map(var);
        let kernels = Ephemeris::load(&[spk.as_ref(), bpc.as_ref()], gm.as_ref(), pck.as_ref());
        let ephemeris = Arc::new(kernels.expect("loads"));
        let (epoch, steering) = (Epoch::from_et_seconds(8.020_512e8), vec![Steering::GravityTurn]);
        let (m, w) = ephemeris.rotation(FrameId::EARTH_ITRF93.orientation, epoch).expect("kernel");
        let r = m.transpose() * Vector3::new(WGS84_RADIUS + 10e3, 0.0, 0.0);
        let v = m.transpose() * Vector3::new(0.0, 0.0, 150.0) + w.cross(&r);
        let s = Segment {
            epoch,
            frame: FrameId::EARTH_J2000,
            mass: 1.0,
            thrust: None,
            drag: None,
            radiation: None,
            inertia: None,
            flight: Some(Flight { firing: None, steering: 0, aero: 0 }),
        };
        let aero = vec![Aero { area: 1.0, mach, alpha: vec![0.0], drag, lift: vec![] }];
        let vehicle = Vehicle { liftoff: epoch, azimuth: 0.0, steering, aero };
        (Ascent::new(ephemeris, vehicle), s, Vector6::from_iterator(r.iter().chain(&v).copied()))
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
    fn mach_is_the_air_speed_over_the_us76_sound_speed() {
        // US76 (NOAA, 1976) Table I, 10 km: sound speed 299.53 m/s. C_D = M below Mach 1 against C_D = 1: the drag
        // ratio is M = 150 / 299.53. 2e-5: the table's five figures.
        let drag = |mach, drag| {
            let (ascent, s, y) = at_10_km(mach, drag);
            let mut a = Vector3::zeros();
            ascent.accelerate(&s, 0.0, &y, &mut a);
            a.norm()
        };
        let ratio = drag(vec![0.0, 1.0], vec![0.0, 1.0]) / drag(vec![0.0], vec![1.0]);
        approx::assert_relative_eq!(ratio, 150.0 / 299.53, max_relative = 2e-5);
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
    fn the_one_edge_is_the_height_less_86_km() {
        // 10 km - 86 km; 1e-6 m: the geodetic height is good to 1e-7 m.
        let (ascent, s, y) = at_10_km(vec![0.0], vec![1.0]);
        assert_eq!(ascent.edges().len(), 1);
        approx::assert_abs_diff_eq!(ascent.edges()[0].value(&s, 0.0, &y), -76e3, epsilon = 1e-6);
    }

    /// ET, s: 10 s past the end of the Earth orientation kernel.
    const OUTSIDE: f64 = 4_002_609_679.0;

    /// J2000 state at `latitude`, deg, and WGS 84 `height`, m, the air 150 m/s along the Earth's axis.
    fn state(force: &Ascent, s: &Segment, latitude: f64, height: f64) -> Vector6<f64> {
        let itrf93 = FrameId::EARTH_ITRF93.orientation;
        let (m, w) = force.ephemeris.rotation(itrf93, s.epoch).expect("kernel");
        let g = Geodetic { latitude: latitude.to_radians(), longitude: 1.0, height };
        let r = m.transpose() * g.itrf93();
        let v = m.transpose() * Vector3::new(0.0, 0.0, 150.0) + w.cross(&r);
        Vector6::from_iterator(r.iter().chain(&v).copied())
    }

    fn with(s: &Segment, firing: Option<Firing>) -> Segment {
        Segment { flight: Some(Flight { firing, steering: 0, aero: 0 }), ..*s }
    }

    const ENGINE: Firing = Firing { thrust: 1e3, slope: 0.0, isp: 300.0, exit_area: 0.5 };

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
    fn a_stack_coasting_over_the_air_turns_no_earth() {
        // Outside the kernel a turn gives NaN. 86 km and 1 m over the equatorial radius is 86 km high at any latitude;
        // below that, and under thrust, whose axis is Earth-fixed, the Earth is turned.
        let (force, inside, _) = at_10_km(vec![0.0], vec![1.0]);
        let s = Segment { epoch: Epoch::from_et_seconds(OUTSIDE), ..inside };
        let y = |over| Vector6::new(0.0, WGS84_RADIUS + 86e3 + over, 0.0, 7.8e3, 0.0, 0.0);
        let add = |s, over| {
            let mut a = Vector3::new(1.0, -2.0, 3.0);
            force.accelerate(&s, 0.0, &y(over), &mut a);
            a
        };
        let edge = |t, over| force.edges()[0].value(&s, t, &y(over));
        for over in [1.5, 300e3] {
            assert_eq!(add(s, over), Vector3::new(1.0, -2.0, 3.0), "{over} m");
            approx::assert_abs_diff_eq!(edge(0.0, over), over, epsilon = 1e-8);
        }
        assert!(add(s, 1.0).x.is_nan() && add(with(&s, Some(ENGINE)), 300e3).x.is_nan());
        assert!(edge(0.0, 1.0).is_nan() && edge(f64::NAN, 1.5).is_nan());
        // Inside the kernel an index the vehicle lacks is as silent over the bound, and NaN where the force is computed.
        for (steering, aero) in [(1, 0), (0, 1)] {
            let bad =
                |firing| Segment { flight: Some(Flight { firing, steering, aero }), ..inside };
            assert_eq!(add(bad(None), 1.5), Vector3::new(1.0, -2.0, 3.0), "{steering} {aero}");
            let computed = [add(bad(None), 1.0), add(bad(Some(ENGINE)), 300e3)];
            assert!(computed.iter().all(|a| a.x.is_nan()), "{steering} {aero}: {computed:?}");
        }
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
    fn drag_ends_at_86_km_of_height_at_every_latitude_and_thrust_goes_on() {
        // C_D S = 1 m^2 over 1 kg: at 85 km US76 Table I has 8.2196e-6 kg/m^3, q = rho 150^2 / 2 = 0.0924705 N, 2.5e-5: two
        // of its last digits. The pole at 86 km is 64.6 km over the equatorial radius. p A_e = 0 above: 1000 m/s^2.
        let (force, s, _) = at_10_km(vec![0.0], vec![1.0]);
        let size = |firing, latitude, height| {
            let mut a = Vector3::zeros();
            force.accelerate(&with(&s, firing), 0.0, &state(&force, &s, latitude, height), &mut a);
            a.norm()
        };
        for latitude in [0.0, 45.0, 90.0] {
            approx::assert_relative_eq!(
                size(None, latitude, 85e3),
                0.092_470_5,
                max_relative = 2.5e-5
            );
            assert!(size(None, latitude, 86e3 - 1e-3) > 0.07, "{latitude}");
            for height in [86e3 + 1e-3, 86e3 + 2.0, 110e3, 400e3] {
                assert_eq!(size(None, latitude, height), 0.0, "{latitude} {height}");
                let thrust = size(Some(ENGINE), latitude, height);
                approx::assert_relative_eq!(thrust, 1e3, max_relative = 1e-12);
            }
        }
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
    fn over_the_air_nothing_moves_a_bit_of_the_force_or_the_side_of_the_edge() {
        // Against the force that turns the Earth at every height, and the side by the height each state is made at.
        let (force, s, _) = at_10_km(vec![0.0], vec![1.0]);
        let heights = [-1e3, 0.0, 10e3, 85e3, 86e3 - 1e-3, 86e3 + 1e-3, 86e3 + 0.999, 86e3 + 1.001];
        for height in heights.into_iter().chain([107e3, 108e3, 400e3, 35_786e3]) {
            for latitude in [0.0, 1.0, 45.0, 90.0] {
                let y = state(&force, &s, latitude, height);
                for s in [None, Some(ENGINE)].map(|firing| with(&s, firing)) {
                    let mut a = Vector3::new(1.0, -2.0, 3.0);
                    let turned = force.force(&s, s.flight.expect("set"), 0.0, &y).expect("kernel");
                    let want = a + turned / s.mass_at(0.0);
                    force.accelerate(&s, 0.0, &y, &mut a);
                    assert_eq!(a.map(f64::to_bits), want.map(f64::to_bits), "{latitude} {height}");
                }
                let side = force.edges()[0].value(&s, 0.0, &y).signum();
                assert_eq!(side, (height - 86e3).signum(), "{latitude} {height}");
            }
        }
    }
}

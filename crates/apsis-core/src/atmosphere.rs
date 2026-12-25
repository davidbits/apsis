//! Atmospheric density and drag on an Earth orbit (ADR 0027), and NRLMSISE-00 (ADR 0029).
//!
//! [`Nrlmsise00`] is Picone et al. (2002), doi:10.1029/2002JA009430, through the `nrlmsise00`
//! crate, which matches Brodowski's C bit for bit. Its inputs follow `nrlmsise-00.h`: WGS 84 geodetic height
//! km, latitude and longitude deg; UTC day of year and seconds; mean local solar time, h, as UT + longitude / 15.

use crate::ephemeris::Ephemeris;
use crate::force::{ForceModel, Segment, difference};
use crate::frame::{FrameId, WGS84_RADIUS, geodetic};
use crate::propagator::EventFunction;
use crate::space_weather::SpaceWeather;
use crate::time::utc_day;
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix3x6, Vector3, Vector6};
use nrlmsise00::{Input, MagneticActivity, Model};
use serde::{Deserialize, Serialize};
use std::sync::Arc;

/// Vallado 4th ed. (2013), Table 8-4, as `tests/data/drag_table.csv`: base km, rho0 kg/m^3, scale height km.
const TABLE: [(f64, f64, f64); 28] = [
    (0.0, 1.225, 7.249),
    (25.0, 3.899e-2, 6.349),
    (30.0, 1.774e-2, 6.682),
    (40.0, 3.972e-3, 7.554),
    (50.0, 1.057e-3, 8.382),
    (60.0, 3.206e-4, 7.714),
    (70.0, 8.77e-5, 6.549),
    (80.0, 1.905e-5, 5.799),
    (90.0, 3.396e-6, 5.382),
    (100.0, 5.297e-7, 5.877),
    (110.0, 9.661e-8, 7.263),
    (120.0, 2.438e-8, 9.473),
    (130.0, 8.484e-9, 12.636),
    (140.0, 3.845e-9, 16.149),
    (150.0, 2.07e-9, 22.523),
    (180.0, 5.464e-10, 29.74),
    (200.0, 2.789e-10, 37.105),
    (250.0, 7.248e-11, 45.546),
    (300.0, 2.418e-11, 53.628),
    (350.0, 9.518e-12, 53.298),
    (400.0, 3.725e-12, 58.515),
    (450.0, 1.585e-12, 60.828),
    (500.0, 6.967e-13, 63.822),
    (600.0, 1.454e-13, 71.835),
    (700.0, 3.614e-14, 88.667),
    (800.0, 1.17e-14, 124.64),
    (900.0, 5.245e-15, 181.05),
    (1000.0, 3.019e-15, 268.0),
];

/// A model of the Earth's atmospheric mass density.
pub trait Atmosphere: Send + Sync {
    /// Mass density, kg/m^3, at `itrf93` m from the Earth's centre in ITRF93 axes at `epoch`; NaN if unknown.
    fn density(&self, itrf93: &Vector3<f64>, epoch: Epoch) -> f64;

    /// Where the density jumps (ADR 0034): `Drag` ends a step on each. None by default.
    fn jumps(&self) -> Vec<Jump> {
        Vec::new()
    }
}

/// A place or time at which an atmosphere's density is discontinuous (ADR 0034).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Jump {
    /// A height above the WGS 84 ellipsoid, m.
    Height(f64),
    /// Longitude 180 deg.
    Antimeridian,
    /// Every UTC midnight.
    Midnight,
    /// Every three hours of the UTC day, midnight included.
    ThreeHourly,
}

/// The static exponential atmosphere of Vallado, *Fundamentals of Astrodynamics and Applications*, 4th ed.
/// (2013), Table 8-4: 28 bands with bases from 0 to 1000 km, rho = rho0 exp(-(h - h0) / H) with h the height
/// above the WGS 84 ellipsoid. The band is the last whose base is at or below h: the first continues below
/// 0 km and the last above 1000 km. The epoch is not used.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Exponential;

impl Atmosphere for Exponential {
    fn density(&self, itrf93: &Vector3<f64>, _: Epoch) -> f64 {
        let h = geodetic(itrf93).height / 1e3;
        let (h0, rho0, scale) = TABLE[TABLE.partition_point(|b| b.0 <= h).saturating_sub(1)];
        rho0 * (-(h - h0) / scale).exp()
    }
}

/// What a spacecraft presents to the atmosphere.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DragArea {
    /// Drag coefficient Cd, dimensionless, positive.
    pub coefficient: f64,
    /// Area facing the flow, m^2, positive.
    pub area: f64,
}

/// Drag of an atmosphere that turns with the Earth, without winds: `-1/2 rho Cd A / m |v_rel| v_rel`
/// with `v_rel = v - w x r`, for a segment centred on the Earth in J2000 axes. The rotation into ITRF93 and w are
/// those of [`Ephemeris::rotation`] at the time of the call, the mass is [`Segment::mass_at`]. Adds NaN when
/// the rotation or the density is not available. Its edges are the atmosphere's [`Atmosphere::jumps`], in order.
pub struct Drag {
    atmosphere: Arc<dyn Atmosphere>,
    ephemeris: Arc<Ephemeris>,
    edges: Vec<Box<dyn EventFunction>>,
}

impl Drag {
    /// Drag on a spacecraft presenting [`Segment::drag`] to `atmosphere`, with the Earth's orientation from `ephemeris`.
    #[must_use]
    pub fn new(atmosphere: Arc<dyn Atmosphere>, ephemeris: Arc<Ephemeris>) -> Self {
        let edges = (atmosphere.jumps().into_iter())
            .map(|jump| Box::new(Edge { ephemeris: ephemeris.clone(), jump }) as _)
            .collect();
        Self { atmosphere, ephemeris, edges }
    }
}

/// `t` s after the segment epoch; none for a non-finite `t`, which an adaptive step reaches after a NaN and on
/// which `Duration::from_seconds` panics.
fn epoch(s: &Segment, t: f64) -> Option<Epoch> {
    t.is_finite().then(|| s.epoch + Duration::from_seconds(t))
}

impl ForceModel for Drag {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        let itrf93 = FrameId::EARTH_ITRF93.orientation;
        let cd_area = s.drag.map_or(f64::NAN, |d| d.coefficient * d.area);
        let earth = epoch(s, t).and_then(|e| Some((e, self.ephemeris.rotation(itrf93, e).ok()?)));
        *a += earth.map_or(Vector3::repeat(f64::NAN), |(epoch, (rotation, w))| {
            let (r, v) = (y.fixed_rows::<3>(0), y.fixed_rows::<3>(3));
            let v_rel = v - w.cross(&r);
            let rho = self.atmosphere.density(&(rotation * r), epoch);
            v_rel * (-0.5 * rho * cd_area / s.mass_at(t) * v_rel.norm())
        });
    }

    fn edges(&self) -> &[Box<dyn EventFunction>] {
        &self.edges
    }

    /// [`difference`], but a position column whose stencil reaches across an edge (a value of another sign than
    /// the state's, or zero) is differenced one-sided from the state's side (ADR 0036 as amended).
    fn partials(&self, s: &Segment, t: f64, y: &Vector6<f64>, jac: &mut Matrix3x6<f64>) {
        let given = *jac;
        difference(self, s, t, y, true, jac);
        // `difference`'s step, m: dr moves a height or an ITRF93 y by at most |dr| and a time edge not at all.
        let h = f64::EPSILON.cbrt() * y.fixed_rows::<3>(0).norm().max(1.0);
        let (point, vel, mut ahead) = (|j, dx| y + Vector6::ith(j, dx), y.fixed_rows::<3>(3), *y);
        ahead.fixed_rows_mut::<3>(0).axpy(h / vel.norm(), &vel, 1.0);
        // On an edge (zero), where `carry` restarts a step on the far side (ADR 0034), the side is that h ahead along
        // the velocity, which a forward step integrates; no stencil uses the state, whose density may be either side's.
        // Across both sides (the antimeridian within h of a height, a column along an edge): central, none is clean.
        let near: Vec<_> = (self.edges.iter())
            .map(|g| (g, g.value(s, t, y)))
            .filter(|(_, v)| v.abs() <= h)
            .map(|(g, v)| (g, if v == 0.0 { g.value(s, t, &ahead) } else { v }))
            .collect();
        for j in 0..3 {
            let across = |dx| near.iter().any(|(g, v)| g.value(s, t, &point(j, dx)) * v <= 0.0);
            let (up, down) = (across(h), across(-h));
            let Some(d) = (up != down).then_some(if up { -h } else { h }) else { continue };
            let mut a = [Vector3::zeros(); 3];
            for (k, a) in [1.0, 2.0, 3.0].into_iter().zip(&mut a) {
                self.accelerate(s, t, &point(j, k * d / 3.0), a);
            }
            // Second order from d / 3, 2 d / 3 and d: weights (-5, 8, -3) / (2 d / 3), error 11 d^2 a''' / 54.
            let one_sided = (a[0] * -5.0 + a[1] * 8.0 - a[2] * 3.0) * 1.5 / d;
            jac.set_column(j, &(given.column(j) + one_sided));
        }
    }
}

/// |r| of `y` less the WGS 84 equatorial radius, m: at most the height, and without the Earth's orientation.
pub(crate) fn height_bound(y: &Vector6<f64>) -> f64 {
    y.fixed_rows::<3>(0).norm() - WGS84_RADIUS
}

/// One jump as an edge (ADR 0034): the geodetic height of the ITRF93 position minus the jump's, m, or, where
/// [`height_bound`] is over 1 m above the jump, that bound minus it, of the same sign; the ITRF93 y where x < 0, m,
/// else NaN; or +1 or -1 by the parity of the UTC day or of its three-hour slot. The state edges are NaN without the
/// rotation, but for the bound.
pub(crate) struct Edge {
    pub(crate) ephemeris: Arc<Ephemeris>,
    pub(crate) jump: Jump,
}

impl Edge {
    fn itrf93(&self, epoch: Epoch, y: &Vector6<f64>) -> Option<Vector3<f64>> {
        let (m, _) = self.ephemeris.rotation(FrameId::EARTH_ITRF93.orientation, epoch).ok()?;
        Some(m * y.fixed_rows::<3>(0))
    }

    /// The WGS 84 height, m, at `t` s; NaN without the rotation or for a non-finite `t`.
    pub(crate) fn height(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> f64 {
        let itrf93 = epoch(s, t).and_then(|epoch| self.itrf93(epoch, y));
        itrf93.map_or(f64::NAN, |r| geodetic(&r).height)
    }
}

impl EventFunction for Edge {
    #[expect(clippy::cast_possible_truncation, reason = "a slot is 0 to 8")]
    fn value(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> f64 {
        let Some(epoch) = epoch(s, t) else { return f64::NAN };
        let parity = |n: i64| if n % 2 == 0 { 1.0 } else { -1.0 };
        match self.jump {
            // Turning the Earth at every step of an orbit far above it is most of the edge's cost (ADR 0051).
            Jump::Height(h) if height_bound(y) > h + 1.0 => height_bound(y) - h,
            Jump::Height(h) => self.height(s, t, y) - h,
            Jump::Antimeridian => {
                self.itrf93(epoch, y).filter(|r| r.x < 0.0).map_or(f64::NAN, |r| r.y)
            }
            Jump::Midnight => parity(utc_day(epoch).0),
            // `SpaceWeather::drivers`' slot; eight a day keep its parity flipping at midnight too.
            Jump::ThreeHourly => parity(((utc_day(epoch).2 / 10800.0) as i64).min(7)),
        }
    }

    /// 60 s for a height or the antimeridian, whose misses ADR 0034 bounds; half the period for the others.
    fn max_check(&self) -> f64 {
        match self.jump {
            Jump::Height(_) | Jump::Antimeridian => 60.0,
            Jump::Midnight => 43200.0,
            Jump::ThreeHourly => 5400.0,
        }
    }
}

/// Constant solar and geomagnetic activity (ADR 0029).
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Activity {
    /// Observed F10.7 of the previous UTC day, sfu.
    pub f107: f64,
    /// Observed 81-day mean of F10.7 centred on the UTC day, sfu.
    pub f107_average: f64,
    /// Daily Ap, 0..=400.
    pub ap: f64,
}

/// Where [`Nrlmsise00`] takes its activity from.
#[derive(Clone, Debug)]
pub enum Weather {
    /// The same activity at every epoch, with the daily Ap (switch 9 = 1).
    Constant(Activity),
    /// [`SpaceWeather::drivers`] at the epoch, with the ap history (switch 9 = -1); NaN outside its span.
    Record(Arc<SpaceWeather>),
}

/// NRLMSISE-00 total mass density with anomalous oxygen (`gtd7d`), kg/m^3, every switch 1 but 9.
pub struct Nrlmsise00 {
    model: Model,
    weather: Weather,
}

impl Nrlmsise00 {
    /// The model driven by `weather`.
    #[must_use]
    pub fn new(weather: Weather) -> Self {
        Self { model: Model::new(), weather }
    }
}

impl Atmosphere for Nrlmsise00 {
    fn density(&self, itrf93: &Vector3<f64>, epoch: Epoch) -> f64 {
        let (f107, f107_average, magnetic) = match &self.weather {
            Weather::Constant(a) => (a.f107, a.f107_average, MagneticActivity::Daily { ap: a.ap }),
            Weather::Record(record) => {
                let Some(d) = record.drivers(epoch) else { return f64::NAN };
                (d.f107, d.f107_average, MagneticActivity::History { ap: d.ap })
            }
        };
        let (_, day, seconds) = utc_day(epoch);
        let g = geodetic(itrf93);
        let longitude_deg = g.longitude.to_degrees();
        let input = Input {
            day_of_year: day,
            seconds_of_day: seconds,
            altitude_km: g.height / 1e3,
            latitude_deg: g.latitude.to_degrees(),
            longitude_deg,
            local_solar_time_h: seconds / 3600.0 + longitude_deg / 15.0,
            f107_average,
            f107,
            magnetic,
        };
        self.model.gtd7d(&input).total_mass
    }

    /// The seven heights below which a species' mixed correction applies (`ALTL` and `alt < 300.0` in `model.rs`),
    /// the antimeridian, and midnight for constants or the three-hour slots of a record (ADR 0034).
    fn jumps(&self) -> Vec<Jump> {
        let time = match self.weather {
            Weather::Constant(_) => Jump::Midnight,
            Weather::Record(_) => Jump::ThreeHourly,
        };
        let heights = [160e3, 200e3, 240e3, 250e3, 300e3, 320e3, 450e3].map(Jump::Height);
        heights.into_iter().chain([Jump::Antimeridian, time]).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const SHELL: f64 = 6_698_137.0; // m: 320 km above the equator, in Vallado's 300 to 350 km band
    const JUMP: f64 = 2.8e-4; // NRLMSISE-00's step at 300 km (T-0189)
    /// [`Exponential`], 1 + `.0` times denser inside `SHELL`; as an edge, the radius minus `SHELL`, m.
    struct Step(f64);
    impl Atmosphere for Step {
        fn density(&self, itrf93: &Vector3<f64>, epoch: Epoch) -> f64 {
            let inside = if itrf93.norm() < SHELL { 1.0 + self.0 } else { 1.0 };
            Exponential.density(itrf93, epoch) * inside
        }
    }
    impl EventFunction for Step {
        fn value(&self, _: &Segment, _: f64, y: &Vector6<f64>) -> f64 {
            y.fixed_rows::<3>(0).norm() - SHELL
        }
    }

    /// da/dr by `partials` and `difference` of `Step(jump)` drag, `offset` m outside `SHELL` on J2000 x, up `climb` m/s.
    fn da_dr(jump: f64, offset: f64, climb: f64) -> [nalgebra::Matrix3<f64>; 2] {
        let var = |name| std::env::var(format!("APSIS_DATASET_{name}")).expect("run by the gate");
        let [spk, gm, pck, bpc] = ["DE440S", "GM_DE440", "PCK00011", "EARTH_BPC"].map(var);
        let kernels = Ephemeris::load(&[spk.as_ref(), bpc.as_ref()], gm.as_ref(), pck.as_ref());
        let (atmosphere, ephemeris) = (Arc::new(Step(jump)), Arc::new(kernels.expect("loads")));
        let f = Drag { atmosphere, ephemeris, edges: vec![Box::new(Step(jump))] };
        let (epoch, frame) = (Epoch::from_et_seconds(802_051_200.0), FrameId::EARTH_J2000);
        let drag = Some(DragArea { coefficient: 2.2, area: 10.0 });
        let s = Segment {
            epoch,
            frame,
            mass: 500.0,
            thrust: None,
            drag,
            radiation: None,
            inertia: None,
            flight: None,
        };
        let (y, mut jac) =
            (Vector6::new(SHELL + offset, 0.0, 0.0, climb, 7700.0, 0.0), [Matrix3x6::zeros(); 2]);
        f.partials(&s, 0.0, &y, &mut jac[0]);
        difference(&f, &s, 0.0, &y, true, &mut jac[1]);
        jac.map(|j| j.fixed_columns::<3>(0).into())
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
    fn position_partials_by_a_jump_are_the_derivative_of_the_states_side() {
        // (m outside, m/s up, density factor of the side differenced): 1 m in, 1 m out, on it going out, going in.
        for (offset, climb, side) in
            [(-1.0, 1.0, 1.0 + JUMP), (1.0, 1.0, 1.0), (0.0, 1.0, 1.0), (0.0, -1.0, 1.0 + JUMP)]
        {
            let (got, want) = (da_dr(JUMP, offset, climb)[0], da_dr(0.0, offset, climb)[1] * side);
            // The stencils' truncation, (11 / 54 + 1 / 6) (41 m / 53.6 km)^2 = 2.1e-7 of the largest entry, as
            // measured; a central stencil across the jump adds JUMP / (2 h) times the density, 0.18 of it.
            approx::assert_abs_diff_eq!(got, want, epsilon = 1e-6 * want.amax());
        }
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
    fn partials_far_from_every_jump_are_the_central_difference_bit_for_bit() {
        assert_eq!(da_dr(JUMP, 10e3, 1.0)[0], da_dr(JUMP, 10e3, 1.0)[1]);
    }
}

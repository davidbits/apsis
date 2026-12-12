//! Non-spherical gravity from fully normalised spherical harmonics (ADR 0025).
//!
//! Cunningham's V/W recursion (Montenbruck and Gill 2000, section 3.2.4, eqs. 3.29 to 3.33), fully normalised:
//! from V00 = R/r, one order column at a time, up the degrees. Each step reads 8 numbers premultiplied at
//! load, so a call allocates nothing; unlike the spherical form it is finite on the pole axis.

use crate::{
    ephemeris::Ephemeris,
    force::{ForceModel, Segment, difference},
};
use hifitime::Duration;
use nalgebra::{Matrix3, Matrix3x6, Vector3, Vector6};
use std::{io, io::BufRead, str::FromStr, sync::Arc};

/// A gravity field truncated to a degree and order, ready to evaluate.
#[derive(Clone, Debug, PartialEq)]
pub struct Harmonics {
    /// Gravitational parameter the coefficients are scaled by, m^3/s^2, from the file's header.
    pub gm: f64,
    /// Reference radius of the coefficients, m, from the file's header.
    pub radius: f64,
    degree: usize,
    order: usize,
    /// Per column k in 0..=order + 1, per p in k..=degree + 1: a, b of the recursion V(p, k) to V(p + 1, k), then
    /// the acceleration of degree p - 1 in GM/R^2 per (V, W) in z, (V, W) in x and (W, V) in y, at V(p, k), W(p, k).
    terms: Vec<[f64; 8]>,
}

/// Why a gravity field cannot be read.
#[derive(Debug, thiserror::Error)]
pub enum GravityError {
    /// The reader failed.
    #[error(transparent)]
    Io(#[from] io::Error),
    /// A header key is missing or unusable: the key.
    #[error("gravity field header: {0}")]
    Header(&'static str),
    /// A coefficient record is malformed or out of order: its line number, from 1.
    #[error("gravity field record at line {0}")]
    Record(usize),
    /// The truncation is not 2 <= degree <= max with order <= degree.
    #[error("degree {degree} and order {order} are outside 2..={max} with order <= degree")]
    Truncation {
        /// The degree asked for.
        degree: usize,
        /// The order asked for.
        order: usize,
        /// The file's largest degree.
        max: usize,
    },
}

impl Harmonics {
    /// Reads an ICGEM `.gfc` field with `norm fully_normalized`, up to `degree` and `order`, stopping at the
    /// first record above `degree`.
    pub fn read_gfc(gfc: impl BufRead, degree: usize, order: usize) -> Result<Self, GravityError> {
        let mut lines = gfc.lines().enumerate();
        let end = |l: &io::Result<String>| l.as_ref().is_ok_and(|l| l.starts_with("end_of_head"));
        let head: Vec<_> =
            lines.by_ref().map(|(_, l)| l).take_while(|l| !end(l)).collect::<Result<_, _>>()?;
        let max = value(&head, "max_degree")?;
        if value::<String>(&head, "norm")? != "fully_normalized" {
            return Err(GravityError::Header("norm"));
        }
        if !(2..=max).contains(&degree) || order > degree {
            return Err(GravityError::Truncation { degree, order, max });
        }
        let columns = (0..=order + 1).flat_map(|k| (k..=degree + 1).map(move |p| (p, k)));
        let terms = columns.map(|(p, k)| {
            let (p, k) = (p as f64, k as f64);
            let (lo, hi) = (p + 1.0 - k, p + 1.0 + k);
            let a = ((2.0 * p + 1.0) * (2.0 * p + 3.0) / (lo * hi)).sqrt();
            let b = ((2.0 * p + 3.0) * (p + k) * (p - k) / ((2.0 * p - 1.0) * hi * lo)).sqrt();
            [a, b, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        });
        let (gm, radius) = (value(&head, "earth_gravity_constant")?, value(&head, "radius")?);
        let mut field = Self { gm, radius, degree, order, terms: terms.collect() };
        // Records in strictly increasing (n, m); `None` sorts before the first.
        let mut last = None;
        for (i, line) in lines {
            let Some((n, m, c, s)) =
                record(&line?).filter(|&(n, m, ..)| m <= n && last < Some((n, m)))
            else {
                return Err(GravityError::Record(i + 1));
            };
            if n > degree {
                break;
            }
            last = Some((n, m));
            if n >= 2 && m <= order {
                field.add(n, m, c, s);
            }
        }
        Ok(field)
    }

    /// Adds C(n, m) and S(n, m) to the three terms they act through, at V(n + 1, k) for k = m and m +- 1.
    fn add(&mut self, n: usize, m: usize, c: f64, s: f64) {
        let (degree, p) = (self.degree, n + 1);
        let mut put = |k: usize, f: [f64; 6]| {
            // Column k starts after columns j < k of degree + 2 - j terms each.
            let term = &mut self.terms[k * (2 * degree + 5 - k) / 2 + p - k];
            term[2..].iter_mut().zip(f).for_each(|(t, f)| *t += f);
        };
        let (n, mf) = (n as f64, m as f64);
        let q = (2.0 * n + 1.0) / (2.0 * n + 3.0);
        let fz = (q * (n + mf + 1.0) * (n - mf + 1.0)).sqrt();
        put(m, [-fz * c, -fz * s, 0.0, 0.0, 0.0, 0.0]);
        // `twice` where one side has order 0: the normalisation's 2 - delta_0m.
        let half =
            |twice: bool, i: f64| 0.5 * (if twice { 2.0 } else { 1.0 } * q * i * (i + 1.0)).sqrt();
        let f1 = half(m == 0, n + mf + 1.0);
        put(m + 1, [0.0, 0.0, -f1 * c, -f1 * s, -f1 * c, f1 * s]);
        if m > 0 {
            let f2 = half(m == 1, n - mf + 1.0);
            put(m - 1, [0.0, 0.0, f2 * c, f2 * s, -f2 * c, f2 * s]);
        }
    }

    /// Acceleration of degrees 2 to `degree`, m/s^2, at the body-fixed position `r`, m: no central term.
    #[must_use]
    pub fn acceleration(&self, r: &Vector3<f64>) -> Vector3<f64> {
        let (big, r2) = (self.radius, r.norm_squared());
        let (rho, [x0, y0, z0]) = (big * big / r2, [r.x, r.y, r.z].map(|q| q * big / r2));
        let (mut vkk, mut wkk) = (big / r2.sqrt(), 0.0);
        let (mut acc, mut terms) = (Vector3::zeros(), self.terms.iter());
        for k in 0..=self.order + 1 {
            let (mut v, mut w, mut v1, mut w1) = (vkk, wkk, 0.0, 0.0);
            for e in terms.by_ref().take(self.degree + 2 - k) {
                acc += Vector3::new(e[4] * v + e[5] * w, e[6] * w + e[7] * v, e[2] * v + e[3] * w);
                (v, w, v1, w1) =
                    (e[0] * z0 * v - e[1] * rho * v1, e[0] * z0 * w - e[1] * rho * w1, v, w);
            }
            // Sectorial step to column j = k + 1; from k = 0 the normalisation's 2 - delta_0m doubles it.
            let j = (k + 1) as f64;
            let f = (if k == 0 { 3.0 } else { (2.0 * j + 1.0) / (2.0 * j) }).sqrt();
            (vkk, wkk) = (f * (x0 * vkk - y0 * wkk), f * (x0 * wkk + y0 * vkk));
        }
        acc * (self.gm / (big * big))
    }
}

/// The value after `key` in the header lines.
fn value<T: FromStr>(head: &[String], key: &'static str) -> Result<T, GravityError> {
    let mut lines = head.iter().map(|l| l.split_whitespace());
    let found = lines.find_map(|mut w| (w.next() == Some(key)).then(|| w.next()).flatten());
    found.and_then(|v| v.parse().ok()).ok_or(GravityError::Header(key))
}

/// n, m, C and S of a `gfc` record; numbers may have Fortran `d` exponents.
fn record(line: &str) -> Option<(usize, usize, f64, f64)> {
    let mut w = line.split_whitespace();
    w.next().filter(|&key| key == "gfc")?;
    let number = |s: &str| s.replace(['d', 'D'], "e").parse().ok();
    Some((w.next()?.parse().ok()?, w.next()?.parse().ok()?, number(w.next()?)?, number(w.next()?)?))
}

/// The non-spherical gravity of the frame's central body: R^T field(R r) with R from the ephemeris. Adds
/// NaN when the rotation fails or `t` is not finite.
pub struct GravityField {
    harmonics: Arc<Harmonics>,
    ephemeris: Arc<Ephemeris>,
    orientation: i32,
}

impl GravityField {
    /// The field `harmonics` fixed to the NAIF `orientation` axes (3000 for the Earth's ITRF93).
    #[must_use]
    pub fn new(harmonics: Arc<Harmonics>, ephemeris: Arc<Ephemeris>, orientation: i32) -> Self {
        Self { harmonics, ephemeris, orientation }
    }

    /// J2000 to Earth-fixed rotation at `s.epoch + t`; `None` if it fails or `t` is not finite, which an
    /// adaptive step reaches after a NaN and `Duration::from_seconds` panics on.
    fn rotation(&self, s: &Segment, t: f64) -> Option<Matrix3<f64>> {
        let epoch = t.is_finite().then(|| s.epoch + Duration::from_seconds(t))?;
        self.ephemeris.rotation(self.orientation, epoch).ok().map(|(r, _)| r)
    }
}

/// `Harmonics::acceleration` as a force on the Earth-fixed position, so `difference` can step it.
struct Fixed<'a>(&'a Harmonics);

impl ForceModel for Fixed<'_> {
    fn accelerate(&self, _: &Segment, _: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        *a += self.0.acceleration(&y.fixed_rows::<3>(0).into_owned());
    }
}

impl ForceModel for GravityField {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        *a += self.rotation(s, t).map_or(Vector3::repeat(f64::NAN), |r| {
            r.transpose() * self.harmonics.acceleration(&(r * y.fixed_rows::<3>(0)))
        });
    }

    fn partials(&self, s: &Segment, t: f64, y: &Vector6<f64>, jac: &mut Matrix3x6<f64>) {
        let Some(r) = self.rotation(s, t) else {
            jac.fixed_view_mut::<3, 3>(0, 0).add_scalar_mut(f64::NAN);
            return;
        };
        let mut j = Matrix3x6::zeros();
        let p = r * y.fixed_rows::<3>(0);
        let fixed = Vector6::new(p.x, p.y, p.z, 0.0, 0.0, 0.0);
        difference(&Fixed(&self.harmonics), s, t, &fixed, false, &mut j);
        let j = j.fixed_columns::<3>(0);
        let mut block = jac.fixed_view_mut::<3, 3>(0, 0);
        block += r.transpose() * j * r;
    }
}

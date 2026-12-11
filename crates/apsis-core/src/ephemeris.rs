//! Planetary ephemerides, gravitational parameters, body radii and Earth orientation through `anise`
//! (ADR 0008, 0018, 0023).

use crate::{frame::FrameId, state::CartesianState};
use anise::almanac::Almanac;
use anise::errors::AlmanacError;
use anise::math::cartesian::CartesianState as AniseState;
use anise::naif::{
    daf::NAIFSummaryRecord,
    kpl::{KPLValue, Parameter, parser::parse_file, tpc::TPCItem},
};
use anise::prelude::Frame;
use anise::structure::dataset::DataSetError;
use hifitime::Epoch;
use nalgebra::{Matrix3, Vector3};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

/// Planetary ephemerides and gravitational parameters from pinned kernels; share it as `Arc<Ephemeris>`.
pub struct Ephemeris {
    almanac: Almanac,
    /// NAIF id to gravitational parameter, m^3/s^2.
    gm: BTreeMap<i32, f64>,
    /// NAIF id to the three `RADII`, m.
    radii: BTreeMap<i32, Vector3<f64>>,
}

/// Why an ephemeris cannot be loaded or queried.
#[derive(Debug, thiserror::Error)]
pub enum EphemerisError {
    /// A kernel could not be loaded.
    #[error("kernel {path}")]
    Kernel {
        /// The kernel file.
        path: PathBuf,
        /// The loader's error.
        source: Box<AlmanacError>,
    },
    /// The GM kernel could not be parsed.
    #[error("GM kernel {path}")]
    GmKernel {
        /// The GM kernel file.
        path: PathBuf,
        /// The parser's error.
        source: Box<DataSetError>,
    },
    /// The planetary constants kernel could not be parsed.
    #[error("planetary constants kernel {path}")]
    PckKernel {
        /// The planetary constants kernel file.
        path: PathBuf,
        /// The parser's error.
        source: Box<DataSetError>,
    },
    /// The planetary constants kernel has no radii for this body.
    #[error("no radius for NAIF body {0}")]
    NoRadius(i32),
    /// The GM kernel has no value for this body.
    #[error("no GM for NAIF body {0}")]
    NoGm(i32),
    /// The body's radii differ and its fixed axes are not known (ADR 0033).
    #[error("no fixed axes for NAIF body {0}")]
    NoAxes(i32),
    /// The kernels do not cover the body, centre or epoch, or the axes need a kernel not loaded.
    #[error("ephemeris lookup")]
    Lookup(#[source] Box<AlmanacError>),
    /// An SPK segment `load` cannot use: not in J2000 (frame 1), or of a type anise does not evaluate.
    #[error("body {body} w.r.t. {centre}: SPK type {data_type} in frame {frame}")]
    Segment {
        /// NAIF id of the segment's body.
        body: i32,
        /// NAIF id of the segment's centre.
        centre: i32,
        /// NAIF id of the segment's frame.
        frame: i32,
        /// SPK data type of the segment.
        data_type: i32,
    },
}

/// A GM or radius the GM and constants kernels lack for a body (ADR 0032).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct Body {
    /// NAIF id.
    pub naif_id: i32,
    /// Gravitational parameter, m^3/s^2.
    pub gm: Option<f64>,
    /// Equatorial radius, m.
    pub radius: Option<f64>,
}

/// anise works in km and km/s.
const KM: f64 = 1e3;

fn anise_frame(frame: FrameId) -> Frame {
    Frame::new(frame.centre, frame.orientation)
}

impl Ephemeris {
    /// The same ephemeris with each body's given GM and radius added to those of the kernels.
    #[must_use]
    pub fn with_bodies(mut self, bodies: &[Body]) -> Self {
        for b in bodies {
            self.gm.extend(b.gm.map(|gm| (b.naif_id, gm)));
            self.radii.extend(b.radius.map(|radius| (b.naif_id, Vector3::repeat(radius))));
        }
        self
    }

    /// Loads the `kernels` (SPKs and binary PCKs such as the Earth orientation kernel, in any order), the
    /// text GM kernel `gm` (NAIF `gm_de440.tpc`) and the text planetary
    /// constants kernel `pck` (NAIF `pck00011.tpc`), of which only the radii are read.
    pub fn load(kernels: &[&Path], gm: &Path, pck: &Path) -> Result<Self, EphemerisError> {
        let almanac = kernels.iter().try_fold(Almanac::default(), |almanac, path| {
            almanac.load(&path.to_string_lossy()).map_err(|e| EphemerisError::Kernel {
                path: path.to_path_buf(),
                source: Box::new(e),
            })
        })?;
        // anise returns a segment in another frame as J2000, and fails at query on a type it lacks; types
        // 1, 2, 3, 8, 9, 12, 13 are the arms of `translate_to_parent` in anise 0.10.6.
        let unusable = almanac
            .spk_data
            .values()
            .flat_map(|spk| spk.iter_summary_blocks().flatten().flatten())
            .find(|s| {
                !s.is_empty()
                    && (s.frame_id != 1 || ![1, 2, 3, 8, 9, 12, 13].contains(&s.data_type_i))
            });
        if let Some(s) = unusable {
            return Err(EphemerisError::Segment {
                body: s.target_id,
                centre: s.center_id,
                frame: s.frame_id,
                data_type: s.data_type_i,
            });
        }
        let items = parse_file::<_, TPCItem>(gm, false).map_err(|e| EphemerisError::GmKernel {
            path: gm.to_path_buf(),
            source: Box::new(e),
        })?;
        let gm = items
            .into_iter()
            .filter_map(|(id, item)| match item.data.get(&Parameter::GravitationalParameter) {
                Some(KPLValue::Float(mu)) => Some((id, mu * 1e9)),
                _ => None,
            })
            .collect();
        let radii: BTreeMap<_, _> = parse_file::<_, TPCItem>(pck, false)
            .map_err(|e| EphemerisError::PckKernel {
                path: pck.to_path_buf(),
                source: Box::new(e),
            })?
            .into_iter()
            .filter_map(|(id, item)| match item.data.get(&Parameter::Radii) {
                Some(KPLValue::Matrix(km)) => {
                    Some((id, Vector3::from(<[f64; 3]>::try_from(&km[..]).ok()?) * KM))
                }
                _ => None,
            })
            .collect();
        // anise reads a binary kernel as an empty text one.
        if radii.is_empty() {
            let action = "no radii".into();
            let source = Box::new(DataSetError::Conversion { action });
            return Err(EphemerisError::PckKernel { path: pck.to_path_buf(), source });
        }
        Ok(Self { almanac, gm, radii })
    }

    /// Whether the kernels cover `body` over [`start`, `end`] with no gap, and its centres likewise.
    /// Conservative: it may refuse a usable set, never accept a broken one.
    #[must_use]
    pub fn covers(&self, body: i32, start: Epoch, end: Epoch) -> bool {
        self.covers_et(body, start.to_et_seconds(), end.to_et_seconds(), &[])
    }

    /// `chain` is the bodies above `body` in the recursion: a centre that repeats one is a cycle, not covered.
    fn covers_et(&self, body: i32, start: f64, end: f64, chain: &[i32]) -> bool {
        if body == 0 {
            return true;
        }
        if chain.contains(&body) {
            return false;
        }
        let chain = [chain, &[body]].concat();
        let mut segments: Vec<_> = self
            .almanac
            .spk_data
            .values()
            .flat_map(|spk| spk.iter_summary_blocks().flatten().flatten())
            .filter(|s| !s.is_empty() && s.target_id == body)
            .collect();
        segments.sort_by(|a, b| a.start_epoch_et_s.total_cmp(&b.start_epoch_et_s));
        let mut reach = start;
        for s in &segments {
            if s.start_epoch_et_s <= reach {
                reach = reach.max(s.end_epoch_et_s);
            }
        }
        reach >= end
            && segments
                .iter()
                .filter(|s| s.start_epoch_et_s <= end && s.end_epoch_et_s >= start)
                .all(|s| {
                    let (a, b) = (start.max(s.start_epoch_et_s), end.min(s.end_epoch_et_s));
                    self.covers_et(s.center_id, a, b, &chain)
                })
    }

    /// Gravitational parameter of NAIF `body`, m^3/s^2.
    pub fn gm(&self, body: i32) -> Result<f64, EphemerisError> {
        self.gm.get(&body).copied().ok_or(EphemerisError::NoGm(body))
    }

    /// Equatorial radius of NAIF `body`, m: the first value of its `RADII` in the planetary constants kernel.
    pub fn radius(&self, body: i32) -> Result<f64, EphemerisError> {
        Ok(self.radii(body)?.x)
    }

    /// The three `RADII` of NAIF `body`, m (ADR 0033); [`Ephemeris::radius`] is the first.
    pub fn radii(&self, body: i32) -> Result<Vector3<f64>, EphemerisError> {
        self.radii.get(&body).copied().ok_or(EphemerisError::NoRadius(body))
    }

    /// The rotation from J2000 to `orientation` axes at `epoch`, and the angular velocity of those axes
    /// relative to J2000, in J2000 axes, rad/s. `Lookup` outside the coverage of the kernel that defines
    /// the axes.
    pub fn rotation(
        &self,
        orientation: i32,
        epoch: Epoch,
    ) -> Result<(Matrix3<f64>, Vector3<f64>), EphemerisError> {
        let j2000 = FrameId::EARTH_J2000;
        let to = FrameId { orientation, ..j2000 };
        let dcm = self.almanac.rotate(anise_frame(j2000), anise_frame(to), epoch).map_err(|e| {
            EphemerisError::Lookup(Box::new(AlmanacError::Orientation {
                action: "rotation",
                source: Box::new(e),
            }))
        })?;
        // anise gives dR/dt R^T = -[R w]x, so R w; inertial axes carry no derivative.
        let w = dcm.angular_velocity_rad_s().unwrap_or_default();
        Ok((dcm.rot_mat, dcm.rot_mat.transpose() * w))
    }

    /// Geometric state of NAIF `body` relative to `frame.centre` in `frame.orientation` axes, m and m/s;
    /// in rotating axes the velocity is relative to those axes.
    pub fn state(
        &self,
        body: i32,
        frame: FrameId,
        epoch: Epoch,
    ) -> Result<CartesianState, EphemerisError> {
        // SPK segments are in J2000 axes; the observer's axes make anise rotate, or refuse.
        let target = Frame::new(body, FrameId::EARTH_J2000.orientation);
        let state = self
            .almanac
            .transform(target, anise_frame(frame), epoch, None)
            .map_err(|e| EphemerisError::Lookup(Box::new(e)))?;
        Ok(CartesianState {
            epoch,
            frame,
            position: state.radius_km * KM,
            velocity: state.velocity_km_s * KM,
        })
    }

    /// The same state expressed in the frame `to`: another centre, other axes or both; into rotating axes
    /// the velocity becomes relative to those axes (R v + (dR/dt) r).
    pub fn transform(
        &self,
        state: &CartesianState,
        to: FrameId,
    ) -> Result<CartesianState, EphemerisError> {
        let [r, v] = [state.position / KM, state.velocity / KM];
        let from =
            AniseState::new(r.x, r.y, r.z, v.x, v.y, v.z, state.epoch, anise_frame(state.frame));
        let out = self
            .almanac
            .transform_to(from, anise_frame(to), None)
            .map_err(|e| EphemerisError::Lookup(Box::new(e)))?;
        Ok(CartesianState {
            epoch: state.epoch,
            frame: to,
            position: out.radius_km * KM,
            velocity: out.velocity_km_s * KM,
        })
    }
}

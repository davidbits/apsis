//! The body at the frame's centre: its size, its axes and the sunlight on it, all from the engine's ephemeris. What
//! that does not hold is not made up, and [`Body::notes`] says so.

use std::path::{Path, PathBuf};
use std::sync::Arc;

use apsis_core::ephemeris::Ephemeris;
use apsis_core::frame::{FrameId, WGS84_INVERSE_FLATTENING, WGS84_RADIUS};
use apsis_io::dataset::{self, DatasetError};
use hifitime::Epoch;
use nalgebra::{Rotation3, UnitQuaternion, Vector3};

const EARTH: i32 = 399;
const SUN: i32 = 10;

/// A central body.
pub struct Body {
    /// Its name, or its NAIF id.
    pub name: String,
    /// Semi-axes along its fixed axes, m; `None` when not known.
    pub radii: Option<Vector3<f64>>,
    /// Its colour map, or why there is none.
    pub map: Result<PathBuf, String>,
    frame: FrameId,
    /// The scenario's ephemeris, then the pinned one: the first that answers is used.
    sources: Vec<Arc<Ephemeris>>,
}

/// A body's place, axes and light at one epoch, in a frame.
#[derive(Clone, Debug)]
pub struct Pose {
    /// Its centre, m.
    pub centre: Vector3<f64>,
    /// Body-fixed to frame; `None` when the engine has no axes for the body then.
    pub attitude: Option<UnitQuaternion<f64>>,
    /// Unit vector to the Sun in the frame; `None` when not known, and for the Sun.
    pub sun: Option<Vector3<f64>>,
}

/// The pinned kernels, so that a scenario without an `ephemeris` table shows its body as it is; without the Earth's
/// orientation if only that is missing.
fn pinned() -> Option<Ephemeris> {
    let kernels: Vec<_> =
        ["de440s", "earth_bpc"].into_iter().filter_map(|name| dataset::locate(name).ok()).collect();
    let kernels: Vec<&Path> = kernels.iter().map(PathBuf::as_path).collect();
    let [gm, pck] = ["gm_de440", "pck00011"].map(dataset::locate);
    Ephemeris::load(&kernels, &gm.ok()?, &pck.ok()?).ok()
}

impl Body {
    /// The body at the centre of `frame`, seen in its axes; `ephemeris` is the scenario's.
    #[must_use]
    pub fn new(frame: FrameId, ephemeris: Option<Arc<Ephemeris>>) -> Self {
        let sources: Vec<_> = ephemeris.into_iter().chain(pinned().map(Arc::new)).collect();
        let (name, map) = match frame.centre {
            EARTH => ("Earth".into(), Some("blue_marble")),
            301 => ("Moon".into(), Some("moon_color")),
            SUN => ("Sun".into(), None),
            id => (format!("NAIF body {id}"), None),
        };
        let polar = WGS84_RADIUS * (1.0 - 1.0 / WGS84_INVERSE_FLATTENING);
        let wgs84 = Vector3::new(WGS84_RADIUS, WGS84_RADIUS, polar);
        let radii = sources.iter().find_map(|e| e.radii(frame.centre).ok());
        let map = map.ok_or("no map of this body".to_owned()).and_then(|name| {
            dataset::locate(name).map_err(|error| match error {
                DatasetError::Missing { .. } => {
                    format!("dataset {name} is missing, run `cargo xtask fetch`")
                }
                DatasetError::Mismatch { .. } => {
                    format!("dataset {name} is damaged, run `cargo xtask fetch`")
                }
                other => format!("dataset {name}: {other}"),
            })
        });
        let radii = radii.or((frame.centre == EARTH).then_some(wgs84));
        Self { name, radii, map, frame, sources }
    }

    /// The body's axes and light at `at`.
    #[must_use]
    pub fn at(&self, at: Epoch) -> Pose {
        let attitude =
            self.fixed(at).map(|(fixed, _)| UnitQuaternion::from_rotation_matrix(&fixed));
        let sun = self.sources.iter().find_map(|e| e.state(SUN, self.frame, at).ok());
        let sun = sun.and_then(|s| s.position.try_normalize(0.0));
        Pose { centre: Vector3::zeros(), attitude, sun }
    }

    /// From the body's own axes to the frame's, and how those axes turn against the frame, rad/s in the frame's axes;
    /// `None` when the engine has no axes for the body then.
    #[must_use]
    pub fn fixed(&self, at: Epoch) -> Option<(Rotation3<f64>, Vector3<f64>)> {
        let from_j2000 = |orientation| {
            let found = self.sources.iter().find_map(|e| e.rotation(orientation, at).ok());
            found.map(|(matrix, rate)| (Rotation3::from_matrix_unchecked(matrix), rate))
        };
        // The engine has fixed axes for the Earth alone (ADR 0033).
        let own = (self.frame.centre == EARTH).then_some(FrameId::EARTH_ITRF93.orientation)?;
        let ((fixed, rate), (frame, slow)) =
            (from_j2000(own)?, from_j2000(self.frame.orientation)?);
        Some((frame * fixed.inverse(), frame * (rate - slow)))
    }

    /// Why there are no axes of its own.
    #[must_use]
    pub fn unfixed(&self) -> String {
        if self.frame.centre == EARTH {
            "the kernels at hand do not have the Earth's orientation over this run".to_owned()
        } else {
            format!("the engine publishes no orientation of {}", self.name)
        }
    }

    /// What the picture of the body is made of and what is missing in it at `pose`, for the status strip.
    #[must_use]
    pub fn notes(&self, pose: &Pose) -> String {
        if self.radii.is_none() {
            return format!("{}: size not known, not drawn", self.name);
        }
        let map = match &self.map {
            Ok(_) => "textured".to_owned(),
            Err(why) => format!("flat colour and 15\u{b0} graticule ({why})"),
        };
        let axes = pose
            .attitude
            .is_none()
            .then_some("orientation not computed, features are out of place");
        let sun = pose.sun.is_none().then_some("sunlight not computed, evenly lit");
        let parts: Vec<_> = [Some(map.as_str()), axes, sun].into_iter().flatten().collect();
        format!("{}: {}", self.name, parts.join("; "))
    }

    /// Whether the body hides `point` from `eye`, all m in the frame of `pose`.
    #[must_use]
    pub fn hides(&self, pose: &Pose, eye: &Vector3<f64>, point: &Vector3<f64>) -> bool {
        let Some(radii) = self.radii else { return false };
        // In units of its semi-axes along its own axes the body is a unit sphere, and lines stay lines.
        let turn = pose.attitude.unwrap_or_default();
        let [eye, point] = [eye, point]
            .map(|p| turn.inverse_transform_vector(&(p - pose.centre)).component_div(&radii));
        let ray = point - eye;
        crate::view::pick_sphere(&eye, &ray.normalize(), &Vector3::zeros(), 1.0)
            .is_some_and(|hit| hit < ray.norm())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A body with no ephemeris at all.
    fn bare(centre: i32) -> Body {
        let radii = Some(Vector3::new(2.0, 2.0, 1.0));
        let frame = FrameId { centre, orientation: 1 };
        Body { name: "B".into(), radii, map: Err("none".into()), frame, sources: vec![] }
    }

    #[test]
    fn a_body_hides_what_is_behind_its_ellipsoid_and_nothing_else() {
        let body = bare(EARTH);
        let pose = body.at(Epoch::from_et_seconds(0.0));
        let eye = Vector3::new(10.0, 0.0, 0.0);
        for (point, hidden) in [
            ([-3.0, 0.0, 0.0], true),
            ([3.0, 0.0, 0.0], false),
            ([-3.0, 0.0, 1.6], false), // Over the pole, though within the equatorial radius.
            ([-3.0, 1.6, 0.0], true),
        ] {
            assert_eq!(body.hides(&pose, &eye, &point.into()), hidden, "{point:?}");
        }
        let tipped =
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::FRAC_PI_2);
        let mut pose = Pose { centre: Vector3::zeros(), attitude: Some(tipped), sun: None };
        let over = Vector3::new(-3.0, 0.0, 1.6);
        assert!(body.hides(&pose, &eye, &over));
        pose.centre.y = 5.0;
        assert!(!body.hides(&pose, &eye, &over));
    }

    #[test]
    fn what_is_not_known_is_said() {
        let mut body = bare(EARTH);
        let notes = body.notes(&body.at(Epoch::from_et_seconds(0.0)));
        assert_eq!(
            notes,
            "B: flat colour and 15\u{b0} graticule (none); orientation not computed, features are out of place; sunlight not computed, evenly lit"
        );
        body.radii = None;
        assert_eq!(
            body.notes(&body.at(Epoch::from_et_seconds(0.0))),
            "B: size not known, not drawn"
        );
    }

    #[test]
    #[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
    fn at_noon_utc_of_the_june_solstice_the_sun_is_over_greenwich_and_the_tropic() {
        let body = Body::new(FrameId::EARTH_J2000, None);
        let at = apsis_core::time::parse_utc("2025-06-21T12:00:00Z").expect("valid");
        let Pose { attitude: Some(attitude), sun: Some(sun), .. } = body.at(at) else {
            panic!("the kernels cover 2025")
        };
        let sun = attitude.inverse_transform_vector(&sun);
        // The equation of time is -1.9 min on that day (USNO), half a degree; the obliquity is 23.44 degrees.
        assert!((sun.y.atan2(sun.x).to_degrees() - 0.46).abs() < 0.1);
        assert!((sun.z.asin().to_degrees() - 23.44).abs() < 0.01);
    }
}

//! The camera a user orbits and zooms about its focus (ADR 0059 item 3).

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

use nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

use crate::view::Eye;

/// Vertical field of view, rad.
pub const FOV: f64 = FRAC_PI_4;
/// The least distance to a spacecraft and the greatest to any focus, m.
const REACH: (f64, f64) = (1.0, 1e13);
/// The eye stays this much of the radius from the central body's centre, over every terrain.
const CLEARANCE: f64 = 1.002;

/// What the camera looks at and moves with.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Focus {
    /// The central body.
    Body,
    /// A spacecraft, by id.
    Craft(usize),
}

/// A camera about its focus; angles in the frame's axes, z up.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Camera {
    /// What is at the middle of the view.
    pub focus: Focus,
    /// From the focus to the eye, m.
    pub distance: f64,
    /// Of the eye about z from x, rad.
    pub yaw: f64,
    /// Of the eye above the xy plane, rad.
    pub pitch: f64,
}

impl Camera {
    /// A camera `distance` m from `focus`, its eye towards `direction`, of any length.
    #[must_use]
    pub fn towards(focus: Focus, direction: &Vector3<f64>, distance: f64) -> Self {
        let mut camera = Self { focus, distance, yaw: direction.y.atan2(direction.x), pitch: 0.0 };
        camera.orbit(0.0, direction.z.atan2(direction.xy().norm()));
        camera
    }

    /// Turns the eye about the focus, rad, short of the poles.
    pub fn orbit(&mut self, yaw: f64, pitch: f64) {
        const LIMIT: f64 = FRAC_PI_2 - 1e-3;
        self.yaw = (self.yaw + yaw) % std::f64::consts::TAU;
        self.pitch = (self.pitch + pitch).clamp(-LIMIT, LIMIT);
    }

    /// Multiplies the distance by `factor`; `radius`, m, is the central body's greatest.
    pub fn zoom(&mut self, factor: f64, radius: f64) {
        let least = if self.focus == Focus::Body { radius * CLEARANCE } else { REACH.0 };
        self.distance = (self.distance * factor).clamp(least.max(REACH.0), REACH.1);
    }

    /// The unit vector from the focus to the eye.
    #[must_use]
    pub fn direction(&self) -> Vector3<f64> {
        let (sin, cos) = self.pitch.sin_cos();
        Vector3::new(cos * self.yaw.cos(), cos * self.yaw.sin(), sin)
    }

    /// The eye on a focus at `focus`, m in the frame, over a viewport of `size` pixels. It is kept outside a central
    /// body of `radius` m at `centre`.
    #[must_use]
    pub fn eye(
        &self,
        focus: &Vector3<f64>,
        (centre, radius): (&Vector3<f64>, f64),
        size: [f64; 2],
    ) -> Eye {
        let direction = self.direction();
        let mut position = focus + direction * self.distance;
        let over = position - centre;
        if over.norm() < radius * CLEARANCE {
            let up = over.try_normalize(0.0).unwrap_or(direction);
            position = centre + up * radius * CLEARANCE;
        }
        // Looking straight along z, which the clearance can bring about, any right is as good.
        let back = (position - focus).try_normalize(0.0).unwrap_or(direction);
        let right = Vector3::z().cross(&back).try_normalize(1e-9).unwrap_or(Vector3::x());
        let axes = Matrix3::from_columns(&[right, back.cross(&right), back]);
        let orientation =
            UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(axes));
        // The smaller side sees `FOV`.
        let tall = (size[1] / size[0]).max(1.0);
        let fov_y = 2.0 * ((FOV / 2.0).tan() * tall).atan();
        Eye { position, orientation, fov_y, size }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    const SIZE: [f64; 2] = [800.0, 600.0];

    #[test]
    fn what_fits_the_smaller_side_is_whole_in_a_wide_and_in_a_tall_viewport() {
        let camera = Camera::towards(Focus::Body, &Vector3::x(), 1e7);
        let reach = 1e7 * (FOV / 2.0).tan() * 0.99;
        for size in [[1000.0, 400.0], [400.0, 1000.0]] {
            let eye = camera.eye(&Vector3::zeros(), (&Vector3::zeros(), 1e6), size);
            for point in [Vector3::y(), -Vector3::y(), Vector3::z(), -Vector3::z()] {
                let pixel = eye.project(&(point * reach)).expect("in front");
                assert!((0..2).all(|i| (0.0..size[i]).contains(&pixel[i])), "{size:?}: {pixel:?}");
            }
        }
    }

    fn camera(focus: Focus) -> Camera {
        Camera::towards(focus, &Vector3::new(1.0, 1.0, 1.0), 1e7)
    }

    #[test]
    fn the_focus_is_in_the_middle_with_z_up_at_the_asked_distance() {
        let focus = Vector3::new(4e7, -1e6, 2e6);
        let eye = camera(Focus::Craft(0)).eye(&focus, (&Vector3::zeros(), 6e6), SIZE);
        assert_relative_eq!((eye.position - focus).norm(), 1e7, max_relative = 1e-12);
        let middle = eye.project(&focus).expect("in front");
        assert_relative_eq!(middle[..], [400.0, 300.0][..], epsilon = 1e-6);
        let above = eye.project(&(focus + Vector3::z() * 1e5)).expect("in front");
        assert!((above[0] - 400.0).abs() < 1e-6 && above[1] < 300.0);
    }

    #[test]
    fn zoom_stops_over_the_ground_and_at_a_metre_from_a_craft() {
        for (focus, least) in [(Focus::Body, 6e6 * CLEARANCE), (Focus::Craft(0), 1.0)] {
            let mut camera = camera(focus);
            camera.zoom(0.5, 6e6);
            assert_eq!(camera.distance, least.max(5e6));
            camera.zoom(0.0, 6e6);
            assert_eq!(camera.distance, least);
            camera.zoom(1e30, 6e6);
            assert_eq!(camera.distance, 1e13);
        }
    }

    #[test]
    fn orbiting_stops_short_of_the_poles() {
        let mut camera = camera(Focus::Body);
        camera.orbit(0.5, 9.0);
        assert!(camera.pitch < FRAC_PI_2 && camera.pitch > 1.5);
        assert_relative_eq!(camera.yaw, FRAC_PI_4 + 0.5, max_relative = 1e-12);
    }

    #[test]
    fn a_craft_seen_through_its_planet_is_seen_from_over_the_ground_instead() {
        let craft = Vector3::new(7e6, 0.0, 0.0);
        let eye = Camera::towards(Focus::Craft(0), &-Vector3::x(), 5e6).eye(
            &craft,
            (&Vector3::zeros(), 6e6),
            SIZE,
        );
        assert_relative_eq!(eye.position.norm(), 6e6 * CLEARANCE, max_relative = 1e-12);
        let middle = eye.project(&craft).expect("in front");
        assert_relative_eq!(middle[..], [400.0, 300.0][..], epsilon = 1e-6);
    }
}

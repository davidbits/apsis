//! The geometry between the engine's `f64` metres and a renderer's `f32` (ADR 0058 item 2).
//!
//! Positions are metres about the run's frame centre; a renderer is given `position - eye`, taken in `f64`. View
//! coordinates have x right, y up, the eye looking down -z; pixels have their origin at the top left, y down.

#![expect(clippy::must_use_candidate, reason = "pure geometry")]

use nalgebra::{Matrix4, UnitQuaternion, Vector3};

/// Narrows `position - eye`, m, for the renderer: the crate's only `f64` to `f32` conversion of a position.
#[expect(clippy::cast_possible_truncation, reason = "the renderer takes f32")]
pub fn to_render(relative: &Vector3<f64>) -> [f32; 3] {
    relative.map(|x| x as f32).into()
}

/// A viewport's perspective camera.
pub struct Eye {
    /// Metres about the frame centre.
    pub position: Vector3<f64>,
    /// Rotation from view to frame coordinates.
    pub orientation: UnitQuaternion<f64>,
    /// Vertical field of view, radians.
    pub fov_y: f64,
    /// Viewport width and height, pixels.
    pub size: [f64; 2],
}

impl Eye {
    /// Focal length, pixels.
    pub fn focal(&self) -> f64 {
        self.size[1] / 2.0 / (self.fov_y / 2.0).tan()
    }

    /// Pixel of the point `p`, m about the frame centre; `None` unless it is in front of the eye.
    pub fn project(&self, p: &Vector3<f64>) -> Option<[f64; 2]> {
        let v = self.orientation.inverse_transform_vector(&(p - self.position));
        let scale = self.focal() / -v.z;
        (v.z < 0.0).then(|| [self.size[0] / 2.0 + scale * v.x, self.size[1] / 2.0 - scale * v.y])
    }

    /// Whether nothing of the ball about `centre`, m about the frame centre, is in sight; near a corner of the view it
    /// may say no too often.
    pub fn misses(&self, centre: &Vector3<f64>, radius: f64) -> bool {
        let v = self.orientation.inverse_transform_vector(&(centre - self.position));
        // Off a side of the view, which leans outwards by `t` for each metre ahead.
        let off = |across: f64, size: f64| {
            let t = size / 2.0 / self.focal();
            across.abs() + v.z * t > radius * t.hypot(1.0)
        };
        v.z > radius || off(v.x, self.size[0]) || off(v.y, self.size[1])
    }

    /// Column-major matrix from metres about the eye, in the frame's axes, to clip coordinates (see [`clip`]).
    pub fn matrix(&self) -> [[f32; 4]; 4] {
        let turn = self.orientation.inverse().cast::<f32>().to_homogeneous();
        (Matrix4::from(clip(self.fov_y, self.size[0] / self.size[1])) * turn).into()
    }

    /// Unit direction, in the frame, from the eye through `pixel`.
    pub fn ray(&self, pixel: [f64; 2]) -> Vector3<f64> {
        let [w, h] = self.size;
        let view = Vector3::new(pixel[0] - w / 2.0, h / 2.0 - pixel[1], -self.focal());
        self.orientation * view.normalize()
    }
}

/// Column-major projection from view coordinates, with reversed infinite depth: 1 at the near plane, 0.1 m, and 0 at
/// infinity. `fov_y` is in radians and `aspect` is width over height.
#[expect(clippy::cast_possible_truncation, reason = "the renderer takes f32")]
pub fn clip(fov_y: f64, aspect: f64) -> [[f32; 4]; 4] {
    let y = 1.0 / (fov_y / 2.0).tan();
    [
        [(y / aspect) as f32, 0.0, 0.0, 0.0],
        [0.0, y as f32, 0.0, 0.0],
        [0.0, 0.0, 0.0, -1.0],
        [0.0, 0.0, 0.1, 0.0],
    ]
}

/// Distance, m, along the unit `ray` from `eye` to the first hit on a sphere, from inside it the way out.
pub fn pick_sphere(
    eye: &Vector3<f64>,
    ray: &Vector3<f64>,
    centre: &Vector3<f64>,
    radius: f64,
) -> Option<f64> {
    let to_centre = centre - eye;
    let along = to_centre.dot(ray);
    // Not |to_centre|^2 - along^2, which cancels far away. A miss is NaN, which passes no comparison.
    let half = (radius * radius - (to_centre - ray * along).norm_squared()).sqrt();
    [along - half, along + half].into_iter().find(|t| *t >= 0.0)
}

/// Whether the point `p` is drawn within `within` pixels of `pixel`.
pub fn pick_point(eye: &Eye, p: &Vector3<f64>, pixel: [f64; 2], within: f64) -> bool {
    eye.project(p).is_some_and(|q| (q[0] - pixel[0]).hypot(q[1] - pixel[1]) <= within)
}

/// The point `p` of an object enlarged `factor` times about its `centre`; exactly `p` at true scale, 1.
pub fn scaled(centre: &Vector3<f64>, p: &Vector3<f64>, factor: f64) -> Vector3<f64> {
    p + (p - centre) * (factor - 1.0)
}

/// Whether a trajectory piece of `length` m, over 1000 times its `anchor`'s distance to the eye, is rebuilt.
pub fn rebuild(anchor: &Vector3<f64>, length: f64, eye: &Vector3<f64>) -> bool {
    length > 1000.0 * (anchor - eye).norm()
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_4, PI};

    use approx::assert_relative_eq;
    use nalgebra::Vector4;

    use super::*;

    const AU: f64 = 1.495_978_707e11;
    const LEO: f64 = 6_778_137.0; // Radius of a 400 km orbit about the Earth, m.
    const SIZE: [f64; 2] = [1920.0, 1080.0];

    fn eye() -> Eye {
        Eye {
            position: Vector3::new(7.0e6, -2.0e6, 1.0e6),
            orientation: UnitQuaternion::from_euler_angles(0.3, -1.1, 2.0),
            fov_y: FRAC_PI_4,
            size: SIZE,
        }
    }

    /// The `f32` renderer path against `f64`: 2000 seeded views from 10 m and 1 au, the craft `craft` m out.
    #[expect(clippy::cast_possible_truncation, reason = "the renderer path is f32")]
    fn assert_drawn_within_a_hundredth_of_a_pixel(craft: f64) {
        let mut state = 0x5eed_u64;
        // Knuth's MMIX multiplier with increment 1, uniform in [-1, 1).
        let mut random = move || {
            state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            (state >> 11) as f64 / (1_u64 << 52) as f64 - 1.0
        };
        let mut vector = move || Vector3::from_fn(|_, _| random());
        let half = (FRAC_PI_4 / 2.0).tan();
        let aspect = SIZE[0] / SIZE[1];
        for range in [10.0, AU] {
            for _ in 0..2000 {
                let point = vector().normalize() * craft + vector() * 5.0;
                let orientation = UnitQuaternion::from_scaled_axis(vector() * PI);
                let screen = vector();
                let seen = Vector3::new(screen.x * half * aspect, screen.y * half, -1.0);
                let position = point - orientation * seen.normalize() * range;
                let eye = Eye { position, orientation, ..eye() };
                let [x, y, z] = to_render(&(point - position));
                let h = Matrix4::from(eye.matrix()) * Vector4::new(x, y, z, 1.0);
                let px = f32::midpoint(h.x / h.w, 1.0) * SIZE[0] as f32;
                let py = (1.0 - h.y / h.w) / 2.0 * SIZE[1] as f32;
                let [qx, qy] = eye.project(&point).expect("in front of the eye");
                let error = (f64::from(px) - qx).hypot(f64::from(py) - qy);
                assert!(error < 0.01, "craft {craft} range {range}: {error} px");
            }
        }
    }

    #[test]
    fn narrowing_is_exact_to_f32_rounding() {
        let relative = Vector3::new(6_778_137.123_456, -0.1, 1.495e11);
        let half_ulp = f64::from(f32::EPSILON) / 2.0;
        for (narrow, wide) in to_render(&relative).into_iter().zip(relative.iter()) {
            assert_relative_eq!(f64::from(narrow), *wide, max_relative = half_ulp);
        }
    }

    #[test]
    fn a_craft_in_low_orbit_is_drawn_within_a_hundredth_of_a_pixel() {
        assert_drawn_within_a_hundredth_of_a_pixel(LEO);
        assert_drawn_within_a_hundredth_of_a_pixel(AU + LEO);
    }

    #[test]
    fn a_craft_30_au_out_is_drawn_within_a_hundredth_of_a_pixel() {
        assert_drawn_within_a_hundredth_of_a_pixel(30.0 * AU);
    }

    #[test]
    fn ray_inverts_project() {
        let eye = eye();
        for pixel in [[0.0, 0.0], [960.0, 540.0], [1700.0, 90.0]] {
            let ray = eye.ray(pixel);
            assert_relative_eq!(ray.norm(), 1.0, max_relative = 1e-15);
            let back = eye.project(&(eye.position + ray * 1.0e4)).expect("in front of the eye");
            // The point is stored about a centre 7e6 m away: 1e-9 m of rounding seen from 1e4 m.
            assert_relative_eq!(back[..], pixel[..], epsilon = 1e-8);
        }
    }

    #[test]
    fn a_ball_is_missed_only_when_all_of_it_is_off_the_view() {
        let eye = eye();
        let ball = |pixel, along: f64| eye.position + eye.ray(pixel) * along;
        // At the right edge's middle, and 100 px beyond it: there 1000 m off are 76.7 px for each 100 m.
        for (pixel, along, radius, missed) in [
            ([960.0, 540.0], 1000.0, 0.0, false),
            ([1919.0, 540.0], 1000.0, 0.0, false),
            ([1921.0, 540.0], 1000.0, 0.0, true),
            ([2020.0, 540.0], 1000.0, 100.0, false),
            ([2020.0, 540.0], 1000.0, 20.0, true),
            ([960.0, -100.0], 1000.0, 20.0, true),
            ([960.0, 540.0], -10.0, 9.0, true),
            ([960.0, 540.0], -10.0, 11.0, false),
        ] {
            assert_eq!(eye.misses(&ball(pixel, along), radius), missed, "{pixel:?} {radius}");
        }
    }

    #[test]
    fn a_point_not_in_front_of_the_eye_has_no_pixel() {
        let eye = eye();
        assert_eq!(eye.project(&(eye.position - eye.ray([100.0, 200.0]) * 10.0)), None);
        assert_eq!(eye.project(&eye.position), None);
    }

    #[expect(clippy::cast_possible_truncation, reason = "the renderer path is f32")]
    #[test]
    fn depth_is_one_at_the_near_plane_and_tends_to_zero() {
        let projection = Matrix4::from(clip(FRAC_PI_4, 1.5));
        for (distance, depth) in [(0.1, 1.0), (0.2, 0.5), (1.0e12, 0.0)] {
            let h = projection * Vector4::new(0.0, 0.0, -distance as f32, 1.0);
            assert_relative_eq!(h.z / h.w, depth, epsilon = 1e-6);
        }
    }

    #[test]
    fn pick_sphere_hits_grazes_and_misses() {
        let from = Vector3::new(1.0, 2.0, 3.0);
        let ray = Vector3::x();
        for (x, y, hit) in [
            (10.0, 0.0, Some(7.0)),
            (10.0, 3.0, Some(10.0)),
            (10.0, 3.001, None),
            (-10.0, 0.0, None),
            (1.0, 0.0, Some(4.0)),
        ] {
            assert_eq!(pick_sphere(&from, &ray, &(from + Vector3::new(x, y, 0.0)), 3.0), hit);
        }
    }

    #[test]
    fn pick_point_reaches_the_pixel_distance() {
        let eye = eye();
        let point = eye.position + eye.ray([500.0, 400.0]) * 100.0;
        assert!(pick_point(&eye, &point, [503.0, 404.0], 5.001)); // 3, 4, 5 pixels from its own
        assert!(!pick_point(&eye, &point, [503.0, 404.0], 4.999));
    }

    #[test]
    fn scale_is_true_at_one_and_the_piece_rule_flips_at_1000() {
        let centre = Vector3::new(AU, 0.0, 0.0);
        let point = centre + Vector3::new(0.1, 2.0, -3.0);
        assert_eq!(scaled(&centre, &point, 1.0), point);
        let grown = scaled(&centre, &point, 10.0) - centre;
        assert_relative_eq!(grown, (point - centre) * 10.0, max_relative = 1e-12);
        let anchor = centre + Vector3::new(0.0, 2.0, 0.0);
        assert!(!rebuild(&anchor, 2000.0, &centre));
        assert!(rebuild(&anchor, 2000.001, &centre));
    }
}

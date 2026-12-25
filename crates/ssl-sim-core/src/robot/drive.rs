//! Drive model: firmware rate limiter, wheel kinematics, and the wheel force
//! model (`DriveModel::Wheels`) or direct integration (`DriveModel::Ideal`).
//!
//! OWNER: math agent.
//!
//! Wheel i has mounting angle `phi_i` (CCW from robot +x to its radial
//! direction) and drives along the tangent `(-sin phi_i, cos phi_i)`. With
//! mount radius `R`, wheel surface speed for a local twist `(vx, vy, omega)` is
//! `u_i = -vx sin(phi_i) + vy cos(phi_i) + R omega`. Forward kinematics is the
//! least-squares inverse (normal equations).
//!
//! The limiter works on a world-frame velocity, the wheels on the robot-frame
//! twist it rotates to. Velocity control is one first-order lag per body axis,
//! as a robot with wheel integrators or a gyro loop behaves, not a per-wheel
//! gain: with unevenly spaced wheels that would couple sideways into yaw.

use crate::params::{DriveModel, RobotLimits, RobotSpecs};
use crate::robot::{LocalTwist, Robot, Setpoint};
use crate::types::{rotate, wrap_angle, Vec2};
use crate::GRAVITY;

/// Lateral (roller-axis) slip speed [m/s] over which the roller friction
/// saturates; regularises the Coulomb `sign()` so the robot does not chatter at rest.
const LATERAL_REG_SPEED: f64 = 0.05;
/// ER-Force `by_force` robot gain (`1/6` per 5 ms substep) as a continuous stiffness [1/s^2].
const FORCE_MOVER_GAIN: f64 = (1.0 / 6.0) / 0.005;
/// Acceleration cap of the `by_force` mover [m/s^2].
const FORCE_MOVER_MAX_ACCEL: f64 = 20.0;

/// Acceleration limit [m/s^2] for a velocity change along `dv` at velocity
/// `vel`: the speed-up limit unless `dv` opposes `vel`, the brake limit when it
/// opposes it head-on, and in between the half ellipse joining the two. A jump
/// at 90 degrees instead would let a robot on a circle, whose acceleration is
/// always at 90 degrees, flicker between both limits.
fn linear_limit(dv: Vec2, vel: Vec2, lim: &RobotLimits) -> f64 {
    let speedup = lim.acc_speedup_absolute_max.max(1e-9);
    let brake = lim.acc_brake_absolute_max.max(1e-9);
    // Cosine of the angle between `dv` and straight braking.
    let cos = -dv.normalize_or_zero().dot(vel.normalize_or_zero());
    if cos <= 0.0 {
        return speedup;
    }
    let sin = (1.0 - cos * cos).max(0.0).sqrt();
    (cos / brake).hypot(sin / speedup).recip()
}

/// Rate-limit `setpoint` toward the commanded local twist `target` over `dt`,
/// then clamp to the velocity limits. The linear part is limited in the world
/// frame (`orientation` rotates the target), so the limits bound the true
/// acceleration whether or not the robot turns. A change that opposes the
/// current setpoint uses the brake limit, any other the speed-up limit (see
/// `linear_limit` for oblique changes). `target == None`
/// means motors off: decay toward zero with the coast decelerations.
pub fn limit_setpoint(
    setpoint: Setpoint,
    target: Option<LocalTwist>,
    orientation: f64,
    specs: &RobotSpecs,
    dt: f64,
) -> Setpoint {
    let lim = &specs.limits;
    let (dv, domega, acc, acc_angular) = match target {
        Some(t) => {
            let dv = rotate(Vec2::new(t.vx, t.vy), orientation) - setpoint.vel;
            let domega = t.omega - setpoint.omega;
            let acc = linear_limit(dv, setpoint.vel, lim);
            let acc_angular = if domega * setpoint.omega < 0.0 {
                lim.acc_brake_angular_max
            } else {
                lim.acc_speedup_angular_max
            };
            (dv, domega, acc, acc_angular)
        }
        None => (
            -setpoint.vel,
            -setpoint.omega,
            specs.drive.coast_decel,
            specs.drive.coast_angular_decel,
        ),
    };
    let max_domega = acc_angular.max(0.0) * dt;
    let vel = setpoint.vel + dv.clamp_length_max(acc.max(0.0) * dt);
    let omega = setpoint.omega + domega.clamp(-max_domega, max_domega);
    Setpoint {
        vel: vel.clamp_length_max(lim.vel_absolute_max),
        omega: omega.clamp(-lim.vel_angular_max, lim.vel_angular_max),
    }
}

/// Wheel surface speeds [m/s] for a local twist (protocol wheel order).
pub fn inverse_kinematics(twist: LocalTwist, specs: &RobotSpecs) -> [f64; 4] {
    let r = specs.drive.wheel_mount_radius;
    let mut out = [0.0; 4];
    for (u, phi) in out.iter_mut().zip(specs.wheel_angles.as_array()) {
        let (s, c) = phi.sin_cos();
        *u = -twist.vx * s + twist.vy * c + r * twist.omega;
    }
    out
}

/// Least-squares local twist for wheel surface speeds (protocol wheel order).
pub fn forward_kinematics(wheels: [f64; 4], specs: &RobotSpecs) -> LocalTwist {
    // Normal equations A^T A x = A^T u.
    let rows = wheel_rows(specs);
    let mut atu = [0.0f64; 3];
    for (a, u) in rows.iter().zip(wheels) {
        for i in 0..3 {
            atu[i] += a[i] * u;
        }
    }
    let x = solve3(gram(&rows), atu).unwrap_or([0.0; 3]);
    LocalTwist {
        vx: x[0],
        vy: x[1],
        omega: x[2],
    }
}

/// Rows `(-sin phi, cos phi, R)` of the wheel matrix `A`: `A twist` is the
/// wheel surface speeds, `A^T forces` the body wrench.
fn wheel_rows(specs: &RobotSpecs) -> [[f64; 3]; 4] {
    specs.wheel_angles.as_array().map(|phi| {
        let (s, c) = phi.sin_cos();
        [-s, c, specs.drive.wheel_mount_radius]
    })
}

/// `A^T A`.
fn gram(rows: &[[f64; 3]; 4]) -> [[f64; 3]; 3] {
    let mut out = [[0.0f64; 3]; 3];
    for a in rows {
        for i in 0..3 {
            for j in 0..3 {
                out[i][j] += a[i] * a[j];
            }
        }
    }
    out
}

/// True if the wheels can produce and measure motion in all three axes, i.e.
/// `A^T A` is invertible. Otherwise the robot could not move at all.
pub fn wheels_span_all_axes(specs: &RobotSpecs) -> bool {
    solve3(gram(&wheel_rows(specs)), [1.0; 3]).is_some_and(|x| x.iter().all(|v| v.is_finite()))
}

/// Solve a 3x3 linear system by Gaussian elimination with partial pivoting.
fn solve3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for col in 0..3 {
        let mut piv = col;
        for row in (col + 1)..3 {
            if a[row][col].abs() > a[piv][col].abs() {
                piv = row;
            }
        }
        if a[piv][col].abs() < 1e-12 {
            return None;
        }
        a.swap(col, piv);
        b.swap(col, piv);
        for row in (col + 1)..3 {
            let f = a[row][col] / a[col][col];
            let pivot_row = a[col];
            for (dst, src) in a[row].iter_mut().zip(pivot_row.iter()).skip(col) {
                *dst -= f * src;
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0; 3];
    for i in (0..3).rev() {
        let mut s = b[i];
        for k in (i + 1)..3 {
            s -= a[i][k] * x[k];
        }
        x[i] = s / a[i][i];
    }
    Some(x)
}

/// Body force [N] (world frame) and torque [N m] produced by the wheels when
/// tracking the robot-frame twist `target` from the robot's current velocity.
///
/// The twist error asks for the wrench that removes it with the time constant
/// `velocity_time_constant`; the minimum-norm wheel forces `A (A^T A)^-1 w`
/// deliver exactly that wrench, so the three axes do not disturb each other
/// until a wheel reaches its motor force or traction limit.
pub fn wheel_wrench(robot: &Robot, target: LocalTwist, dt: f64) -> (Vec2, f64) {
    let specs = &robot.specs;
    let drive = &specs.drive;
    let actual = robot.local_velocity();
    let u_max = drive.max_wheel_speed.max(0.0);
    let mut u_error = inverse_kinematics(target, specs);
    for (u, u_actual) in u_error.iter_mut().zip(inverse_kinematics(actual, specs)) {
        *u = u.clamp(-u_max, u_max) - u_actual;
    }
    let error = forward_kinematics(u_error, specs);
    // A time constant below the step would overshoot.
    let rate = 1.0 / drive.velocity_time_constant.max(dt);
    let wrench = [
        specs.mass * error.vx * rate,
        specs.mass * error.vy * rate,
        specs.inertia() * error.omega * rate,
    ];
    let rows = wheel_rows(specs);
    let x = solve3(gram(&rows), wrench).unwrap_or([0.0; 3]);

    let normal = specs.mass * GRAVITY / 4.0;
    let f_traction = drive.mu_drive.max(0.0) * normal;
    let f_lateral_max = drive.mu_lateral.max(0.0) * normal;
    let f_max = drive.max_wheel_force.max(0.0).min(f_traction);

    let mut force = Vec2::ZERO;
    let mut torque = 0.0;
    for a in rows {
        let tangent = Vec2::new(a[0], a[1]);
        let radial = Vec2::new(a[1], -a[0]);
        let f_drive = (a[0] * x[0] + a[1] * x[1] + a[2] * x[2]).clamp(-f_max, f_max);
        let v_lat = actual.vx * radial.x + actual.vy * radial.y;
        let f_lat = -f_lateral_max * (v_lat / LATERAL_REG_SPEED).clamp(-1.0, 1.0);
        force += tangent * f_drive + radial * f_lat;
        torque += a[2] * f_drive;
    }
    (robot.to_world(force), torque)
}

/// Acceleration [m/s^2] (world) of the `by_force` mover for a robot, or zero.
pub fn force_mover_accel(robot: &Robot) -> Vec2 {
    match robot.force_target {
        Some(target) => {
            let delta = target - robot.pos;
            let mut a = delta * FORCE_MOVER_GAIN;
            if a.length() > FORCE_MOVER_MAX_ACCEL {
                a = a.normalize() * FORCE_MOVER_MAX_ACCEL;
            }
            // critical damping
            a - robot.vel * (2.0 * FORCE_MOVER_GAIN.sqrt())
        }
        None => Vec2::ZERO,
    }
}

/// Advance the robot's pose and velocity by `dt` using its drive model:
/// `Wheels` integrates the wheel wrench with semi-implicit Euler; `Ideal` sets
/// the velocity to `robot.setpoint`. While a `by_force` target is active the
/// motors are off in both modes: only the mover acts and the spin coasts down.
pub fn integrate(robot: &mut Robot, external_force: Vec2, dt: f64) {
    let mass = robot.specs.mass.max(1e-6);
    let external = external_force / mass;
    if robot.force_target.is_some() {
        robot.vel += (external + force_mover_accel(robot)) * dt;
        let max_domega = robot.specs.drive.coast_angular_decel.max(0.0) * dt;
        robot.omega -= robot.omega.clamp(-max_domega, max_domega);
    } else {
        match robot.specs.drive.model {
            DriveModel::Wheels => {
                let v = robot.to_local(robot.setpoint.vel);
                let target = LocalTwist {
                    vx: v.x,
                    vy: v.y,
                    omega: robot.setpoint.omega,
                };
                let (force, torque) = wheel_wrench(robot, target, dt);
                robot.vel += (force / mass + external) * dt;
                robot.omega += torque / robot.specs.inertia().max(1e-9) * dt;
            }
            DriveModel::Ideal => {
                robot.vel = robot.setpoint.vel + external * dt;
                robot.omega = robot.setpoint.omega;
            }
        }
    }
    robot.pos += robot.vel * dt;
    robot.orientation = wrap_angle(robot.orientation + robot.omega * dt);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{RobotId, Team};

    fn robot() -> Robot {
        Robot::new(
            RobotId::new(Team::Blue, 3),
            RobotSpecs::default(),
            Vec2::ZERO,
            0.0,
        )
    }

    #[test]
    fn ik_fk_round_trip() {
        let specs = RobotSpecs::default();
        for twist in [
            LocalTwist {
                vx: 1.0,
                vy: 0.0,
                omega: 0.0,
            },
            LocalTwist {
                vx: 0.0,
                vy: 1.0,
                omega: 0.0,
            },
            LocalTwist {
                vx: 0.0,
                vy: 0.0,
                omega: 3.0,
            },
            LocalTwist {
                vx: 1.2,
                vy: -0.7,
                omega: -2.5,
            },
        ] {
            let wheels = inverse_kinematics(twist, &specs);
            let back = forward_kinematics(wheels, &specs);
            assert!((back.vx - twist.vx).abs() < 1e-9);
            assert!((back.vy - twist.vy).abs() < 1e-9);
            assert!((back.omega - twist.omega).abs() < 1e-9);
        }
        // forward motion spins the front-right wheel positively (CCW tangent convention)
        let w = inverse_kinematics(
            LocalTwist {
                vx: 1.0,
                vy: 0.0,
                omega: 0.0,
            },
            &specs,
        );
        assert!(w[0] > 0.0 && w[3] < 0.0);
        // pure rotation: all wheels equal R * omega
        let w = inverse_kinematics(
            LocalTwist {
                vx: 0.0,
                vy: 0.0,
                omega: 2.0,
            },
            &specs,
        );
        for u in w {
            assert!((u - 2.0 * specs.drive.wheel_mount_radius).abs() < 1e-12);
        }
    }

    #[test]
    fn limiter_obeys_accel_and_velocity_limits() {
        let specs = RobotSpecs::default();
        let dt = 0.001;
        let target = Some(LocalTwist {
            vx: 3.0,
            vy: 0.0,
            omega: 10.0,
        });
        let mut sp = Setpoint::default();
        let mut t = 0.0;
        while t < 1.0 {
            let next = limit_setpoint(sp, target, 0.0, &specs, dt);
            let a = (next.vel - sp.vel).length() / dt;
            assert!(a <= specs.limits.acc_speedup_absolute_max + 1e-9);
            let aw = (next.omega - sp.omega).abs() / dt;
            assert!(aw <= specs.limits.acc_speedup_angular_max + 1e-9);
            sp = next;
            t += dt;
        }
        assert!((sp.vel.x - 3.0).abs() < 1e-9 && (sp.omega - 10.0).abs() < 1e-9);
        // time to reach 3 m/s is 3 / acc_speedup (0.857 s at the measured 3.5 m/s^2)
        let mut sp2 = Setpoint::default();
        let mut n = 0;
        while (sp2.vel.x - 3.0).abs() > 1e-9 {
            sp2 = limit_setpoint(sp2, target, 0.0, &specs, dt);
            n += 1;
        }
        let expected = 3.0 / specs.limits.acc_speedup_absolute_max;
        assert!((n as f64 * dt - expected).abs() < 2.0 * dt);
        // braking uses the brake limit
        let next = limit_setpoint(sp, Some(LocalTwist::default()), 0.0, &specs, dt);
        assert!((sp.vel.x - next.vel.x - specs.limits.acc_brake_absolute_max * dt).abs() < 1e-9);
        // velocity clamp
        let fast = limit_setpoint(
            Setpoint {
                vel: Vec2::new(specs.limits.vel_absolute_max - 0.1, 0.0),
                omega: specs.limits.vel_angular_max - 0.01,
            },
            Some(LocalTwist {
                vx: 10.0,
                vy: 0.0,
                omega: 50.0,
            }),
            0.0,
            &specs,
            0.1,
        );
        assert!((fast.vel.x - specs.limits.vel_absolute_max).abs() < 1e-12);
        assert!((fast.omega - specs.limits.vel_angular_max).abs() < 1e-12);
        // coast toward zero with no target
        let coast = limit_setpoint(
            Setpoint {
                vel: Vec2::new(1.0, 0.0),
                omega: 5.0,
            },
            None,
            0.0,
            &specs,
            dt,
        );
        assert!((coast.vel.x - (1.0 - specs.drive.coast_decel * dt)).abs() < 1e-12);
        assert!((coast.omega - (5.0 - specs.drive.coast_angular_decel * dt)).abs() < 1e-12);
        let stopped = limit_setpoint(
            Setpoint {
                vel: Vec2::new(0.001, 0.0),
                omega: 0.01,
            },
            None,
            0.0,
            &specs,
            dt,
        );
        assert_eq!(stopped, Setpoint::default());
    }

    #[test]
    fn spin_reversal_brakes_to_zero_then_speeds_up() {
        let mut specs = RobotSpecs::default();
        specs.limits.acc_brake_angular_max = 80.0;
        specs.limits.acc_speedup_angular_max = 20.0;
        let target = Some(LocalTwist {
            omega: -4.0,
            ..Default::default()
        });
        let mut sp = Setpoint {
            omega: 4.0,
            ..Default::default()
        };
        for _ in 0..300 {
            let next = limit_setpoint(sp, target, 0.0, &specs, 0.001);
            let rate = (sp.omega - next.omega) / 0.001;
            // The last braking step may end on either side of zero.
            if sp.omega > 1e-9 {
                assert!((rate - 80.0).abs() < 1e-6, "{rate} at {}", sp.omega);
            } else if sp.omega < -1e-9 && next.omega > -4.0 {
                assert!((rate - 20.0).abs() < 1e-6, "{rate} at {}", sp.omega);
            }
            sp = next;
        }
        assert_eq!(sp.omega, -4.0);
    }

    /// Drive the robot through the limiter + wheel model for `duration` toward a
    /// local target and return the local velocity history sampled every step.
    fn run_wheels(target: LocalTwist, duration: f64) -> (Robot, Vec<LocalTwist>) {
        let mut r = robot();
        let dt = 0.001;
        let mut hist = Vec::new();
        let mut t = 0.0;
        while t < duration {
            r.setpoint = limit_setpoint(r.setpoint, Some(target), r.orientation, &r.specs, dt);
            integrate(&mut r, Vec2::ZERO, dt);
            hist.push(r.local_velocity());
            t += dt;
        }
        (r, hist)
    }

    #[test]
    fn wheels_reach_forward_step_without_oscillation() {
        let (r, hist) = run_wheels(
            LocalTwist {
                vx: 1.0,
                vy: 0.0,
                omega: 0.0,
            },
            0.6,
        );
        // the limiter alone needs 1 / acc_speedup (0.286 s); the wheels lag a little
        let settle = 1.0 / RobotSpecs::default().limits.acc_speedup_absolute_max + 0.1;
        let at_settle = hist[(settle / 0.001) as usize];
        assert!(
            (at_settle.vx - 1.0).abs() <= 0.02,
            "vx at {settle} s = {}",
            at_settle.vx
        );
        assert!(at_settle.vy.abs() < 0.01 && at_settle.omega.abs() < 0.05);
        // never overshoots meaningfully and is monotone non-decreasing
        let mut prev = 0.0;
        for h in &hist {
            assert!(h.vx <= 1.005, "overshoot {}", h.vx);
            assert!(h.vx >= prev - 1e-6, "oscillation");
            prev = h.vx;
        }
        // the lag behind the setpoint holds the force against the roller drag
        assert!((r.local_velocity().vx - 1.0).abs() < 0.01);
        assert!(r.orientation.abs() < 0.02);
    }

    #[test]
    fn wheels_reach_lateral_step() {
        let (_, hist) = run_wheels(
            LocalTwist {
                vx: 0.0,
                vy: 0.5,
                omega: 0.0,
            },
            0.3,
        );
        let at_300 = hist[299];
        assert!(
            (at_300.vy - 0.5).abs() <= 0.02,
            "vy at 0.3 s = {}",
            at_300.vy
        );
        assert!(at_300.vx.abs() < 0.01);
        let (_, hist) = run_wheels(
            LocalTwist {
                vx: 0.0,
                vy: 0.0,
                omega: 5.0,
            },
            0.3,
        );
        assert!((hist[299].omega - 5.0).abs() < 0.1);
    }

    #[test]
    fn large_lateral_step_slips() {
        // Bypass the firmware limiter: 4 m/s lateral setpoint from rest.
        let mut r = robot();
        let dt = 0.001;
        r.setpoint.vel = Vec2::new(0.0, 4.0);
        integrate(&mut r, Vec2::ZERO, dt);
        let a = r.vel.y / dt;
        let commanded = 4.0 / r.specs.drive.velocity_time_constant; // without wheel limits
        assert!(a > 0.0);
        assert!(a < commanded);
        // traction cap: |F_i| <= mu * m g / 4 per wheel
        let n = r.specs.mass * GRAVITY / 4.0;
        let cap: f64 = r
            .specs
            .wheel_angles
            .as_array()
            .iter()
            .map(|phi| phi.cos().abs())
            .sum::<f64>()
            * r.specs.drive.mu_drive
            * n
            / r.specs.mass;
        assert!(a <= cap + 1e-9, "a={a} cap={cap}");
        assert!(a > 0.5 * cap);
    }

    #[test]
    fn ideal_mode_follows_setpoint_exactly() {
        let mut r = robot();
        r.specs.drive.model = DriveModel::Ideal;
        r.orientation = std::f64::consts::FRAC_PI_2;
        r.setpoint = Setpoint {
            vel: Vec2::new(0.0, 1.0),
            omega: 2.0,
        };
        integrate(&mut r, Vec2::ZERO, 0.001);
        assert!((r.vel - Vec2::new(0.0, 1.0)).length() < 1e-9);
        assert!((r.omega - 2.0).abs() < 1e-12);
        assert!((r.pos.y - 0.001).abs() < 1e-12);
    }

    #[test]
    fn force_mover_converges_without_overshoot() {
        let mut r = robot();
        r.force_target = Some(Vec2::new(1.0, 0.0));
        let dt = 0.001;
        let mut max_x: f64 = 0.0;
        for _ in 0..3000 {
            r.setpoint = limit_setpoint(r.setpoint, None, r.orientation, &r.specs, dt);
            integrate(&mut r, Vec2::ZERO, dt);
            max_x = max_x.max(r.pos.x);
        }
        assert!((r.pos.x - 1.0).abs() < 0.01, "x={}", r.pos.x);
        assert!(max_x <= 1.001);
        assert!(r.vel.length() < 0.05);
    }
}

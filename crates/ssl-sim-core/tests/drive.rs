//! Whole-world tests of the robot drive (physics audit F1 to F4 and the
//! `by_force` spin of F7): limiter, wheels and pose integration together.

use ssl_sim_core::field::Division;
use ssl_sim_core::params::{DriveModel, Realism, SimConfig};
use ssl_sim_core::types::{wrap_angle, RobotCommand, TeleportRobot};
use ssl_sim_core::{MoveCommand, RobotId, Team, Vec2, World};

const ID: RobotId = RobotId {
    team: Team::Blue,
    number: 0,
};

/// One noise-free robot at `pos` with world velocity `vel`, away from the ball.
fn world(model: DriveModel, pos: Vec2, orientation: f64, vel: Vec2) -> World {
    let mut config = SimConfig {
        realism: Realism::none(),
        initial_robots_per_team: 0,
        ..SimConfig::default()
    };
    config.blue_specs.drive.model = model;
    let mut w = World::new(config, Division::A);
    w.teleport_robot(TeleportRobot {
        id: ID,
        position: Some(pos),
        orientation: Some(orientation),
        velocity: Some(vel),
        angular_velocity: Some(0.0),
        present: Some(true),
        by_force: false,
    })
    .unwrap();
    w
}

fn global(v: Vec2, angular: f64) -> MoveCommand {
    MoveCommand::GlobalVelocity {
        x: v.x,
        y: v.y,
        angular,
    }
}

/// Send `movement` and advance one substep.
fn drive(w: &mut World, movement: MoveCommand) {
    let command = RobotCommand {
        movement: Some(movement),
        ..Default::default()
    };
    w.set_robot_command(ID, command).unwrap();
    w.step();
}

#[test]
fn spin_does_not_disturb_a_straight_line() {
    let mut worst = 0.0f64;
    for model in [DriveModel::Wheels, DriveModel::Ideal] {
        for spin in [0.0, 2.0, 6.0, 10.0] {
            let mut w = world(model, Vec2::new(-5.0, 3.0), 0.0, Vec2::ZERO);
            for _ in 0..2000 {
                drive(&mut w, global(Vec2::new(2.0, 0.0), spin));
            }
            let start = w.robots()[&ID].pos;
            for _ in 0..2000 {
                drive(&mut w, global(Vec2::new(2.0, 0.0), spin));
            }
            let mean = (w.robots()[&ID].pos - start) / 2.0;
            println!("{model:?} spin {spin}: mean velocity {mean}");
            worst = worst.max((mean - Vec2::new(2.0, 0.0)).length());
        }
    }
    assert!(worst < 0.06, "worst error {worst} m/s");
}

#[test]
fn tight_circle_is_limited_in_the_inertial_frame() {
    let mut w = world(DriveModel::Ideal, Vec2::new(-3.0, 3.0), 0.0, Vec2::ZERO);
    let limits = w.robots()[&ID].specs.limits;
    let command = MoveCommand::LocalVelocity {
        forward: 2.0,
        left: 0.0,
        angular: 8.0,
    };
    // Entering the circle the robot overshoots the steady speed and has to
    // brake back to it, which may use more than the speed-up limit.
    let (mut prev, mut max_any, mut max_not_slowing) = (Vec2::ZERO, 0.0f64, 0.0f64);
    let (mut max_steady, mut mean_speed) = (0.0f64, 0.0);
    for i in 0..5000 {
        drive(&mut w, command);
        let vel = w.robots()[&ID].vel;
        let accel = (vel - prev).length() / 0.001;
        max_any = max_any.max(accel);
        if vel.length() >= prev.length() {
            max_not_slowing = max_not_slowing.max(accel);
        }
        if i >= 4000 {
            max_steady = max_steady.max(accel);
            mean_speed += vel.length() / 1000.0;
        }
        prev = vel;
    }
    println!(
        "acceleration: max {max_any}, not slowing {max_not_slowing}, steady {max_steady}; \
         steady speed {mean_speed}"
    );
    let limit = limits.acc_speedup_absolute_max;
    assert!(max_any <= limits.acc_brake_absolute_max + 1e-6);
    assert!(max_not_slowing <= limit + 0.01);
    assert!(max_steady <= limit + 0.01);
    assert!((mean_speed / (limit / 8.0) - 1.0).abs() < 0.03);
}

/// Time [s] until a robot moving at 3 m/s along +x and commanded `target` has
/// slowed to `speed`.
fn time_to_slow(model: DriveModel, target: f64, speed: f64) -> f64 {
    let mut w = world(model, Vec2::new(0.0, 3.0), 0.0, Vec2::new(3.0, 0.0));
    for i in 1..3000 {
        drive(&mut w, global(Vec2::new(target, 0.0), 0.0));
        if w.robots()[&ID].vel.x <= speed {
            return i as f64 * 0.001;
        }
    }
    f64::INFINITY
}

#[test]
fn reversal_brakes_as_hard_as_a_stop() {
    let ideal = [0.0, -3.0].map(|v| time_to_slow(DriveModel::Ideal, v, 1e-9));
    // The wheels lag the limiter, so a stop creeps into zero while a reversal
    // runs through it: compare while both are still braking.
    let wheels = [0.0, -3.0].map(|v| time_to_slow(DriveModel::Wheels, v, 0.3));
    println!("stop, reversal: ideal {ideal:?}, wheels {wheels:?}");
    assert!((ideal[1] / ideal[0] - 1.0).abs() < 0.02, "{ideal:?}");
    assert!((wheels[1] / wheels[0] - 1.0).abs() < 0.02, "{wheels:?}");
}

#[test]
fn sideways_start_keeps_heading_and_line() {
    let mut w = world(DriveModel::Wheels, Vec2::new(-1.0, -4.0), 0.0, Vec2::ZERO);
    let (mut heading, mut offset) = (0.0f64, 0.0f64);
    let command = MoveCommand::LocalVelocity {
        forward: 0.0,
        left: 3.0,
        angular: 0.0,
    };
    for _ in 0..1500 {
        drive(&mut w, command);
        let r = &w.robots()[&ID];
        heading = heading.max(r.orientation.abs());
        offset = offset.max((r.pos.x + 1.0).abs());
    }
    let speed = w.robots()[&ID].vel.length();
    println!("heading {heading} rad, off line {offset} m, speed {speed}");
    assert!(
        heading < 0.01 && offset < 0.005,
        "{heading} rad, {offset} m"
    );
    assert!((speed - 3.0).abs() < 0.03, "{speed}");
}

#[test]
fn stops_at_the_brake_limit_in_every_direction() {
    let (mut worst_decel, mut worst_heading) = (f64::MAX, 0.0f64);
    for k in 0..24 {
        // Robot heading 0.7 rad, moving at `k * 15 deg` in the robot frame.
        let vel = Vec2::from_angle(0.7 + (k as f64 * 15.0).to_radians()) * 2.5;
        let mut w = world(DriveModel::Wheels, Vec2::new(-2.0, 2.5), 0.7, vel);
        // Deceleration between 90 % and 10 % of the initial speed.
        let (mut t90, mut t10) = (None, None);
        for i in 0..800 {
            drive(&mut w, global(Vec2::ZERO, 0.0));
            let r = &w.robots()[&ID];
            let (t, speed) = (i as f64 * 0.001, r.vel.length());
            if speed <= 2.25 {
                t90.get_or_insert(t);
            }
            if speed <= 0.25 {
                t10.get_or_insert(t);
            }
            worst_heading = worst_heading.max(wrap_angle(r.orientation - 0.7).abs());
        }
        worst_decel = worst_decel.min(2.0 / (t10.unwrap() - t90.unwrap()));
    }
    println!("worst deceleration {worst_decel} m/s^2, worst heading {worst_heading} rad");
    assert!(worst_decel >= 0.97 * 5.0, "{worst_decel}");
    assert!(worst_heading < 0.02, "{worst_heading}");
}

#[test]
fn pushed_robot_stops_spinning() {
    for model in [DriveModel::Wheels, DriveModel::Ideal] {
        let mut w = world(model, Vec2::new(-2.0, 2.0), 0.0, Vec2::ZERO);
        w.robot_mut(ID).unwrap().omega = 5.0;
        w.teleport_robot(TeleportRobot {
            id: ID,
            position: Some(Vec2::new(-1.0, 2.0)),
            orientation: None,
            velocity: None,
            angular_velocity: None,
            present: None,
            by_force: true,
        })
        .unwrap();
        for _ in 0..1000 {
            w.step();
        }
        let omega = w.robots()[&ID].omega;
        println!("{model:?}: omega after 1 s {omega}");
        assert_eq!(omega, 0.0, "{model:?}");
    }
}

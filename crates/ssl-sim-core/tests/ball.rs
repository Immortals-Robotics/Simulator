//! Whole-world tests of ball contacts, the dribbler and the kicker (physics
//! audit F5, F6 and the kicker items of F7): robot, carpet and ball together.

use ssl_sim_core::field::Division;
use ssl_sim_core::params::{BallParams, DriveModel, Realism, SimConfig};
use ssl_sim_core::robot::dribbler::{in_mouth_zone, seat_point};
use ssl_sim_core::types::{Event, RobotCommand, TeleportBall, TeleportRobot};
use ssl_sim_core::{MoveCommand, RobotId, Team, Vec2, Vec3, World};

const ID: RobotId = RobotId {
    team: Team::Blue,
    number: 0,
};
const START: Vec2 = Vec2::new(0.0, 3.0);
const DT: f64 = 0.001;

/// One noise-free robot at `START` with the mean dribbler budget. Its linear
/// speed-up and brake limits are both `accel`.
fn world(model: DriveModel, accel: f64, orientation: f64, vel: Vec2, omega: f64) -> World {
    let mut config = SimConfig {
        realism: Realism::none(),
        initial_robots_per_team: 0,
        ..SimConfig::default()
    };
    let specs = &mut config.blue_specs;
    specs.drive.model = model;
    specs.limits.acc_speedup_absolute_max = accel;
    specs.limits.acc_brake_absolute_max = accel;
    specs.dribbler.hold_accel_stddev = 0.0;
    let mut w = World::new(config, Division::A);
    w.teleport_robot(TeleportRobot {
        id: ID,
        position: Some(START),
        orientation: Some(orientation),
        velocity: Some(vel),
        angular_velocity: Some(omega),
        present: Some(true),
        by_force: false,
    })
    .unwrap();
    w
}

/// Put a rolling ball on the carpet.
fn place_ball(w: &mut World, pos: Vec2, vel: Vec2) {
    w.teleport_ball(TeleportBall {
        position: Some(Vec3::new(pos.x, pos.y, 0.0)),
        velocity: Some(Vec3::new(vel.x, vel.y, 0.0)),
        roll: true,
        ..Default::default()
    })
    .unwrap();
}

/// Put the ball on the robot's seat, moving with it.
fn seat_ball(w: &mut World) {
    let r = &w.robots()[&ID];
    let seat = seat_point(r);
    let vel = r.surface_velocity(seat);
    place_ball(w, seat, vel);
}

fn global(v: Vec2, angular: f64) -> Option<MoveCommand> {
    Some(MoveCommand::GlobalVelocity {
        x: v.x,
        y: v.y,
        angular,
    })
}

/// Send a dribble command with world velocity `vel` and advance one substep.
fn dribble(w: &mut World, vel: Vec2) {
    let command = RobotCommand {
        movement: global(vel, 0.0),
        dribbler_rpm: Some(10_000.0),
        ..Default::default()
    };
    w.set_robot_command(ID, command).unwrap();
    w.step();
}

fn seat_error(w: &World) -> f64 {
    (w.ball().state.pos_xy() - seat_point(&w.robots()[&ID])).length()
}

/// Fraction of its speed a ball rolling along x at 3 m/s has 100 ms after its
/// first contact.
fn rebound(orientation: f64, from: Vec2, vx: f64) -> f64 {
    let mut w = world(DriveModel::Wheels, 3.5, orientation, Vec2::ZERO, 0.0);
    place_ball(&mut w, from, Vec2::new(vx, 0.0));
    for _ in 0..1000 {
        let incoming = w.ball().state.vel_xy().length();
        w.step();
        if w.ball().state.vel.x * vx < 0.0 {
            for _ in 0..100 {
                w.step();
            }
            return w.ball().state.vel_xy().length() / incoming;
        }
    }
    panic!("no contact");
}

#[test]
fn rolling_ball_rebounds_at_the_measured_speed() {
    let in_front = START + Vec2::new(0.4, 0.0);
    let face = rebound(0.0, in_front, -3.0);
    let hull = rebound(std::f64::consts::PI, in_front, -3.0);
    let wall = rebound(0.0, Vec2::new(5.9, 3.0), 3.0);
    println!("rebound: face {face}, hull {hull}, wall {wall}");
    assert!((face - 0.20).abs() < 0.03, "face {face}");
    assert!((hull - 0.50).abs() < 0.03, "hull {hull}");
    assert!((wall - 0.50).abs() < 0.03, "wall {wall}");
}

/// Dribble while going from world velocity `from` to `to` at `accel`. Returns
/// whether the ball left the mouth zone, whether it is held at the end, and
/// its distance from the seat at the end.
fn manoeuvre(accel: f64, from: Vec2, to: Vec2) -> (bool, bool, f64) {
    let mut w = world(DriveModel::Wheels, accel, 0.0, from, 0.0);
    seat_ball(&mut w);
    for _ in 0..100 {
        dribble(&mut w, from);
    }
    let mut left = false;
    for _ in 0..((to - from).length() / accel / DT) as usize {
        dribble(&mut w, to);
        let ball = &w.ball().state;
        left |= !in_mouth_zone(&w.robots()[&ID], ball, &BallParams::default());
    }
    (left, w.robots()[&ID].dribbler.holding, seat_error(&w))
}

#[test]
fn dribbler_budget_is_the_only_holding_force() {
    // The nominal budget is 3.0 m/s^2; print the whole transition, pin the ends.
    let mut ok = true;
    for (name, from, to) in [
        ("brake", Vec2::new(1.5, 0.0), Vec2::ZERO),
        ("reverse", Vec2::ZERO, Vec2::new(-1.5, 0.0)),
        ("strafe", Vec2::ZERO, Vec2::new(0.0, 1.5)),
    ] {
        for accel in [2.5, 2.8, 3.2, 3.5, 4.0] {
            let (left, holding, error) = manoeuvre(accel, from, to);
            println!("{name} {accel}: left {left}, holding {holding}, {error} m from the seat");
            if accel == 2.5 {
                ok &= !left && holding && error < 0.005;
            } else if accel == 3.5 {
                ok &= left && !holding;
            }
        }
    }
    assert!(ok);
}

#[test]
fn short_jolt_does_not_eject_the_ball() {
    for model in [DriveModel::Wheels, DriveModel::Ideal] {
        let mut w = world(model, 4.5, 0.0, Vec2::ZERO, 0.0);
        seat_ball(&mut w);
        let (mut outward, mut reseated) = (0.0f64, None);
        // 4.5 m/s^2 for 30 ms, then constant velocity.
        for i in 0..1000 {
            dribble(&mut w, Vec2::new(0.0, 4.5 * 0.03));
            let r = &w.robots()[&ID];
            let ball = &w.ball().state;
            let relative = ball.vel_xy() - r.surface_velocity(ball.pos_xy());
            outward = outward.max(relative.dot(r.heading()));
            if !r.dribbler.holding || seat_error(&w) > 0.001 {
                reseated = None;
            } else {
                reseated.get_or_insert(i as f64 * DT - 0.03);
            }
        }
        let slips = w.take_events();
        println!("{model:?}: slips {slips:?}, outward {outward} m/s, re-seated after {reseated:?}");
        assert!(outward < 0.05, "{outward}");
        assert!(reseated.is_some_and(|t| t < 0.3), "{reseated:?}");
    }
}

#[test]
fn kick_while_turning_keeps_the_sideways_velocity() {
    let mut w = world(DriveModel::Wheels, 3.5, 0.3, Vec2::ZERO, 5.0);
    seat_ball(&mut w);
    let command = RobotCommand {
        movement: global(Vec2::ZERO, 5.0),
        kick_speed: Some(4.0),
        ..Default::default()
    };
    w.set_robot_command(ID, command).unwrap();
    w.step();
    let r = &w.robots()[&ID];
    let sideways = r.to_local(w.ball().state.vel_xy()).y;
    let expected = 5.0 * r.specs.shoot_radius;
    println!("sideways {sideways} m/s, expected {expected}");
    assert!((sideways - expected).abs() < 0.02, "{sideways}");
}

#[test]
fn stale_kick_command_does_not_fire() {
    let mut w = world(DriveModel::Wheels, 3.5, 0.0, Vec2::ZERO, 0.0);
    let command = RobotCommand {
        kick_speed: Some(4.0),
        ..Default::default()
    };
    let kicked = |w: &mut World| (w.take_events().iter()).any(|e| matches!(e, Event::Kick { .. }));
    w.set_robot_command(ID, command).unwrap();
    for _ in 0..200 {
        w.step();
    }
    seat_ball(&mut w);
    w.step();
    assert!(!kicked(&mut w), "a 200 ms old command kicked the ball");
    w.set_robot_command(ID, command).unwrap();
    w.step();
    assert!(kicked(&mut w), "a fresh command did not kick");
}

#[test]
fn chip_that_hits_a_board_in_the_air_keeps_its_first_bounce() {
    let mut w = world(DriveModel::Wheels, 3.5, 0.0, Vec2::ZERO, 0.0);
    w.teleport_ball(TeleportBall {
        position: Some(Vec3::new(6.0, 3.0, 0.0)), // the board is at x = 6.3
        velocity: Some(Vec3::new(3.0, 0.0, 1.0)),
        ..Default::default()
    })
    .unwrap();
    let mut before = w.ball().state;
    for _ in 0..1000 {
        w.step();
        let ball = w.ball().state;
        if before.vel.z < 0.0 && ball.vel.z >= 0.0 {
            println!(
                "{} m/s before and {} after touchdown",
                before.vel.x, ball.vel.x
            );
            assert!((before.vel.x + 1.5).abs() < 1e-9, "did not hit the board");
            let expected = before.vel.x * BallParams::default().chip_damping_xy_first_hop;
            assert!((ball.vel.x - expected).abs() < 1e-3, "{}", ball.vel.x);
            return;
        }
        before = ball;
    }
    panic!("no touchdown");
}

#[test]
fn by_force_moves_a_resting_ball_that_is_close_to_its_target() {
    let mut ok = true;
    for distance in [0.2, 0.05] {
        let mut w = world(DriveModel::Wheels, 3.5, 0.0, Vec2::ZERO, 0.0);
        place_ball(&mut w, Vec2::ZERO, Vec2::ZERO);
        w.teleport_ball(TeleportBall {
            position: Some(Vec3::new(distance, 0.0, 0.0)),
            by_force: true,
            ..Default::default()
        })
        .unwrap();
        for _ in 0..5000 {
            w.step();
        }
        let x = w.ball().state.pos.x;
        println!("target {distance}: ball at {x} after 5 s");
        ok &= (x - distance).abs() < 0.02;
    }
    assert!(ok);
}

#[test]
fn running_dribbler_does_not_change_a_kick() {
    // The kicked ball crosses the mouth zone for a few substeps; it must still
    // leave without spin (it slides, and a chip's first bounce depends on it).
    for angle in [0.0, 45.0] {
        let speeds = [0.0, 10_000.0].map(|rpm| {
            let mut w = world(DriveModel::Wheels, 3.5, 0.0, Vec2::ZERO, 0.0);
            seat_ball(&mut w);
            let command = RobotCommand {
                kick_speed: Some(4.0),
                kick_angle_deg: angle,
                dribbler_rpm: Some(rpm),
                ..Default::default()
            };
            w.set_robot_command(ID, command).unwrap();
            for _ in 0..700 {
                w.step();
            }
            w.ball().state.vel.x
        });
        println!("{angle} deg: speed 0.7 s after the kick, dribbler off and on: {speeds:?}");
        assert!((speeds[0] - speeds[1]).abs() < 0.03, "{speeds:?}");
    }
}

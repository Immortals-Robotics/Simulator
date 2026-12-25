//! Whole-world tests of the command path (physics audit F7): the radio delay
//! `realism.command_delay` and the glue dribbler of the realism config.

use ssl_sim_core::field::Division;
use ssl_sim_core::params::{Realism, SimConfig};
use ssl_sim_core::types::{RobotCommand, SimError, TeleportRobot};
use ssl_sim_core::{MoveCommand, RobotId, Team, Vec2, World};

const ID: RobotId = RobotId {
    team: Team::Blue,
    number: 0,
};

fn teleport(present: Option<bool>) -> TeleportRobot {
    TeleportRobot {
        id: ID,
        position: Some(Vec2::new(-3.0, 3.0)),
        orientation: Some(0.0),
        velocity: Some(Vec2::ZERO),
        angular_velocity: Some(0.0),
        present,
        by_force: false,
    }
}

fn realism(command_delay: f64) -> Realism {
    Realism {
        command_delay,
        ..Realism::none()
    }
}

/// One noise-free robot at rest, away from the ball, with a 1 ms substep.
fn world(command_delay: f64) -> World {
    let config = SimConfig {
        realism: realism(command_delay),
        initial_robots_per_team: 0,
        substep: 0.001,
        ..SimConfig::default()
    };
    let mut w = World::new(config, Division::A);
    w.teleport_robot(teleport(Some(true))).unwrap();
    w
}

fn forward(speed: f64) -> RobotCommand {
    RobotCommand {
        movement: Some(MoveCommand::LocalVelocity {
            forward: speed,
            left: 0.0,
            angular: 0.0,
        }),
        ..Default::default()
    }
}

fn dribble(on: bool) -> RobotCommand {
    RobotCommand {
        dribbler_rpm: on.then_some(10_000.0),
        ..Default::default()
    }
}

/// Number of substeps after which the robot first moves, up to `limit`.
fn steps_until_moving(w: &mut World, limit: usize) -> Option<usize> {
    (1..=limit).find(|_| {
        w.step();
        w.robots()[&ID].vel != Vec2::ZERO
    })
}

/// Step `n` times and return the dribbler state after each substep.
fn dribbler_trace(w: &mut World, n: usize) -> Vec<bool> {
    (0..n)
        .map(|_| {
            w.step();
            w.robots()[&ID].dribbler.active
        })
        .collect()
}

#[test]
fn command_acts_after_the_delay() {
    for (delay, first) in [(0.0, 1), (0.02, 21)] {
        let mut w = world(delay);
        w.set_robot_command(ID, forward(1.0)).unwrap();
        assert_eq!(steps_until_moving(&mut w, 40), Some(first), "delay {delay}");
    }
}

#[test]
fn delayed_commands_keep_their_order_and_spacing() {
    let mut w = world(0.02);
    w.set_robot_command(ID, dribble(true)).unwrap();
    let mut trace = dribbler_trace(&mut w, 5);
    w.set_robot_command(ID, dribble(false)).unwrap();
    trace.extend(dribbler_trace(&mut w, 35));
    let on: Vec<usize> = (0..trace.len()).filter(|&i| trace[i]).collect();
    assert_eq!(on, [20, 21, 22, 23, 24]);
}

#[test]
fn timeout_counts_from_when_the_command_took_effect() {
    let active = |delay: f64| {
        let mut w = world(delay);
        w.set_robot_command(ID, dribble(true)).unwrap();
        dribbler_trace(&mut w, 300)
    };
    let direct = active(0.0);
    let delayed = active(0.02);
    let on = direct.iter().filter(|&&a| a).count();
    assert!((100..=101).contains(&on), "driven for {on} substeps");
    assert!(delayed[..20].iter().all(|&a| !a));
    assert_eq!(delayed[20..], direct[..280]);

    // The motion follows the same clock: still at speed just before the
    // timeout, slowing down after it.
    let mut w = world(0.02);
    w.set_robot_command(ID, forward(0.2)).unwrap();
    let speed: Vec<f64> = (0..200)
        .map(|_| {
            w.step();
            w.robots()[&ID].vel.x
        })
        .collect();
    assert!(speed[118] > 0.15, "speed {}", speed[118]);
    assert!(speed[199] < 0.05, "speed {}", speed[199]);
}

#[test]
fn a_shorter_delay_never_lets_an_older_command_win() {
    for delay in [0.0, 0.005] {
        let mut w = world(0.02);
        w.set_robot_command(ID, dribble(true)).unwrap();
        w.set_realism(realism(delay));
        w.set_robot_command(ID, dribble(false)).unwrap();
        assert!(dribbler_trace(&mut w, 40).iter().all(|&a| !a));
    }
}

#[test]
fn teleport_keeps_queued_commands_and_removal_drops_them() {
    let mut w = world(0.02);
    w.set_robot_command(ID, forward(1.0)).unwrap();
    w.teleport_robot(teleport(None)).unwrap();
    assert_eq!(steps_until_moving(&mut w, 40), Some(21));

    let mut w = world(0.02);
    w.set_robot_command(ID, forward(1.0)).unwrap();
    w.teleport_robot(teleport(Some(false))).unwrap();
    w.teleport_robot(teleport(Some(true))).unwrap();
    assert_eq!(steps_until_moving(&mut w, 40), None);
}

#[test]
fn glue_dribbler_applies_from_construction() {
    let config = SimConfig {
        realism: Realism::erforce_rc2021(),
        initial_robots_per_team: 3,
        ..SimConfig::default()
    };
    let w = World::new(config, Division::A);
    assert_eq!(w.robots().len(), 6);
    assert!(w.robots().values().all(|r| r.specs.dribbler.glue));
    assert!(w.default_specs(Team::Blue).dribbler.glue);
    assert!(w.default_specs(Team::Yellow).dribbler.glue);
}

#[test]
fn spec_updates_keep_the_realism_dribbler_mode() {
    for glue in [false, true] {
        let mut w = world(0.0);
        w.set_realism(Realism {
            simulate_dribbling: !glue,
            ..Realism::none()
        });
        let mut specs = w.default_specs(Team::Blue);
        specs.dribbler.glue = !glue;
        w.set_robot_specs(ID, specs).unwrap();
        w.set_default_specs(Team::Blue, specs).unwrap();
        assert_eq!(w.robots()[&ID].specs.dribbler.glue, glue);
        assert_eq!(w.default_specs(Team::Blue).dribbler.glue, glue);
    }
}

#[test]
fn a_full_queue_delivers_early_instead_of_dropping() {
    // 100 commands fit in the delay, more than the queue holds.
    let mut w = world(0.1);
    let mut first = None;
    for i in 1..=500 {
        w.set_robot_command(ID, forward(1.0)).unwrap();
        w.step();
        if w.robots()[&ID].vel != Vec2::ZERO {
            first.get_or_insert(i);
        }
    }
    assert_eq!(first, Some(65), "substep of the first motion");
    let speed = w.robots()[&ID].vel.x;
    assert!((speed - 1.0).abs() < 0.02, "speed {speed}");
}

#[test]
fn non_finite_commands_are_refused_and_change_nothing() {
    for delay in [0.0, 0.02] {
        let mut w = world(delay);
        w.set_robot_command(ID, forward(1.0)).unwrap();
        for bad in [f64::NAN, f64::INFINITY] {
            for command in [
                forward(bad),
                RobotCommand {
                    kick_speed: Some(bad),
                    ..Default::default()
                },
                RobotCommand {
                    kick_angle_deg: bad,
                    ..Default::default()
                },
                RobotCommand {
                    dribbler_rpm: Some(bad),
                    ..Default::default()
                },
            ] {
                let result = w.set_robot_command(ID, command);
                assert!(matches!(result, Err(SimError::InvalidCommand(_))));
            }
        }
        for _ in 0..50 {
            w.step();
        }
        let r = &w.robots()[&ID];
        assert_eq!(r.command, forward(1.0));
        assert!(r.vel.x > 0.05 && r.pos.is_finite());
    }
}

#[test]
fn preset_command_delays() {
    assert_eq!(Realism::realistic().command_delay, 0.010);
    assert_eq!(Realism::none().command_delay, 0.0);
    assert_eq!(Realism::erforce_friendly().command_delay, 0.0);
    assert_eq!(Realism::erforce_realistic().command_delay, 0.0);
    assert_eq!(Realism::erforce_rc2021().command_delay, 0.0);
}

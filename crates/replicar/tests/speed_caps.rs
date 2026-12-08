//! A car's speeds capped in a row (2300 UU/s, 5.5 rad/s, `convert::car_row`) start the next tick as the uncapped
//! ones do: RocketSim caps them itself at the start of the tick (`limit_and_quantize_car`), so a state restored
//! from a capped row steps to the bit-identical state. Needs the collision meshes, which are local; skips
//! without them.

use std::path::{Path, PathBuf};

use glam::{Mat3A, Vec3A};
use replicar::rocketsim::{
    Arena, ArenaConfig, CarBodyConfig, CarState, DemoMode, GameMode, PhysState, Team,
};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// RocketSim's `limit_length`.
fn limit(v: Vec3A, max: f32) -> Vec3A {
    let len_sq = v.length_squared();
    if max * max < len_sq {
        (v * (1.0 / len_sq.sqrt())) * max
    } else {
        v
    }
}

fn arena(z: f32, vel: Vec3A, ang_vel: Vec3A) -> Arena {
    let mut config = ArenaConfig::new(GameMode::Soccar);
    config.mutators.demo_mode = DemoMode::Disabled;
    let mut arena = Arena::new_with_config(config);
    let index = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    let mut state = CarState::DEFAULT;
    state.phys = PhysState {
        pos: Vec3A::new(0.0, -1000.0, z),
        rot_mat: Mat3A::IDENTITY,
        vel,
        ang_vel,
    };
    arena.seed_car_state(index, state);
    arena.refresh_car_sticky_gate(index);
    arena
}

#[test]
fn a_capped_state_steps_to_the_same_state() {
    let meshes = root().join("collision_meshes");
    if !meshes.join("soccar").is_dir() {
        eprintln!("skipping speed cap test: local meshes missing");
        return;
    }
    replicar::Meshes::load(&meshes).expect("meshes");
    let cases = [
        (
            800.0,
            Vec3A::new(2310.0, 120.0, 30.0),
            Vec3A::new(20.0, 3.0, -5.0),
        ),
        (
            1200.0,
            Vec3A::new(-1500.0, 1700.0, 100.0),
            Vec3A::new(4.0, -30.0, 33.0),
        ),
        (
            500.0,
            Vec3A::new(2301.0, 0.0, 0.0),
            Vec3A::new(5.6, 0.0, 0.0),
        ),
        (
            900.0,
            Vec3A::new(1000.0, 200.0, -300.0),
            Vec3A::new(8.0, 8.0, 8.0),
        ),
    ];
    for (z, vel, ang_vel) in cases {
        let mut raw = arena(z, vel, ang_vel);
        let mut capped = arena(z, limit(vel, 2300.0), limit(ang_vel, 5.5));
        for tick in 0..6 {
            raw.step_tick();
            capped.step_tick();
            let (a, b) = (raw.get_car_state(0).phys, capped.get_car_state(0).phys);
            assert_eq!(
                (a.pos, a.vel, a.ang_vel, a.rot_mat),
                (b.pos, b.vel, b.ang_vel, b.rot_mat),
                "velocity {vel} angular velocity {ang_vel}: states differ {} ticks after the cap",
                tick + 1
            );
        }
    }
}

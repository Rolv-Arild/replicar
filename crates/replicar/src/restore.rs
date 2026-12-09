//! A RocketSim state restored from a file row (`replicar_format::read_states`). The rotation comes back from
//! a unit quaternion (within 1e-6 per matrix element of the simulated one, RESULTS.md, "v2: the file format"),
//! the wheels only as touching or not (a touching wheel gets placeholder ray-hit fields), and nothing of
//! RocketSim's hidden wheel and contact-solver state: a restored state is a snapshot to inspect or to start a new
//! simulation from, not an exact continuation. For exact states, resimulate (`Converter::resimulate`). Put a car
//! into an arena with `Arena::seed_car_state` (`place_car` clears the contacts); in an arena that has run
//! before, `Arena::reset_car_transient_contacts` first drops the wheel state its own past left behind.

use glam::{Mat3A, Quat, Vec3A};
use replicar_format::ReplayGameMode;
use replicar_format::header::Header;
use replicar_format::read_states;
use replicar_format::record::TILE_COUNT;
use replicar_format::record::{Body, Car, Controls};
use rocketsim::consts::dropshot::NUM_TILES_PER_TEAM;
use rocketsim::{
    ArenaState, BallState, BoostPadConfig, BoostPadState, CarControls, CarInfo, CarState,
    DropshotInfo, HeatseekerInfo, PhysState, TileDamageState, TileStates,
};

use crate::Error;
use crate::hitbox::Hitbox;

fn invalid(why: String) -> Error {
    Error::Resimulation(format!("cannot restore the state: {why}"))
}

fn phys(body: &Body) -> PhysState {
    PhysState {
        pos: Vec3A::from(body.position),
        rot_mat: Mat3A::from_quat(Quat::from_array(body.rotation).normalize()),
        vel: Vec3A::from(body.velocity),
        ang_vel: Vec3A::from(body.angular_velocity),
    }
}

fn controls(c: &Controls) -> CarControls {
    CarControls {
        throttle: c.throttle,
        steer: c.steer,
        pitch: c.pitch,
        yaw: c.yaw,
        roll: c.roll,
        jump: c.jump,
        boost: c.boost,
        handbrake: c.handbrake,
    }
}

/// A car's state from its row. RocketSim keeps the contact cache private: the ground flag and the touching
/// wheels go in through `set_contact_flags` (a touching wheel gets placeholder ray-hit fields), the previous
/// controls through `set_prev_controls` and the world-contact normal through `set_world_contact_normal`
/// (RocketSim 0.4; before it the normal went in through the state's serde form, ROCKETSIM_NOTES.md section 12).
fn car_state(car: &Car) -> CarState {
    let i = &car.internals;
    // A field the file does not store (any a later RocketSim release adds) keeps its default; a file written
    // before the `jump_hold_broken` and `bump_cooldown_victim` columns reads them as RocketSim's defaults (false,
    // none). (A struct literal cannot fill the private cache.)
    let mut state = CarState::DEFAULT;
    state.phys = phys(&car.body);
    state.controls = controls(&car.controls);
    state.has_jumped = i.has_jumped;
    state.has_double_jumped = i.has_double_jumped;
    state.has_flipped = i.has_flipped;
    state.flip_rel_torque = Vec3A::from(i.flip_relative_torque);
    state.jump_ticks = i.jump_ticks;
    state.flip_time = i.flip_time;
    state.is_flipping = i.is_flipping;
    state.is_jumping = i.is_jumping;
    state.jump_hold_broken = i.jump_hold_broken;
    state.air_time = i.air_time;
    state.air_time_since_jump = i.air_time_since_jump;
    state.boost = car.boost;
    state.time_since_boosted = i.time_since_boosted;
    state.is_boosting = i.is_boosting;
    state.boosting_time = i.boosting_time;
    state.is_supersonic = i.is_supersonic;
    state.supersonic_grace_timer = i.supersonic_grace_timer;
    state.handbrake_val = i.handbrake_value;
    state.is_auto_flipping = i.is_auto_flipping;
    state.auto_flip_timer = i.auto_flip_timer;
    state.auto_flip_torque_scale = i.auto_flip_torque_scale;
    state.bump_cooldown_timer = i.bump_cooldown_timer;
    // The victim is a player index, as `CarInfo::idx` of the restored state is.
    state.bump_cooldown_victim = i.bump_cooldown_victim.map(usize::from);
    state.last_extra_hit_tick = i.last_extra_hit_tick;
    state.is_demoed = i.is_demoed;
    state.demo_respawn_timer = i.demo_respawn_timer;
    state.set_contact_flags(i.is_on_ground, i.wheels_with_contact);
    state.set_prev_controls(controls(&car.previous_controls));
    state.set_world_contact_normal(i.world_contact_normal.map(Vec3A::from));
    state
}

/// The state of one row: its sim tick, the ball, every player with a car (absent players are left out), and
/// the pads of the header's layout.
pub fn arena_state(header: &Header, row: &replicar_format::StateRow) -> Result<ArenaState, Error> {
    let mode = ReplayGameMode::from_name(&header.game_mode)
        .map(crate::mode::arena_mode)
        .ok_or_else(|| invalid(format!("unknown game mode {}", header.game_mode)))?;
    let mut state = ArenaState::new_empty(mode);
    state.tick_count = row.sim_tick;
    let mut ball = BallState::default();
    ball.phys = phys(&row.state.ball.body);
    // A file does not keep RocketSim's activation state. A ball with no velocity at all is the one the replay put
    // to sleep (the kickoff's, which the Hoops and Dropshot launch needs asleep): it is restored asleep. A ball
    // asleep in a goal after a goal keeps its velocity in the replay and restores awake.
    if ball.phys.vel == Vec3A::ZERO && ball.phys.ang_vel == Vec3A::ZERO {
        ball.activation_state = rocketsim::ActivationState::Sleeping;
    }
    ball.tick_count_since_kickoff = row.state.ball.ticks_since_kickoff;
    // The mode's own state, from a file of that mode (a file without it leaves RocketSim's defaults).
    if let Some(seek) = row.state.ball.heatseeker {
        ball.hs_info = HeatseekerInfo {
            y_target_dir: seek.y_target_dir,
            cur_target_speed: seek.target_speed,
            time_since_hit: seek.time_since_hit,
        };
    }
    if let Some(charge) = row.state.ball.dropshot {
        ball.ds_info = DropshotInfo {
            charge_level: charge.charge_level,
            accumulated_hit_force: charge.accumulated_hit_force,
            y_target_dir: charge.y_target_dir,
            last_damage_tick: charge.last_damage_tick,
        };
    }
    state.ball = ball;
    if mode == rocketsim::GameMode::Dropshot {
        let mut tiles = TileStates::DEFAULT;
        if let Some(rows) = &row.state.tile_states {
            for (k, &tile) in rows.iter().enumerate().take(TILE_COUNT) {
                tiles.states[k / NUM_TILES_PER_TEAM][k % NUM_TILES_PER_TEAM] = match tile {
                    0 => TileDamageState::Full,
                    1 => TileDamageState::Damaged,
                    _ => TileDamageState::Broken,
                };
            }
        }
        state.tile_states = Some(tiles);
    }
    for (player, car) in header.players.iter().zip(&row.state.cars) {
        let Some(car) = car else {
            continue;
        };
        let hitbox = Hitbox::from_name(&player.hitbox)
            .ok_or_else(|| invalid(format!("unknown hitbox {}", player.hitbox)))?;
        let team = match player.team {
            0 => rocketsim::Team::Blue,
            1 => rocketsim::Team::Orange,
            other => return Err(invalid(format!("team {other}"))),
        };
        state.cars.push((
            CarInfo {
                idx: usize::from(player.index),
                team,
                config: hitbox.config(),
            },
            car_state(car),
        ));
    }
    for (pad, cooldown) in header.pads.iter().zip(&row.state.pad_cooldowns) {
        state.boost_pads.push((
            BoostPadConfig {
                pos: Vec3A::from(pad.position),
                is_big: pad.is_big,
            },
            BoostPadState {
                cooldown: *cooldown,
                ..BoostPadState::default()
            },
        ));
    }
    Ok(state)
}

/// Every row's restored state from a file with the `state` group.
pub fn arena_states(
    path: &std::path::Path,
) -> Result<Vec<(replicar_format::FrameIndex, ArenaState)>, Error> {
    let (header, rows) = read_states(path)?;
    rows.iter()
        .map(|row| Ok((row.frame, arena_state(&header, row)?)))
        .collect()
}

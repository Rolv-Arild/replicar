//! When a car resting on its roof pressed jump to right itself.

use glam::Vec3A;
use replicar_format::FrameIndex;
use rocketsim::{Arena, BallState, CarControls, CarState};

use super::{FitContext, GroundSchedule, network_controls, same_car, seed_car, vec3};
use crate::decode::NetworkCar;
use crate::infer::FitQuery;

/// The longest span, in ticks, from the update to the one fitted to.
const MAX_SPAN: i64 = 24;

/// A press explains the update when its cost (below) is at most this, and a quarter of the cost of the span
/// without a press.
const MAX_COST: f32 = 12.0;

/// The update the span is simulated to: position, velocity and angular velocity.
#[derive(Debug, Clone, Copy)]
struct Target {
    pos: Vec3A,
    vel: Vec3A,
    ang: Vec3A,
}

/// A car upside down near the floor, not flipping, that has no auto-flip under way: the states in which a
/// jump press can start RocketSim's auto-flip (`car/auto_flip.rs`; the contact is checked by simulating).
fn on_its_roof(state: &CarState) -> bool {
    !state.is_on_ground()
        && !state.is_demoed
        && !state.is_flipping
        && !state.is_auto_flipping
        && state.phys.rot_mat.z_axis.z < -0.5
        && state.phys.pos.z < 80.0
}

/// A car resting on its roof rights itself with RocketSim's auto-flip, which a jump press starts (the roof's
/// hop: an impulse of 200 UU/s along the car's up axis and a roll of about 5 rad/s). The press does not move the
/// jump counter, so the jump fits never see it; the replay's "flip car" counter turns odd with the hop's update
/// or some frames before it (the game's name for the auto-flip). For a car on its roof with an update at
/// `index`, a flip car counter that is odd by the update fitted to (the next one, `fit_on_next_update`, else
/// the one after) and the other
/// counters unchanged, a press at each tick of the span is simulated in a scratch arena, and the press whose
/// simulation ends closest to that update (position error plus 0.1 x velocity error plus angular velocity
/// error per 0.2 rad/s) is the schedule, when it starts the auto-flip in the simulation and explains the update
/// (`MAX_COST`, and a quarter of the cost without a press). The press is one tick long; the other controls stay
/// on the network rule (`GroundSchedule::jump_only`). Refused without a chained update tick for the update
/// fitted to, with a withheld or inactive frame, a counter change but the flip car's, a car that is not on its
/// roof or already auto-flipping, or a press after the next update. The ball is simulated from its state at
/// this update; other cars are not.
pub(in crate::infer) fn fit_roof_press(
    ctx: FitContext,
    query: &FitQuery,
    scratch: &mut Arena,
) -> Option<GroundSchedule> {
    let FitQuery {
        index,
        car,
        state,
        controls,
        ticks_before,
        now: now_tick,
        ..
    } = *query;
    let frames = ctx.frames;
    let ticks = ctx.ticks?;
    if !ctx.in_play(index) || !on_its_roof(state) {
        return None;
    }
    let same_car = same_car(car);
    // The jump, double jump and dodge counters stay put: a press they show is another fit's. The flip car
    // counter (the game's "flip car" component, which is the auto-flip) turns odd in the hop's own update.
    let counters = |c: &NetworkCar| {
        [
            c.inputs.jump_active_raw.as_ref().map(|v| v.value),
            c.inputs.double_jump_active_raw.as_ref().map(|v| v.value),
            c.inputs.dodge_active_raw.as_ref().map(|v| v.value),
        ]
    };
    let flipping = |c: &NetworkCar| {
        c.inputs
            .flip_car_active_raw
            .as_ref()
            .is_some_and(|v| v.value % 2 == 1)
    };
    let a_counters = counters(car);
    if a_counters.iter().flatten().any(|c| c % 2 == 1) {
        return None;
    }
    let t_a = ctx.timeline(index) - ticks_before as i64;
    // The next two updates with chained ticks.
    // The update fitted to; with `fit_on_next_update` unset, the one after the next.
    let wanted = if ctx.fit_on_next_update { 1 } else { 2 };
    let mut found: Vec<(usize, i64, Target)> = Vec::new();
    // A client's replay shows the counter before the update that has the hop.
    let mut flip_car_seen = flipping(car);
    for g in index + 1..=(index + 12).min(frames.len() - 1) {
        if !ctx.in_play(g) || ctx.withheld(g) {
            return None;
        }
        let other = frames[g].cars.iter().find(&same_car)?;
        if counters(other) != a_counters {
            return None;
        }
        flip_car_seen |= flipping(other);
        let at = |f: FrameIndex| f.get() == g;
        let b = &other.body;
        let (Some(p), Some(v), Some(w)) = (
            b.position.as_ref().filter(|x| at(x.frame)),
            b.linear_velocity.as_ref().filter(|x| at(x.frame)),
            b.angular_velocity_raw.as_ref().filter(|x| at(x.frame)),
        ) else {
            continue;
        };
        let Some(&before) = ticks.cars.get(&(car.life, FrameIndex(g as u32))) else {
            continue;
        };
        found.push((
            g,
            ctx.timeline(g) - i64::from(before),
            Target {
                pos: vec3(p.value),
                vel: vec3(v.value),
                ang: vec3(w.value) * 0.01,
            },
        ));
        if found.len() == wanted {
            break;
        }
    }
    let (Some(&(_, t_b, _)), Some(&(_, t_c, target))) = (found.first(), found.last()) else {
        return None;
    };
    if found.len() != wanted || !flip_car_seen {
        return None;
    }
    let (ticks_ab, ticks_ac) = (t_b - t_a, t_c - t_a);
    if ticks_ab < 1 || (ticks_ac <= ticks_ab && !ctx.fit_on_next_update) || ticks_ac > MAX_SPAN {
        return None;
    }
    let press = best_press(
        scratch,
        &query.ball,
        state,
        now_tick,
        // The network's own controls, held over the span.
        &CarControls {
            jump: false,
            ..network_controls(car)
        },
        ticks_ac,
        &target,
    )?;
    // The interval to the next update is the schedule's: a press after it is planned there.
    if press > ticks_ab {
        return None;
    }
    let tick = now_tick + press as u64;
    let own = (
        controls.throttle,
        controls.steer,
        controls.handbrake,
        controls.boost,
    );
    Some(GroundSchedule {
        end_tick: now_tick + ticks_ab as u64,
        entries: vec![
            (tick, own.0, own.1, own.2, own.3, Some(true)),
            (tick + 1, own.0, own.1, own.2, own.3, Some(false)),
        ],
        shift: None,
        jump_only: true,
    })
}

/// The step, 1-based from the update, of the one-tick jump press whose simulation of `span` steps ends closest
/// to `target`; `None` unless it starts the auto-flip and explains the target.
fn best_press(
    scratch: &mut Arena,
    ball: &BallState,
    state: &CarState,
    now_tick: u64,
    controls: &CarControls,
    span: i64,
    target: &Target,
) -> Option<i64> {
    let mut simulate = |press: Option<i64>| {
        scratch.set_ball_state(*ball);
        seed_car(scratch, *state, now_tick);
        let mut started = false;
        for step in 1..=span {
            scratch.set_car_controls(
                0,
                CarControls {
                    jump: press == Some(step),
                    ..*controls
                },
            );
            scratch.step_tick();
            started |= press == Some(step) && scratch.get_car_state(0).is_auto_flipping;
        }
        let end = scratch.get_car_state(0);
        let cost = (end.phys.pos - target.pos).length()
            + 0.1 * (end.phys.vel - target.vel).length()
            + (end.phys.ang_vel - target.ang).length() / 0.2;
        (cost, started)
    };
    let (without, _) = simulate(None);
    let mut best: Option<(i64, f32)> = None;
    for step in 1..=span {
        let (cost, started) = simulate(Some(step));
        if started && best.is_none_or(|(_, c)| cost < c - 1e-4) {
            best = Some((step, cost));
        }
    }
    best.filter(|&(_, cost)| cost <= MAX_COST && cost <= 0.25 * without)
        .map(|(step, _)| step)
}

#[cfg(test)]
mod tests {
    use super::super::scratch_arena;
    use super::*;
    use rocketsim::{CarCore, PhysState};

    /// A car at rest on its roof, as the arena rests it: `rest` ticks to settle onto the floor.
    fn roofed(arena: &mut Arena) -> CarState {
        let phys = PhysState {
            pos: Vec3A::new(0.0, 0.0, 40.0),
            rot_mat: glam::Mat3A::from_rotation_x(std::f32::consts::PI),
            vel: Vec3A::ZERO,
            ang_vel: Vec3A::ZERO,
        };
        arena.place_car(0, CarCore::grounded(phys, 33.0));
        arena.refresh_car_contacts(0);
        for _ in 0..60 {
            arena.step_tick();
        }
        *arena.get_car_state(0)
    }

    /// The press tick of a simulated auto-flip is found from the state `span` steps later, and none from a
    /// span without a press.
    #[test]
    fn a_roof_hop_gives_its_press_tick() {
        // Needs the collision meshes, which are local; skips without them.
        let meshes =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../collision_meshes");
        if !meshes.join("soccar").is_dir() {
            eprintln!("skipping roof press test: local meshes missing");
            return;
        }
        crate::Meshes::load(&meshes).expect("meshes");
        let hitbox = crate::hitbox::Hitbox::Octane;
        let mut truth = scratch_arena(0, rocketsim::GameMode::Soccar, hitbox);
        let state = roofed(&mut truth);
        assert!(
            on_its_roof(&state),
            "the car did not come to rest on its roof"
        );
        let ball = BallState::default();
        let now = truth.tick_count();
        let controls = CarControls::default();
        for press in [1, 3, 6] {
            let span = 10;
            truth.set_ball_state(ball);
            seed_car(&mut truth, state, now);
            for step in 1..=span {
                truth.set_car_controls(
                    0,
                    CarControls {
                        jump: step == press,
                        ..controls
                    },
                );
                truth.step_tick();
            }
            let end = truth.get_car_state(0);
            let target = Target {
                pos: end.phys.pos,
                vel: end.phys.vel,
                ang: end.phys.ang_vel,
            };
            let mut scratch = scratch_arena(0, rocketsim::GameMode::Soccar, hitbox);
            assert_eq!(
                best_press(&mut scratch, &ball, &state, now, &controls, span, &target),
                Some(press)
            );
        }
        // No press: the resting car's own update.
        let mut scratch = scratch_arena(0, rocketsim::GameMode::Soccar, hitbox);
        truth.set_ball_state(ball);
        seed_car(&mut truth, state, now);
        for _ in 0..10 {
            truth.step_tick();
        }
        let end = truth.get_car_state(0);
        let target = Target {
            pos: end.phys.pos,
            vel: end.phys.vel,
            ang: end.phys.ang_vel,
        };
        assert_eq!(
            best_press(&mut scratch, &ball, &state, now, &controls, 10, &target),
            None
        );
    }
}

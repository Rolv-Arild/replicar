//! The game mode a conversion simulates: which RocketSim mode a replay's mode is, the arena configuration of it
//! (the one place v2 builds one), and the checks before a replay of a mode other than soccar is simulated
//! (docs/glossary.md, "Game mode").

use glam::Vec3A;
use replicar_format::ReplayGameMode;
use rocketsim::{ArenaConfig, BallState, GameMode, MutatorConfig, consts};

use crate::{Error, Meshes};

/// RocketSim's mode for a replay's.
#[must_use]
pub fn arena_mode(mode: ReplayGameMode) -> GameMode {
    match mode {
        ReplayGameMode::Soccar => GameMode::Soccar,
        ReplayGameMode::Hoops => GameMode::Hoops,
        ReplayGameMode::Heatseeker => GameMode::Heatseeker,
        ReplayGameMode::Snowday => GameMode::Snowday,
        ReplayGameMode::Dropshot => GameMode::Dropshot,
    }
}

/// The arena configuration of a mode: every arena v2 builds starts from it (the callers add the seed, the
/// mutators and the pads they need).
#[must_use]
pub fn arena_config(mode: GameMode) -> ArenaConfig {
    ArenaConfig::new(mode)
}

/// The arena configuration a replay of `mode` is simulated in: `arena_config` and what the replays measured of
/// the mode. Heatseeker's pads are disabled: in the 20 train replays no pad of any of the 34 was ever picked up
/// (no cooldown above 0 in 680 pad columns; all 28,628 `bNoPickup` updates are true), while RocketSim's
/// Heatseeker keeps soccar's pads enabled (`MutatorConfig::new` sets `boost_pads_enabled` for every mode,
/// `mutator_config.rs:158`; the pads are laid out as soccar's, `boost_pad/base.rs:163`). The pads stay in the
/// arena and the file (their cooldowns stay 0), so the pad columns keep soccar's layout.
#[must_use]
pub fn simulation_config(mode: GameMode) -> ArenaConfig {
    let mut config = arena_config(mode);
    if mode == GameMode::Heatseeker {
        config.mutators.boost_pads_enabled = false;
    }
    config
}

/// The ball's radius in a mode (UU), RocketSim's (`consts::ball::get_radius`, `consts.rs:505`: soccar 91.24999,
/// hoops 96.3831, dropshot 100.2565, snow day's puck 114.25) to 0.01 UU: soccar's 91.24999 is a float artefact of
/// the 91.25 the inference was developed and measured with (the difference moves a recorded contact gap by 1e-5).
#[must_use]
pub fn ball_radius(mode: GameMode) -> f32 {
    (consts::ball::get_radius(mode) * 100.0).round() / 100.0
}

/// What the ball inference reads of a mode's arena, all from RocketSim: the ball's radius and gravity (the
/// mode's `MutatorConfig`), the per-second keep factor of its drag, and the arena's bounds
/// (`consts::arena::get_aabb`, `consts.rs:103`).
#[derive(Debug, Clone, Copy)]
pub struct BallModel {
    /// The ball's radius (`ball_radius`).
    pub radius: f32,
    /// How far the ball's centre is above a floor it rests on: the radius, but snow day's puck lies flat on its
    /// face (`consts::snowday::PUCK_HEIGHT` / 2, `consts.rs:892`; the train replays' lowest puck centres are 31).
    pub half_height: f32,
    /// The gravity's z acceleration (UU/s2; -650 in every mode, `consts.rs:48`).
    pub gravity_z: f32,
    /// The ball's drag (`consts::ball::DRAG`, 0.03 in every mode, `consts.rs:524`).
    pub drag: f32,
    free_air_min: [f32; 3],
    free_air_max: [f32; 3],
}

/// How far from the arena's floor, ceiling and walls a ball is still in free flight (UU): measured on soccar
/// (floor 125, ceiling 148, side walls 196, back walls and goals 220), where a bounce would change the velocity
/// like a hit.
const FREE_AIR_MARGIN: [f32; 4] = [125.0, 148.0, 196.0, 220.0];

/// The side and back margins of a mode. Soccar's arena (soccar, heatseeker and snow day share it) keeps the
/// measured ones. Hoops and dropshot use none: soccar's margins on hoops' smaller arena left the ball's hits near
/// the walls out of the bridged hits and made the update ticks worse (6 train replays, 1-step ball velocity p99
/// 162 UU/s without the wall bounds, 212 with soccar's margins; 164 with margins of 0 or 50, 319 with 100:
/// the tail rests on a few hits).
fn wall_margins(mode: GameMode) -> [f32; 2] {
    match mode {
        GameMode::Hoops | GameMode::Dropshot => [0.0, 0.0],
        _ => [FREE_AIR_MARGIN[2], FREE_AIR_MARGIN[3]],
    }
}

impl BallModel {
    #[must_use]
    pub fn new(mode: GameMode) -> Self {
        let mutators = MutatorConfig::new(mode);
        let aabb = consts::arena::get_aabb(mode);
        let [floor, ceiling] = [FREE_AIR_MARGIN[0], FREE_AIR_MARGIN[1]];
        let [side, back] = wall_margins(mode);
        Self {
            radius: ball_radius(mode),
            half_height: if mode == GameMode::Snowday {
                consts::snowday::PUCK_HEIGHT / 2.0
            } else {
                ball_radius(mode)
            },
            gravity_z: mutators.gravity.z,
            drag: mutators.ball_drag,
            free_air_min: [aabb.min.x + side, aabb.min.y + back, aabb.min.z + floor],
            free_air_max: [aabb.max.x - side, aabb.max.y - back, aabb.max.z - ceiling],
        }
    }

    /// Away from the floor, ceiling, side walls and goals, where a bounce would change the velocity like a hit.
    #[must_use]
    pub fn in_free_air(&self, pos: [f32; 3]) -> bool {
        (0..3)
            .all(|axis| pos[axis] > self.free_air_min[axis] && pos[axis] < self.free_air_max[axis])
    }
}

/// Where a ball waits while a car runs alone in a scratch arena: out of reach of the car (a car on the ceiling
/// would touch it at the centre), inside the arena and away from its goals. Above the centre, `248` below the
/// ceiling; when the car is within 600 UU of that, a low point of the field (soccar's arena: the corner
/// quarter, away from the goals). Another mode's arena bounds are `consts::arena::get_aabb`.
#[must_use]
pub fn parked_ball(mode: GameMode, car_pos: Vec3A) -> BallState {
    let aabb = consts::arena::get_aabb(mode);
    let above = Vec3A::new(0.0, 0.0, aabb.max.z - 248.0);
    let low = match mode {
        // Hoops' and dropshot's own arenas: halfway to a corner (inside dropshot's hexagonal floor).
        GameMode::Hoops | GameMode::Dropshot => {
            Vec3A::new(aabb.max.x * 0.5, aabb.max.y * 0.5, 300.0)
        }
        // Soccar's arena (and the two modes sharing it): near a corner, between a goal and the side wall.
        _ => Vec3A::new(3000.0, 4000.0, 300.0),
    };
    let mut parked = BallState::default();
    parked.phys.pos = if (car_pos - above).length() < 600.0 {
        low
    } else {
        above
    };
    parked
}

/// Whether a replay of `mode` can be simulated: soccar always (its meshes are required to load); another mode only
/// with `experimental_modes`, and only when its collision meshes are loaded. The conversion's first step, so that a
/// refused replay fails before the update ticks and fits spend time on it.
pub fn check(
    mode: ReplayGameMode,
    meshes: &Meshes,
    experimental_modes: bool,
) -> Result<GameMode, Error> {
    if mode != ReplayGameMode::Soccar && !experimental_modes {
        return Err(Error::UnsupportedMode(mode.name()));
    }
    let arena = arena_mode(mode);
    if !meshes.can_run(arena) {
        return Err(Error::Meshes(format!(
            "the replay is {}, whose collision meshes are not loaded from {} (it can run: {}); put RocketSim's {} meshes under <directory>/{}/",
            mode.name(),
            meshes.directory().display(),
            meshes
                .modes()
                .iter()
                .map(|m| m.name())
                .collect::<Vec<_>>()
                .join(", "),
            arena.name(),
            mesh_folder(arena),
        )));
    }
    Ok(arena)
}

/// The meshes folder a mode's collision meshes are in (RocketSim shares soccar's with heatseeker and snowday).
fn mesh_folder(mode: GameMode) -> &'static str {
    match mode {
        GameMode::Hoops => "hoops",
        GameMode::Dropshot => "dropshot",
        _ => "soccar",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn replay_modes_map_to_rocketsim_modes() {
        assert_eq!(arena_mode(ReplayGameMode::Snowday), GameMode::Snowday);
        assert_eq!(arena_mode(ReplayGameMode::Soccar), GameMode::Soccar);
    }

    #[test]
    fn mode_names_round_trip() {
        for mode in [
            ReplayGameMode::Soccar,
            ReplayGameMode::Hoops,
            ReplayGameMode::Heatseeker,
            ReplayGameMode::Snowday,
            ReplayGameMode::Dropshot,
        ] {
            assert_eq!(ReplayGameMode::from_name(&mode.name()), Some(mode));
        }
        assert_eq!(ReplayGameMode::from_name("football"), None);
    }
}

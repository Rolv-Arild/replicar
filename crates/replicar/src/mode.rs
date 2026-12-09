//! The game mode a conversion simulates: which RocketSim mode a replay's mode is, the arena configuration of it
//! (the one place v2 builds one), and the checks before a replay of a mode other than soccar is simulated
//! (docs/glossary.md, "Game mode").

use glam::Vec3A;
use replicar_format::{FrameIndex, ReplayGameMode};
use rocketsim::{ArenaConfig, BallState, GameMode, MutatorConfig, consts};

use crate::decode::{NetworkFrame, NetworkTileUpdate};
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

/// The dropshot floor tile each tile actor of the replay is: the number in the actor's name
/// (`BreakOutActor_Platform_TA_33`) and the tile's index in RocketSim's `TileStates` (the blue half's 70, then
/// the orange half's 70; `team * 70 + index`, the index counting a half's rows from the middle outwards).
///
/// The names of the arena's 140 tiles are the same in every replay of the train split (20, one map); the
/// table is the assignment of names to the tile positions of RocketSim's layout (`dropshot` constants) that
/// minimises the distance between each name's direct hits (`DamageState` with `direct_hit`, its ball position
/// being the ball's x and y in metres) and the tile centre. 138 names had direct hits (the nearest tile was the
/// same for all but 18 names' few outlying hits), the other two take the tiles left over, which their
/// neighbours' sequence confirms.
const DROPSHOT_TILE_NAMES: [(u16, u8); 140] = [
    (1, 5),
    (4, 71),
    (5, 84),
    (6, 95),
    (9, 11),
    (10, 75),
    (11, 74),
    (12, 73),
    (13, 72),
    (14, 4),
    (16, 3),
    (17, 2),
    (18, 77),
    (20, 7),
    (21, 8),
    (22, 9),
    (23, 10),
    (25, 23),
    (27, 78),
    (28, 79),
    (29, 35),
    (31, 80),
    (32, 82),
    (33, 89),
    (34, 90),
    (35, 91),
    (36, 92),
    (41, 85),
    (42, 0),
    (43, 86),
    (44, 87),
    (45, 88),
    (46, 100),
    (47, 101),
    (48, 102),
    (50, 103),
    (51, 104),
    (53, 99),
    (54, 98),
    (55, 97),
    (56, 96),
    (58, 129),
    (59, 130),
    (60, 131),
    (61, 132),
    (65, 106),
    (66, 125),
    (67, 126),
    (68, 127),
    (69, 128),
    (70, 136),
    (71, 137),
    (72, 138),
    (73, 139),
    (76, 135),
    (77, 134),
    (78, 133),
    (90, 70),
    (91, 83),
    (92, 12),
    (93, 24),
    (94, 81),
    (95, 93),
    (96, 105),
    (97, 1),
    (98, 14),
    (99, 25),
    (100, 94),
    (101, 13),
    (102, 111),
    (103, 112),
    (104, 113),
    (105, 114),
    (106, 115),
    (107, 107),
    (108, 108),
    (109, 109),
    (110, 110),
    (111, 120),
    (112, 121),
    (113, 122),
    (114, 123),
    (115, 124),
    (116, 119),
    (117, 118),
    (118, 117),
    (119, 116),
    (138, 41),
    (139, 42),
    (140, 43),
    (141, 44),
    (142, 45),
    (143, 37),
    (144, 38),
    (145, 39),
    (146, 40),
    (147, 50),
    (148, 51),
    (149, 52),
    (150, 53),
    (151, 54),
    (152, 49),
    (153, 48),
    (154, 47),
    (155, 46),
    (169, 6),
    (173, 69),
    (178, 63),
    (180, 19),
    (181, 20),
    (182, 21),
    (183, 22),
    (188, 15),
    (189, 16),
    (190, 17),
    (191, 18),
    (192, 30),
    (193, 31),
    (195, 32),
    (196, 33),
    (197, 34),
    (199, 29),
    (202, 28),
    (203, 27),
    (204, 26),
    (206, 59),
    (207, 60),
    (208, 61),
    (209, 62),
    (213, 36),
    (214, 55),
    (215, 56),
    (216, 57),
    (217, 58),
    (218, 66),
    (219, 67),
    (220, 68),
    (221, 65),
    (222, 64),
    (227, 76),
];

/// The RocketSim tile (team index, index in the half) of the dropshot tile actor `name`; `None` for a name the
/// map does not have.
#[must_use]
pub fn dropshot_tile(name: u16) -> Option<(usize, usize)> {
    let at = DROPSHOT_TILE_NAMES
        .binary_search_by_key(&name, |&(n, _)| n)
        .ok()?;
    let total = usize::from(DROPSHOT_TILE_NAMES[at].1);
    Some((
        total / consts::dropshot::NUM_TILES_PER_TEAM,
        total % consts::dropshot::NUM_TILES_PER_TEAM,
    ))
}

/// What a mode's ball state and floor have taken from the replay's updates, frame by frame: the ball actor they
/// describe, the last team that touched it (heatseeker) and the last floor damage the dropshot ball applied.
/// The simulation and the ball evidence follow the replay with the same rules.
#[derive(Debug, Default, Clone)]
pub struct ModeFollower {
    created: Option<FrameIndex>,
    hit_team: Option<u8>,
    applied_damage: Option<u8>,
}

impl ModeFollower {
    /// Sets `ball`'s mode state from what `frame` says of it, for a heatseeker or dropshot arena (`tick` is the
    /// arena's tick, for a floor damage); other modes have none. Returns whether it changed. A new ball actor (a
    /// kickoff) starts its state again.
    ///
    /// - Heatseeker: a new ball seeks nothing at the initial target speed; a change of the reported team aims
    ///   the seek at the other net (RocketSim's rule for a car touch: blue seeks +Y); a new target speed
    ///   replaces the simulated one, and a rise starts the speed-up interval. The replay changes the team with
    ///   a touch (and with the speed, when it rises) and with the ball's turn at an end wall (82% of the changes
    ///   that raise no speed are within 700 UU of one), and repeats both with its keyframes, which changes
    ///   nothing here.
    /// - Dropshot: the charge is the replay's `DamageIndex` plus one (RocketSim's `charge_level`, 1 to 3), with
    ///   at least the force that level takes; a floor damage (`AppliedDamage`, a new id) spends it and the ball's
    ///   target, as RocketSim does; a change of the last touching team aims the ball at the other half.
    pub fn follow(
        &mut self,
        mode: GameMode,
        frame: &NetworkFrame,
        ball: &mut BallState,
        tick: u64,
    ) -> bool {
        if !matches!(mode, GameMode::Heatseeker | GameMode::Dropshot) {
            return false;
        }
        let seen = &frame.ball_mode;
        let new_ball = self.created != Some(seen.created);
        if new_ball {
            *self = Self {
                created: Some(seen.created),
                ..Self::default()
            };
        }
        let fresh = |at: FrameIndex| at == frame.index;
        if mode == GameMode::Heatseeker {
            let before = ball.hs_info;
            let info = &mut ball.hs_info;
            if new_ball {
                *info = rocketsim::HeatseekerInfo::default();
            }
            let toward = |team: u8| 1 - 2 * i8::from(team != 0);
            if let Some(speed) = seen.target_speed.as_ref().filter(|v| fresh(v.frame)) {
                if speed.value > info.cur_target_speed {
                    info.time_since_hit = 0.0;
                }
                info.cur_target_speed = speed.value;
                if let Some(team) = &seen.hit_team {
                    info.y_target_dir = toward(team.value);
                }
            }
            if let Some(team) = seen.hit_team.as_ref().filter(|v| fresh(v.frame))
                && self.hit_team != Some(team.value)
            {
                self.hit_team = Some(team.value);
                info.y_target_dir = toward(team.value);
            }
            let after = ball.hs_info;
            return after.y_target_dir != before.y_target_dir
                || after.cur_target_speed != before.cur_target_speed
                || after.time_since_hit != before.time_since_hit;
        }
        let before = ball.ds_info;
        let info = &mut ball.ds_info;
        if new_ball {
            *info = rocketsim::DropshotInfo::default();
        }
        if let Some(index) = seen.damage_index.as_ref().filter(|v| fresh(v.frame)) {
            let level = u8::try_from(index.value.clamp(0, 2) + 1).unwrap_or(1);
            info.charge_level = level;
            let force = match level {
                3 => consts::dropshot::MIN_ABSORBED_FORCE_FOR_SUPERCHARGE,
                2 => consts::dropshot::MIN_ABSORBED_FORCE_FOR_CHARGE,
                _ => 0.0,
            };
            info.accumulated_hit_force = if level == 1 {
                0.0
            } else {
                info.accumulated_hit_force.max(force)
            };
        }
        if let Some(damage) = seen.applied_damage.as_ref().filter(|v| fresh(v.frame))
            && self.applied_damage != Some(damage.value)
        {
            self.applied_damage = Some(damage.value);
            info.last_damage_tick = Some(tick);
            info.accumulated_hit_force = 0.0;
            info.charge_level = 1;
            info.y_target_dir = 0;
        }
        if let Some(team) = seen.last_team_touch.as_ref().filter(|v| fresh(v.frame))
            && self.hit_team != Some(team.value)
        {
            self.hit_team = Some(team.value);
            info.y_target_dir = 1 - 2 * i8::from(team.value != 0);
        }
        let after = ball.ds_info;
        after.charge_level != before.charge_level
            || after.accumulated_hit_force != before.accumulated_hit_force
            || after.y_target_dir != before.y_target_dir
            || after.last_damage_tick != before.last_damage_tick
    }
}

/// Sets the dropshot tiles the frame's updates report (`state` 0 whole, 1 damaged, 2 broken); returns whether any
/// differs from `tiles`.
pub fn apply_tile_updates(
    updates: &[NetworkTileUpdate],
    tiles: &mut rocketsim::TileStates,
) -> bool {
    let mut changed = false;
    for update in updates {
        if let Some((team, index)) = dropshot_tile(update.tile) {
            let state = match update.state {
                0 => rocketsim::TileDamageState::Full,
                1 => rocketsim::TileDamageState::Damaged,
                _ => rocketsim::TileDamageState::Broken,
            };
            changed |= tiles.states[team][index] != state;
            tiles.states[team][index] = state;
        }
    }
    changed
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

    /// The 140 tile actors of the dropshot map are 140 different tiles of RocketSim's 2 x 70, and an unknown
    /// name is none.
    #[test]
    fn the_dropshot_tile_names_are_a_bijection() {
        let tiles: std::collections::BTreeSet<_> = DROPSHOT_TILE_NAMES
            .iter()
            .map(|&(name, _)| dropshot_tile(name).unwrap())
            .collect();
        assert_eq!(tiles.len(), 140);
        assert!(tiles.iter().all(|&(team, index)| team < 2 && index < 70));
        assert!(
            DROPSHOT_TILE_NAMES
                .windows(2)
                .all(|pair| pair[0].0 < pair[1].0)
        );
        assert_eq!(dropshot_tile(33), Some((1, 19)));
        assert_eq!(dropshot_tile(1000), None);
    }
}

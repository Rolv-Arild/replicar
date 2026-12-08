//! The game mode a conversion simulates: which RocketSim mode a replay's mode is, the arena configuration of it
//! (the one place v2 builds one), and the checks before a replay of a mode other than soccar is simulated
//! (docs/glossary.md, "Game mode").

use replicar_format::ReplayGameMode;
use rocketsim::{ArenaConfig, GameMode};

use crate::{Error, Meshes};

/// RocketSim's mode for a replay's. `None`: the replay's mode is one RocketSim has no mode for.
#[must_use]
pub fn rocketsim_mode(mode: ReplayGameMode) -> Option<GameMode> {
    match mode {
        ReplayGameMode::Soccar => Some(GameMode::Soccar),
        ReplayGameMode::Hoops => Some(GameMode::Hoops),
        ReplayGameMode::Heatseeker => Some(GameMode::Heatseeker),
        ReplayGameMode::Snowday => Some(GameMode::Snowday),
        ReplayGameMode::Dropshot => Some(GameMode::Dropshot),
        ReplayGameMode::Other(..) => None,
    }
}

/// The mode of the arenas a replay is simulated in. A mode RocketSim lacks is soccar here: `check` refuses
/// such a replay before any arena is built.
#[must_use]
pub fn arena_mode(mode: ReplayGameMode) -> GameMode {
    rocketsim_mode(mode).unwrap_or(GameMode::Soccar)
}

/// The arena configuration of a mode: every arena v2 builds starts from it (the callers add the seed, the
/// mutators and the pads they need).
#[must_use]
pub fn arena_config(mode: GameMode) -> ArenaConfig {
    ArenaConfig::new(mode)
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
    let Some(arena) = rocketsim_mode(mode) else {
        return Err(Error::UnsupportedMode(mode.name()));
    };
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
        assert_eq!(
            rocketsim_mode(ReplayGameMode::Snowday),
            Some(GameMode::Snowday)
        );
        assert_eq!(rocketsim_mode(ReplayGameMode::Other(7, 1)), None);
        assert_eq!(arena_mode(ReplayGameMode::Other(7, 1)), GameMode::Soccar);
    }

    #[test]
    fn mode_names_round_trip() {
        for mode in [
            ReplayGameMode::Soccar,
            ReplayGameMode::Hoops,
            ReplayGameMode::Heatseeker,
            ReplayGameMode::Snowday,
            ReplayGameMode::Dropshot,
            ReplayGameMode::Other(7, 1),
        ] {
            assert_eq!(ReplayGameMode::from_name(&mode.name()), Some(mode));
        }
        assert_eq!(ReplayGameMode::from_name("football"), None);
    }
}

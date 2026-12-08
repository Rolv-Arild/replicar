//! A replay of a game mode other than soccar is refused unless `experimental_modes` is set, and a mode whose
//! collision meshes are not loaded is an error that says so. Needs the collision meshes, which are local; skips
//! without them.

use std::path::{Path, PathBuf};

use replicar::decode::{DecodeDiagnostics, NetworkReplay, ReplayHeader};
use replicar::rocketsim::GameMode;
use replicar::{Config, Converter, Error, Meshes};
use replicar_format::ReplayGameMode;

fn meshes() -> Option<Meshes> {
    let directory: PathBuf = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../collision_meshes");
    directory
        .join("soccar")
        .is_dir()
        .then(|| Meshes::load(directory).expect("the meshes load"))
}

fn replay(mode: ReplayGameMode) -> NetworkReplay {
    NetworkReplay {
        header: ReplayHeader {
            game_type: "TAGame.Replay_Soccar_TA".to_owned(),
            game_mode: mode,
            levels: Vec::new(),
            final_scores: [None, None],
            counted_stats: Vec::new(),
        },
        frames: Vec::new(),
        diagnostics: DecodeDiagnostics::default(),
    }
}

#[test]
fn only_soccar_runs_without_the_experimental_option() {
    let Some(meshes) = meshes() else {
        eprintln!("skipped: no collision meshes");
        return;
    };
    assert_eq!(
        replicar::mode::check(ReplayGameMode::Soccar, &meshes, false).unwrap(),
        GameMode::Soccar
    );
    for mode in [
        ReplayGameMode::Hoops,
        ReplayGameMode::Heatseeker,
        ReplayGameMode::Snowday,
        ReplayGameMode::Dropshot,
        ReplayGameMode::Other(9, 9),
    ] {
        assert!(matches!(
            replicar::mode::check(mode, &meshes, false),
            Err(Error::UnsupportedMode(_))
        ));
        // The converter refuses it before any work.
        let converter = Converter::new(&meshes, Config::default());
        assert!(matches!(
            converter.convert_network(replay(mode)),
            Err(Error::UnsupportedMode(name)) if name == mode.name()
        ));
    }
}

#[test]
fn experimental_modes_need_their_meshes_and_a_mode_rocketsim_has() {
    let Some(meshes) = meshes() else {
        eprintln!("skipped: no collision meshes");
        return;
    };
    // Heatseeker and snowday share soccar's meshes.
    for (mode, rocketsim) in [
        (ReplayGameMode::Heatseeker, GameMode::Heatseeker),
        (ReplayGameMode::Snowday, GameMode::Snowday),
    ] {
        assert_eq!(
            replicar::mode::check(mode, &meshes, true).unwrap(),
            rocketsim
        );
    }
    // A pair RocketSim has no mode for is refused even then.
    assert!(matches!(
        replicar::mode::check(ReplayGameMode::Other(9, 9), &meshes, true),
        Err(Error::UnsupportedMode(_))
    ));
    // Hoops and dropshot need their own meshes: the error names the folder when they are missing.
    for (mode, rocketsim) in [
        (ReplayGameMode::Hoops, GameMode::Hoops),
        (ReplayGameMode::Dropshot, GameMode::Dropshot),
    ] {
        match replicar::mode::check(mode, &meshes, true) {
            Ok(found) => assert_eq!(found, rocketsim),
            Err(Error::Meshes(why)) => {
                assert!(!meshes.can_run(rocketsim));
                assert!(why.contains(&mode.name()), "{why}");
            }
            Err(other) => panic!("{other}"),
        }
    }
}

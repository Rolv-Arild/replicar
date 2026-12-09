//! Every game mode converts with no option. A mode whose collision meshes are not loaded is an error that says so.
//! Needs the collision meshes and the mode replays, which are local; skips without them.

use std::path::{Path, PathBuf};

use replicar::decode::{DecodeDiagnostics, NetworkReplay, ReplayHeader};
use replicar::rocketsim::GameMode;
use replicar::{Config, Converter, Error, Meshes};
use replicar_format::ReplayGameMode;

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn meshes() -> Option<Meshes> {
    let directory = root().join("collision_meshes");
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

/// The first train replay (by name) of a mode under `replays/modes/<mode>/train`.
fn train_replay(mode: ReplayGameMode) -> Option<PathBuf> {
    fn walk(directory: &Path, out: &mut Vec<PathBuf>) {
        for entry in std::fs::read_dir(directory).into_iter().flatten().flatten() {
            let path = entry.path();
            if path.is_dir() {
                walk(&path, out);
            } else if path.extension().is_some_and(|e| e == "replay") {
                out.push(path);
            }
        }
    }
    let mut found = Vec::new();
    walk(
        &root().join("replays/modes").join(mode.name()).join("train"),
        &mut found,
    );
    found.sort();
    found.into_iter().next()
}

#[test]
fn each_mode_converts_with_no_option() {
    let Some(meshes) = meshes() else {
        eprintln!("skipped: no collision meshes");
        return;
    };
    let converter = Converter::new(&meshes, Config::default());
    let mut converted = 0;
    for mode in [
        ReplayGameMode::Hoops,
        ReplayGameMode::Snowday,
        ReplayGameMode::Heatseeker,
        ReplayGameMode::Dropshot,
    ] {
        let Some(path) = train_replay(mode) else {
            eprintln!("skipped {}: no train replay", mode.name());
            continue;
        };
        if !meshes.can_run(replicar::mode::arena_mode(mode)) {
            eprintln!("skipped {}: its meshes are not loaded", mode.name());
            continue;
        }
        let bytes = std::fs::read(&path).expect("replay");
        let conversion = converter.convert(&bytes).expect("the conversion");
        assert_eq!(
            conversion.header.game_mode,
            mode.name(),
            "{}",
            path.display()
        );
        assert!(!conversion.frames.is_empty(), "{}", path.display());
        converted += 1;
    }
    eprintln!("{converted} modes converted");
}

#[test]
fn the_modes_share_soccars_meshes_or_need_their_own() {
    let Some(meshes) = meshes() else {
        eprintln!("skipped: no collision meshes");
        return;
    };
    assert_eq!(
        replicar::mode::check(ReplayGameMode::Soccar, &meshes).unwrap(),
        GameMode::Soccar
    );
    // Heatseeker and snowday share soccar's meshes.
    for (mode, rocketsim) in [
        (ReplayGameMode::Heatseeker, GameMode::Heatseeker),
        (ReplayGameMode::Snowday, GameMode::Snowday),
    ] {
        assert_eq!(replicar::mode::check(mode, &meshes).unwrap(), rocketsim);
    }
    // Hoops and dropshot need their own meshes: the error names the folder when they are missing, and the
    // converter refuses the replay before any work.
    for (mode, rocketsim) in [
        (ReplayGameMode::Hoops, GameMode::Hoops),
        (ReplayGameMode::Dropshot, GameMode::Dropshot),
    ] {
        match replicar::mode::check(mode, &meshes) {
            Ok(found) => assert_eq!(found, rocketsim),
            Err(Error::Meshes(why)) => {
                assert!(!meshes.can_run(rocketsim));
                assert!(why.contains(&mode.name()), "{why}");
                assert!(why.contains(&format!("{}/", mode.name())), "{why}");
                assert!(matches!(
                    Converter::new(&meshes, Config::default()).convert_network(replay(mode)),
                    Err(Error::Meshes(_))
                ));
            }
            Err(other) => panic!("{other}"),
        }
    }
}

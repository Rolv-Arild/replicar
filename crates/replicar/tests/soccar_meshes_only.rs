//! A directory with only `soccar/` loads without a complaint: soccar, heatseeker and snow day run, and hoops and
//! dropshot are an `Error::Meshes` that names the folder to add. Needs the collision meshes, which are local;
//! skips without them. (Its own test binary: RocketSim loads one meshes directory per process.)

use std::path::{Path, PathBuf};

use replicar::{Config, Converter, Error, Meshes};
use replicar_format::ReplayGameMode;

#[test]
fn only_soccar_meshes_run_the_modes_that_share_them() {
    let source: PathBuf =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../collision_meshes/soccar");
    if !source.is_dir() {
        eprintln!("skipped: no collision meshes");
        return;
    }
    let directory =
        std::env::temp_dir().join(format!("replicar-soccar-only-{}", std::process::id()));
    std::fs::create_dir_all(directory.join("soccar")).unwrap();
    for entry in std::fs::read_dir(&source).unwrap().flatten() {
        std::fs::copy(
            entry.path(),
            directory.join("soccar").join(entry.file_name()),
        )
        .unwrap();
    }
    let meshes = Meshes::load(&directory).expect("soccar's meshes alone load");
    for mode in [
        ReplayGameMode::Soccar,
        ReplayGameMode::Heatseeker,
        ReplayGameMode::Snowday,
    ] {
        replicar::mode::check(mode, &meshes).unwrap_or_else(|e| panic!("{}: {e}", mode.name()));
    }
    for mode in [ReplayGameMode::Hoops, ReplayGameMode::Dropshot] {
        let Err(Error::Meshes(why)) = replicar::mode::check(mode, &meshes) else {
            panic!("{} should need its own meshes", mode.name());
        };
        assert!(why.contains(&format!("{}/", mode.name())), "{why}");
        assert!(why.contains("soccar"), "{why}");
    }
    let _ = Converter::new(&meshes, Config::default());
    let _ = std::fs::remove_dir_all(&directory);
}

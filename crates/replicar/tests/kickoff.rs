//! A kickoff's rows are one consistent acceleration from rest: the cars' updates in the first frames of play are
//! placed at the ticks their speeds give them (`Simulator::release_from_updates`), so no update snaps a car two
//! ticks ahead of the simulation (before, the release was fitted to the first update alone and 12 of the 20
//! car-kickoffs of the first train replay jumped by 38 UU/s or more in one tick). Needs the collision meshes and
//! a train replay, which are local; skips without them.

use std::path::{Path, PathBuf};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

#[test]
fn a_kickoff_accelerates_without_jumps() {
    let meshes = root().join("collision_meshes");
    let train = root().join("replays/train/1v1");
    if !meshes.join("soccar").is_dir() || !train.is_dir() {
        eprintln!("skipping kickoff test: local meshes or replays missing");
        return;
    }
    let meshes = replicar::Meshes::load(&meshes).expect("meshes");
    let mut files: Vec<PathBuf> = std::fs::read_dir(&train)
        .into_iter()
        .flatten()
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|e| e == "replay"))
        .collect();
    files.sort();
    let bytes = std::fs::read(&files[0]).expect("replay");
    let converter = replicar::Converter::new(&meshes, replicar::Config::default());
    let conversion = converter.convert(&bytes).expect("conversion");
    let frames = &conversion.frames;
    let (mut kickoffs, mut jumps) = (0, 0);
    for start in 0..frames.len() {
        let Some(segment) = frames[start].segment else {
            continue;
        };
        if start > 0 && frames[start - 1].segment == Some(segment) {
            continue;
        }
        let rows = &frames[start..frames.len().min(start + 13)];
        if rows.len() < 13 || rows.iter().any(|r| r.segment != Some(segment)) {
            continue;
        }
        for player in 0..rows[0].state.cars.len() {
            let speeds: Vec<Option<f32>> = rows
                .iter()
                .map(|r| {
                    r.state.cars[player]
                        .as_ref()
                        .map(|car| glam::Vec3A::from(car.body.velocity).length())
                })
                .collect();
            if speeds.iter().any(Option::is_none) {
                continue;
            }
            kickoffs += 1;
            // A tick of throttle and boost from rest gains at most 22 UU/s.
            if speeds
                .windows(2)
                .any(|w| (w[1].unwrap() - w[0].unwrap()).abs() > 30.0)
            {
                jumps += 1;
            }
        }
    }
    assert!(kickoffs >= 10, "only {kickoffs} car-kickoffs");
    assert!(
        jumps * 10 <= kickoffs,
        "{jumps} of {kickoffs} car-kickoffs jump by over 30 UU/s in a tick of their first 12"
    );
}

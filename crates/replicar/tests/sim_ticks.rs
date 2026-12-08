//! Every row of a play segment has its own sim tick, and they increase through the whole file: nothing is
//! simulated between two segments, so a tick is taken across each pause (`Simulator::tick_across_pause`) and
//! the kickoff's release row does not repeat the previous segment's last tick. Needs the collision meshes and
//! a train replay, which are local; skips without them.

use std::path::{Path, PathBuf};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

#[test]
fn sim_ticks_increase_strictly_across_segments() {
    let meshes = root().join("collision_meshes");
    let train = root().join("replays/train/1v1");
    if !meshes.join("soccar").is_dir() || !train.is_dir() {
        eprintln!("skipping sim tick test: local meshes or replays missing");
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
    let mut previous: Option<(u64, u32)> = None;
    let mut segments = std::collections::BTreeSet::new();
    for frame in conversion.frames.iter().filter(|f| f.segment.is_some()) {
        let segment = frame.segment.unwrap();
        segments.insert(segment);
        if let Some((tick, earlier)) = previous {
            assert!(
                frame.sim_tick > tick,
                "sim tick {} of segment {segment} (frame {}) does not follow {tick} of segment {earlier}",
                frame.sim_tick,
                frame.frame,
            );
        }
        previous = Some((frame.sim_tick, segment));
    }
    assert!(segments.len() > 1, "the replay has one segment only");
}

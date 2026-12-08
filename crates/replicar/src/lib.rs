//! Rocket League replays reconstructed as RocketSim states.
//!
//! The pipeline, one module per stage (docs/v2-plan.md, section 4): decode the replay's network feed, infer
//! each update's tick, simulate the match in RocketSim between updates while the inference supplies what
//! the replay does not say, annotate the result, and write it in the replicar file format. The words used
//! here are defined in docs/glossary.md.

pub mod air;
pub mod align;
pub mod annotate;
pub mod bridge;
mod convert;
pub mod corpus;
pub mod decode;
mod diagnostics_columns;
mod error;
pub mod hitbox;
mod holds;
pub mod infer;
mod meshes;
pub mod mode;
mod network_columns;
mod resimulate;
pub mod restore;
pub mod simulate;
#[cfg(test)]
mod testkit;
pub mod update_ticks;

pub use convert::{Config, Conversion, Converter};
pub use error::Error;
pub use meshes::Meshes;
pub use replicar_format::{FrameIndex, PlayerIndex, ReplayTick, SimTick, TICKS_PER_SECOND, Team};
pub use rocketsim;

/// The RocketSim release this build simulates with: any compatible release (at least the one in `Cargo.toml`), read
/// from the build's `Cargo.lock` by `build.rs`; "unknown" when it could not be found.
pub const ROCKETSIM_VERSION: &str = env!("REPLICAR_ROCKETSIM_VERSION");

/// Parse a replay, requiring its network frames: a replay that parses only as far as its header is an
/// error, never an empty conversion.
pub fn parse(bytes: &[u8]) -> Result<boxcars::Replay, Error> {
    let replay = boxcars::ParserBuilder::new(bytes)
        .must_parse_network_data()
        .parse()?;
    if replay.network_frames.is_none() {
        return Err(Error::NoNetworkFrames);
    }
    Ok(replay)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bytes_that_are_not_a_replay_are_a_parse_error() {
        assert!(matches!(parse(b"not a replay"), Err(Error::Parse(_))));
    }
}

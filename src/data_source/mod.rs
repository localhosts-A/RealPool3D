//! Runtime data-source abstraction for table state and game write-back.
//!
//! Production uses live Poolians process memory when available and falls back
//! to a deterministic mock source when attachment fails.

pub mod game_memory;
pub mod mock;

use crate::model::{BallState, CueState, MatchPlayerState};
use game_memory::ShotPlan;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)]
pub enum DataSourceKind {
    GameMemory,
    Mock,
}

/// Common surface for reading visible table state and issuing supported actions.
pub trait DataSource {
    /// Returns the latest known ball snapshot.
    fn balls(&self) -> &[BallState];

    /// Advances or refreshes the source and returns changed balls when present.
    fn tick(&mut self, dt_seconds: f32) -> Option<Vec<BallState>>;

    /// Resets the source to its default state when supported.
    fn reset(&mut self);

    /// Returns the current cue direction and power state when available.
    fn cue_state(&self) -> Option<CueState> {
        None
    }

    /// Returns current player names, group assignment, and pocketed group balls.
    fn player_state(&self) -> Option<&MatchPlayerState> {
        None
    }

    /// Executes a physics-planned shot through the backing source when supported.
    fn auto_shoot(&mut self, _shot_plan: Option<ShotPlan>) -> Result<(), String> {
        Err("current data source does not support auto-shoot".to_string())
    }
}

pub use game_memory::{GameMemoryDataSource, GameMemoryWriteSession};
pub use mock::MockDataSource;

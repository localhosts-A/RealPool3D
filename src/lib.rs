//! Library surface for the desktop billiards assistant.
//!
//! The binary target is intentionally thin; production modules live here so
//! integration tests, coverage, and the app all exercise the same code.

#[cfg(not(coverage))]
pub mod app;
#[cfg(coverage)]
pub mod app {
    pub fn run() -> iced::Result {
        Ok(())
    }
}
pub mod canvas;
pub mod data_source;
pub mod interaction;
pub mod logging;
pub mod model;
pub mod physics;
pub mod theme;

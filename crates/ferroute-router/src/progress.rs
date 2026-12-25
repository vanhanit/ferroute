// SPDX-License-Identifier: AGPL-3.0-only
//! Progress for the person waiting: plain sentences sent as `tracing` events of one target.
//!
//! The router and the engine only say where they are; whether, where and how often it is
//! shown is up to the subscriber (the CLI prints it on stderr). It never affects a result.

/// Target of every progress event.
pub const TARGET: &str = "ferroute_progress";

/// A step is reached: worth a line of its own.
pub fn step(message: impl FnOnce() -> String) {
    if tracing::enabled!(target: TARGET, tracing::Level::INFO) {
        tracing::info!(target: TARGET, "{}", message());
    }
}

/// Detail of one of the many routings inside a step: shown when nothing else is.
pub fn detail(message: impl FnOnce() -> String) {
    if tracing::enabled!(target: TARGET, tracing::Level::TRACE) {
        tracing::trace!(target: TARGET, "{}", message());
    }
}

/// Work goes on inside a step: shown now and then.
pub fn tick(message: impl FnOnce() -> String) {
    if tracing::enabled!(target: TARGET, tracing::Level::DEBUG) {
        tracing::debug!(target: TARGET, "{}", message());
    }
}

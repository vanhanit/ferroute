// SPDX-License-Identifier: AGPL-3.0-only
//! Prints the progress events of the router and the engine ([`ferroute_router::progress`]).

use std::fmt::{Debug, Write as _};
use std::io::Write;
use std::sync::Mutex;
use std::time::{Duration, Instant};
use tracing::field::{Field, Visit};
use tracing_subscriber::layer::{Context, Layer};

/// How long nothing must have been printed before an event of this level is shown.
fn quiet_spell(level: tracing::Level) -> Duration {
    Duration::from_secs(match level {
        tracing::Level::TRACE => 30,
        tracing::Level::DEBUG => 10,
        _ => 0,
    })
}

/// Time since the run started (injected, so that tests do not wait).
type Clock = Box<dyn Fn() -> Duration + Send + Sync>;

/// Writes `[  12 s] message` lines: every step, and the rest after a quiet spell.
pub struct ProgressLayer<W> {
    clock: Clock,
    /// The sink and when it was last written to.
    sink: Mutex<(W, Option<Duration>)>,
}

impl<W: Write> ProgressLayer<W> {
    pub fn new(sink: W, clock: Clock) -> Self {
        Self { clock, sink: Mutex::new((sink, None)) }
    }

    /// Measures from now.
    pub fn started_now(sink: W) -> Self {
        let start = Instant::now();
        Self::new(sink, Box::new(move || start.elapsed()))
    }
}

struct Message(String);

impl Visit for Message {
    fn record_debug(&mut self, field: &Field, value: &dyn Debug) {
        if field.name() == "message" {
            let _ = write!(self.0, "{value:?}");
        }
    }
}

impl<S: tracing::Subscriber, W: Write + Send + 'static> Layer<S> for ProgressLayer<W> {
    fn on_event(&self, event: &tracing::Event<'_>, _: Context<'_, S>) {
        let now = (self.clock)();
        let Ok(mut sink) = self.sink.lock() else { return };
        let spell = quiet_spell(*event.metadata().level());
        if sink.1.is_some_and(|last| now.saturating_sub(last) < spell) {
            return;
        }
        let mut message = Message(String::new());
        event.record(&mut message);
        // Nobody reading stderr is no reason to stop routing.
        let _ = writeln!(sink.0, "[{:>4} s] {}", now.as_secs(), message.0);
        let _ = sink.0.flush();
        sink.1 = Some(now);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicU64, Ordering};
    use tracing_subscriber::layer::SubscriberExt;

    #[derive(Clone, Default)]
    struct Sink(Arc<Mutex<Vec<u8>>>);
    impl Write for Sink {
        fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
            self.0.lock().expect("sink").extend_from_slice(b);
            Ok(b.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn steps_always_show_and_ticks_only_after_a_quiet_spell() {
        let (sink, now) = (Sink::default(), Arc::new(AtomicU64::new(0)));
        let t = now.clone();
        let clock = Box::new(move || Duration::from_secs(t.load(Ordering::Relaxed)));
        let layer = ProgressLayer::new(sink.clone(), clock);
        tracing::subscriber::with_default(tracing_subscriber::registry().with(layer), || {
            use ferroute_router::progress::{detail, step, tick};
            step(|| "start".into());
            now.store(3, Ordering::Relaxed);
            tick(|| "too soon".into());
            step(|| "next".into());
            now.store(13, Ordering::Relaxed);
            detail(|| "too much detail".into());
            tick(|| "still at it".into());
            now.store(43, Ordering::Relaxed);
            detail(|| "net by net".into());
        });
        let text = String::from_utf8(sink.0.lock().expect("sink").clone()).expect("utf-8");
        assert_eq!(
            text,
            "[   0 s] start\n[   3 s] next\n[  13 s] still at it\n[  43 s] net by net\n"
        );
    }
}

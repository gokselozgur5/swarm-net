use std::collections::VecDeque;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum TonePriority {
    Normal = 0,
    High = 1,
    Alarm = 2,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ToneStep {
    pub freq_hz: f64,
    pub duration_ms: f64,
}

#[derive(Debug, Clone)]
pub struct BuzzerToneQueue {
    max_queue_len: usize,
    queue: VecDeque<(TonePriority, ToneStep)>,
    active: Option<(TonePriority, ToneStep, f64)>,
}

impl BuzzerToneQueue {
    pub fn new(max_queue_len: usize) -> Self {
        Self {
            max_queue_len: max_queue_len.max(1),
            queue: VecDeque::new(),
            active: None,
        }
    }

    pub fn is_valid_step(step: &ToneStep) -> bool {
        step.freq_hz.is_finite()
            && step.freq_hz >= 0.0
            && step.duration_ms.is_finite()
            && step.duration_ms > 0.0
    }

    pub fn is_valid_dt(dt_ms: f64) -> bool {
        dt_ms.is_finite() && dt_ms >= 0.0
    }
}

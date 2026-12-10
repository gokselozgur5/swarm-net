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

impl BuzzerToneQueue {
    pub fn enqueue(&mut self, priority: TonePriority, step: ToneStep) -> bool {
        if !Self::is_valid_step(&step) {
            return false;
        }
        if priority == TonePriority::Alarm {
            let preempt = self.active.map_or(true, |(p, _, _)| p < TonePriority::Alarm);
            if preempt {
                self.queue.retain(|(p, _)| *p == TonePriority::Alarm);
                self.active = Some((priority, step, step.duration_ms));
                return true;
            }
        }
        if self.active.is_none() {
            self.active = Some((priority, step, step.duration_ms));
            return true;
        }
        if self.queue.len() >= self.max_queue_len {
            return false;
        }
        self.queue.push_back((priority, step));
        true
    }

    pub fn step(&mut self, dt_ms: f64) -> Option<f64> {
        if !Self::is_valid_dt(dt_ms) {
            return self.active_freq_hz();
        }
        let mut rem_dt = dt_ms;
        while let Some((p, s, rem)) = self.active {
            if rem > rem_dt {
                self.active = Some((p, s, rem - rem_dt));
                break;
            }
            rem_dt -= rem;
            self.active = self.queue.pop_front().map(|(np, ns)| (np, ns, ns.duration_ms));
        }
        self.active_freq_hz()
    }

    pub fn active_freq_hz(&self) -> Option<f64> {
        self.active.map(|(_, s, _)| s.freq_hz)
    }

    pub fn pending_len(&self) -> usize {
        self.queue.len()
    }

    pub fn clear(&mut self) {
        self.queue.clear();
        self.active = None;
    }
}

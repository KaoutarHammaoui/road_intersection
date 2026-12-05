use crate::geometry::{Approach, CAPACITY};

pub const MIN_GREEN: f64 = 3.0;
pub const MAX_GREEN: f64 = 25.0;
pub const MIN_ALL_RED: f64 = 0.8;
pub const STARVATION_LIMIT: f64 = 12.0;
const CRITICAL_BONUS: f64 = 8.0;
const WAIT_WEIGHT: f64 = 1.0;
const HYSTERESIS: f64 = 1.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Phase {
    Green { lane: usize, t: f64 },
    AllRed { next: usize, t: f64 },
}

pub struct Controller {
    pub phase: Phase,
    wait: [f64; 4],
}

impl Default for Controller {
    fn default() -> Self {
        Self::new()
    }
}

impl Controller {
    pub fn new() -> Self {
        Controller { phase: Phase::Green { lane: Approach::North.index(), t: 0.0 }, wait: [0.0; 4] }
    }

    pub fn is_green(&self, a: Approach) -> bool {
        matches!(self.phase, Phase::Green { lane, .. } if lane == a.index())
    }

    pub fn is_all_red(&self) -> bool {
        matches!(self.phase, Phase::AllRed { .. })
    }

    pub fn is_critical(queue: usize) -> bool {
        queue + 1 >= CAPACITY
    }

    fn urgency(&self, lane: usize, queue: usize) -> f64 {
        queue as f64
            + WAIT_WEIGHT * self.wait[lane]
            + if Self::is_critical(queue) { CRITICAL_BONUS } else { 0.0 }
    }


    fn best_waiting(&self, queues: &[usize; 4], except: Option<usize>) -> Option<usize> {
        let candidates = || (0..4).filter(|&l| Some(l) != except && queues[l] > 0);
        candidates()
            .filter(|&l| self.wait[l] >= STARVATION_LIMIT)
            .max_by(|&a, &b| self.wait[a].partial_cmp(&self.wait[b]).unwrap())
            .or_else(|| {
                candidates().max_by(|&a, &b| {
                    self.urgency(a, queues[a]).partial_cmp(&self.urgency(b, queues[b])).unwrap()
                })
            })
    }

    pub fn update(&mut self, dt: f64, queues: [usize; 4], box_clear: bool) {
        for l in 0..4 {
            let green = matches!(self.phase, Phase::Green { lane, .. } if lane == l);
            if green || queues[l] == 0 {
                self.wait[l] = 0.0;
            } else {
                self.wait[l] += dt;
            }
        }

        match self.phase {
            Phase::Green { lane, t } => {
                let t = t + dt;
                self.phase = Phase::Green { lane, t };
                if t < MIN_GREEN {
                    return;
                }
                if let Some(other) = self.best_waiting(&queues, Some(lane)) {
                    let cur_empty = queues[lane] == 0;
                    let overdue = t >= MAX_GREEN;
                    let starved = self.wait[other] >= STARVATION_LIMIT;
                    let more_urgent =
                        self.urgency(other, queues[other]) > self.urgency(lane, queues[lane]) + HYSTERESIS;
                    if cur_empty || overdue || starved || more_urgent {
                        self.phase = Phase::AllRed { next: other, t: 0.0 };
                    }
                }
            }
            Phase::AllRed { next, t } => {
                let t = t + dt;
                self.phase = Phase::AllRed { next, t };
                if t >= MIN_ALL_RED && box_clear {
                    let lane = if queues[next] > 0 { next } else { self.best_waiting(&queues, None).unwrap_or(next) };
                    self.phase = Phase::Green { lane, t: 0.0 };
                }
            }
        }
    }
}
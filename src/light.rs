use crate::geometry::{Direction, CAPACITY};

pub const MIN_GREEN_DURATION: f64 = 3.0;
pub const MAX_GREEN_DURATION: f64 = 25.0;
pub const MIN_ALL_RED_DURATION: f64 = 0.8;
pub const MAX_WAIT_BEFORE_PRIORITY: f64 = 12.0;
const CRITICAL_BONUS: f64 = 8.0;
const WAIT_WEIGHT: f64 = 1.0;
const URGENCY_SWITCH_THRESHOLD: f64 = 1.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Phase {
    Green { current_lane: usize, elapsed_time: f64 },
    AllRed { next_lane: usize, elapsed_time: f64 },
}

pub struct TrafficController {
    pub phase: Phase,
    waiting_times: [f64; 4],
}

impl Default for TrafficController {
    fn default() -> Self {
        Self::new()
    }
}

impl TrafficController {
    pub fn new() -> Self {
        TrafficController { phase: Phase::Green { current_lane: Direction::North.index(), elapsed_time: 0.0 }, waiting_times: [0.0; 4] }
    }

    pub fn is_green(&self, a: Direction) -> bool {
        matches!(self.phase, Phase::Green { current_lane, .. } if current_lane == a.index())
    }

    pub fn is_all_red(&self) -> bool {
        matches!(self.phase, Phase::AllRed { .. })
    }

    pub fn is_critical(queue: usize) -> bool {
        queue + 1 >= CAPACITY
    }

    fn urgency(&self, current_lane: usize, queue: usize) -> f64 {
        queue as f64
            + WAIT_WEIGHT * self.waiting_times[current_lane]
            + if Self::is_critical(queue) { CRITICAL_BONUS } else { 0.0 }
    }


    fn best_waiting(&self, vehicles_waiting: &[usize; 4], except: Option<usize>) -> Option<usize> {
        let candidates = || (0..4).filter(|&l| Some(l) != except && vehicles_waiting[l] > 0);
        candidates()
            .filter(|&l| self.waiting_times[l] >= MAX_WAIT_BEFORE_PRIORITY)
            .max_by(|&a, &b| self.waiting_times[a].partial_cmp(&self.waiting_times[b]).unwrap())
            .or_else(|| {
                candidates().max_by(|&a, &b| {
                    self.urgency(a, vehicles_waiting[a]).partial_cmp(&self.urgency(b, vehicles_waiting[b])).unwrap()
                })
            })
    }

    pub fn update(&mut self, dt: f64, vehicles_waiting: [usize; 4], box_clear: bool) {
        for l in 0..4 {
            let green = matches!(self.phase, Phase::Green { current_lane, .. } if current_lane == l);
            if green || vehicles_waiting[l] == 0 {
                self.waiting_times[l] = 0.0;
            } else {
                self.waiting_times[l] += dt;
            }
        }

        match self.phase {
            Phase::Green { current_lane, elapsed_time } => {
                let elapsed_time = elapsed_time + dt;
                self.phase = Phase::Green { current_lane, elapsed_time };
                if elapsed_time < MIN_GREEN_DURATION {
                    return;
                }
                if let Some(other) = self.best_waiting(&vehicles_waiting, Some(current_lane)) {
                    let cur_empty = vehicles_waiting[current_lane] == 0;
                    let overdue = elapsed_time >= MAX_GREEN_DURATION;
                    let starved = self.waiting_times[other] >= MAX_WAIT_BEFORE_PRIORITY;
                    let more_urgent =
                        self.urgency(other, vehicles_waiting[other]) > self.urgency(current_lane, vehicles_waiting[current_lane]) + URGENCY_SWITCH_THRESHOLD;
                    if cur_empty || overdue || starved || more_urgent {
                        self.phase = Phase::AllRed { next_lane: other, elapsed_time: 0.0 };
                    }
                }
            }
            Phase::AllRed { next_lane, elapsed_time } => {
                let elapsed_time = elapsed_time + dt;
                self.phase = Phase::AllRed { next_lane, elapsed_time };
                if elapsed_time >= MIN_ALL_RED_DURATION && box_clear {
                    let current_lane = if vehicles_waiting[next_lane] > 0 { next_lane } else { self.best_waiting(&vehicles_waiting, None).unwrap_or(next_lane) };
                    self.phase = Phase::Green { current_lane, elapsed_time: 0.0 };
                }
            }
        }
    }
}
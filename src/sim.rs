use crate::geometry::*;
use crate::light::Controller;
use crate::rng::Rng;

#[derive(Clone, Debug)]
pub struct Vehicle {
    pub id: u32,
    pub approach: Approach,
    pub route: Route,
    pub path: Path,
    pub s: f64,
}

impl Vehicle {
    const HALF: f64 = VEH_LEN / 2.0;
    const EPS: f64 = 1e-6;

    pub fn front(&self) -> f64 {
        self.s + Self::HALF
    }
    pub fn rear(&self) -> f64 {
        self.s - Self::HALF
    }
    pub fn before_stop_line(&self) -> bool {
        self.front() <= self.path.stop_s() + Self::EPS
    }
    pub fn in_box(&self) -> bool {
        !self.before_stop_line() && self.rear() < self.path.box_exit_s()
    }
    pub fn pose(&self) -> Pose {
        self.path.pose(self.s)
    }
}

pub struct Sim {
    pub vehicles: Vec<Vehicle>,
    pub controller: Controller,
    pub time: f64,
    pub spawned: u64,
    pub passed: u64,
    rng: Rng,
    next_id: u32,
}

impl Sim {
    pub fn new(seed: u64) -> Self {
        Sim {
            vehicles: Vec::new(),
            controller: Controller::new(),
            time: 0.0,
            spawned: 0,
            passed: 0,
            rng: Rng::new(seed),
            next_id: 0,
        }
    }
    pub fn queue_len(&self, a: Approach) -> usize {
        self.vehicles
            .iter()
            .filter(|v| v.approach == a && v.before_stop_line())
            .count()
    }

    pub fn queues(&self) -> [usize; 4] {
        let mut q = [0; 4];
        for a in Approach::ALL {
            q[a.index()] = self.queue_len(a);
        }
        q
    }

    pub fn box_clear(&self) -> bool {
        !self.vehicles.iter().any(|v| v.in_box())
    }
    pub fn try_spawn(&mut self, a: Approach) -> bool {
        if self.queue_len(a) >= CAPACITY {
            return false;
        }
        let min_gap = VEH_LEN + SAFETY_GAP;
        if self
            .vehicles
            .iter()
            .any(|v| v.approach == a && v.s < SPAWN_S + min_gap)
        {
            return false;
        }
        let route = Route::ALL[self.rng.below(3)];
        self.vehicles.push(Vehicle {
            id: self.next_id,
            approach: a,
            route,
            path: Path::new(a, route),
            s: SPAWN_S,
        });
        self.next_id += 1;
        self.spawned += 1;
        true
    }
    pub fn try_spawn_random(&mut self) -> bool {
        let start = self.rng.below(4);
        (0..4).any(|k| self.try_spawn(Approach::ALL[(start + k) % 4]))
    }

    pub fn step(&mut self, dt: f64) {
        let queues = self.queues();
        let clear = self.box_clear();
        self.controller.update(dt, queues, clear);

        for a in Approach::ALL {
            let green = self.controller.is_green(a);
            let mut idx: Vec<usize> = (0..self.vehicles.len())
                .filter(|&i| self.vehicles[i].approach == a)
                .collect();
            idx.sort_by(|&x, &y| self.vehicles[y].s.partial_cmp(&self.vehicles[x].s).unwrap());

            let mut leader: Option<f64> = None;
            for i in idx {
                let v = &mut self.vehicles[i];
                let mut limit = f64::INFINITY;
                if let Some(ls) = leader {
                    limit = limit.min(ls - (VEH_LEN + SAFETY_GAP));
                }
                if !green && v.before_stop_line() {
                    limit = limit.min(v.path.stop_s() - VEH_LEN / 2.0);
                }
                v.s = (v.s + SPEED * dt).min(limit).max(v.s);
                leader = Some(v.s);
            }
        }

        let before = self.vehicles.len();
        self.vehicles
            .retain(|v| v.s < v.path.total() + VEH_LEN / 2.0);
        self.passed += (before - self.vehicles.len()) as u64;
        self.time += dt;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 1.0 / 60.0;

    #[test]
    fn capacity_matches_formula() {
        assert_eq!(
            CAPACITY,
            ((APPROACH_LEN - SPAWN_S) / (VEH_LEN + SAFETY_GAP)).floor() as usize
        );
        assert_eq!(CAPACITY, 6);
    }

    #[test]
    fn paths_are_continuous_and_land_in_the_right_lane() {
        for a in Approach::ALL {
            for r in Route::ALL {
                let p = Path::new(a, r);
                let mut prev = p.pose(0.0);
                let mut s = 0.5;
                while s < p.total() {
                    let cur = p.pose(s);
                    let step = ((cur.x - prev.x).powi(2) + (cur.y - prev.y).powi(2)).sqrt();
                    assert!(step < 1.0, "{a:?} {r:?}: jump {step} at s={s}");
                    prev = cur;
                    s += 0.5;
                }
                let e = p.pose(p.total());
                assert!(
                    e.x.abs() < 1.0
                        || (e.x - WORLD).abs() < 1.0
                        || e.y.abs() < 1.0
                        || (e.y - WORLD).abs() < 1.0
                );
            }
        }
    }

    #[test]
    fn spawn_is_rate_limited() {
        let mut sim = Sim::new(1);
        assert!(sim.try_spawn(Approach::North));
        assert!(
            !sim.try_spawn(Approach::North),
            "second car at the same spot must be refused"
        );
        assert!(sim.try_spawn(Approach::South));
    }

    #[test]
    fn lane_never_exceeds_capacity() {
        let mut sim = Sim::new(7);
        for _ in 0..60 * 60 {
            sim.try_spawn(Approach::East);
            sim.step(DT);
            assert!(sim.queue_len(Approach::East) <= CAPACITY);
        }
    }
    #[test]
    fn randomized_stress_is_safe() {
        for seed in [1u64, 2, 3, 42, 2024] {
            let mut sim = Sim::new(seed);
            let mut chaos = Rng::new(seed * 77 + 5);
            let mut max_wait_frames = [0u32; 4];
            let mut last_progress = [0.0f64; 4];

            for frame in 0..60 * 60 * 6 {
                if chaos.below(4) == 0 {
                    sim.try_spawn(Approach::ALL[chaos.below(4)]);
                }
                if chaos.below(60) == 0 {
                    sim.try_spawn_random();
                }

                let prev: Vec<(u32, f64)> =
                    sim.vehicles.iter().map(|v| (v.id, v.front())).collect();
                sim.step(DT);
                for v in &sim.vehicles {
                    if let Some(&(_, pf)) = prev.iter().find(|(id, _)| *id == v.id) {
                        let stop = v.path.stop_s();
                        if pf <= stop + 1e-6 && v.front() > stop + 1e-6 {
                            assert!(
                                sim.controller.is_green(v.approach),
                                "seed {seed}: red light run"
                            );
                        }
                    }
                }
                let mut in_box = std::collections::HashSet::new();
                for v in sim.vehicles.iter().filter(|v| v.in_box()) {
                    in_box.insert(v.approach);
                }
                assert!(
                    in_box.len() <= 1,
                    "seed {seed}: cross traffic in the box at frame {frame}"
                );
                for a in Approach::ALL {
                    assert!(
                        sim.queue_len(a) <= CAPACITY,
                        "seed {seed}: capacity exceeded"
                    );
                }
                if frame % 2 == 0 {
                    let poses: Vec<_> = sim.vehicles.iter().map(|v| v.pose()).collect();
                    for i in 0..poses.len() {
                        for j in i + 1..poses.len() {
                            assert!(
                                !rects_overlap(poses[i], poses[j], 0.5),
                                "seed {seed}: collision between {:?}/{:?} and {:?}/{:?} at t={:.2}",
                                sim.vehicles[i].approach,
                                sim.vehicles[i].route,
                                sim.vehicles[j].approach,
                                sim.vehicles[j].route,
                                sim.time
                            );
                        }
                    }
                }
                for a in Approach::ALL {
                    let i = a.index();
                    if sim.queue_len(a) == 0 || sim.controller.is_green(a) {
                        last_progress[i] = sim.time;
                    }
                    let waited = ((sim.time - last_progress[i]) / DT) as u32;
                    max_wait_frames[i] = max_wait_frames[i].max(waited);
                }
            }
            for w in max_wait_frames {
                assert!(
                    (w as f64) * DT < 90.0,
                    "seed {seed}: a lane waited {:.1}s",
                    w as f64 * DT
                );
            }
            assert!(
                sim.passed > 200,
                "seed {seed}: traffic is not flowing ({} passed)",
                sim.passed
            );
        }
    }

    #[test]
    fn single_car_is_not_kept_waiting_forever() {
        let mut sim = Sim::new(3);
        assert!(sim.try_spawn(Approach::West));
        for _ in 0..60 * 20 {
            sim.step(DT);
        }
        assert_eq!(sim.passed, 1, "lone car must cross the junction");
    }
}

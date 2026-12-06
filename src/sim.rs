use macroquad::rand;
use crate::geometry::*;
use crate::light::TrafficController;

#[derive(Clone, Debug)]
pub struct Vehicle {
    pub id: u32,
    pub approach: Direction,
    pub route: TurnDirection,
    pub path: VehiclePath,
    pub s: f64,
}

impl Vehicle {
    const HALF: f64 = VEHICLE_LENGTH / 2.0;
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
    pub fn pose(&self) -> VehiclePose {
        self.path.pose(self.s)
    }
}

pub struct Sim {
    pub vehicles: Vec<Vehicle>,
    pub controller: TrafficController,
    pub time: f64,
    pub spawned: u64,
    pub passed: u64,
    next_id: u32,
}

impl Default for Sim {
    fn default() -> Self {
        Self::new()
    }
}

impl Sim {
    pub fn new() -> Self {
        Sim {
            vehicles: Vec::new(),
            controller: TrafficController::new(),
            time: 0.0,
            spawned: 0,
            passed: 0,
            next_id: 0,
        }
    }
    pub fn queue_len(&self, a: Direction) -> usize {
        self.vehicles
            .iter()
            .filter(|v| v.approach == a && v.before_stop_line())
            .count()
    }

    pub fn vehicles_waiting(&self) -> [usize; 4] {
        let mut q = [0; 4];
        for a in Direction::ALL {
            q[a.index()] = self.queue_len(a);
        }
        q
    }

    pub fn box_clear(&self) -> bool {
        !self.vehicles.iter().any(|v| v.in_box())
    }
    pub fn try_spawn(&mut self, a: Direction) -> bool {
        if self.queue_len(a) >= CAPACITY {
            return false;
        }
        let min_gap = VEHICLE_LENGTH + SAFETY_GAP;
        if self
            .vehicles
            .iter()
            .any(|v| v.approach == a && v.s < SPAWN_POSITION + min_gap)
        {
            return false;
        }
        let route = TurnDirection::ALL[rand::gen_range(0, TurnDirection::ALL.len())];
        self.vehicles.push(Vehicle {
            id: self.next_id,
            approach: a,
            route,
            path: VehiclePath::new(a, route),
            s: SPAWN_POSITION,
        });
        self.next_id += 1;
        self.spawned += 1;
        true
    }
    pub fn try_spawn_random(&mut self) -> bool {
        let spawn_point = rand::gen_range(0, Direction::ALL.len());
        (0..4).any(|k| self.try_spawn(Direction::ALL[(spawn_point + k) % 4]))
    }

    pub fn step(&mut self, dt: f64) {
        let vehicles_waiting = self.vehicles_waiting();
        let clear = self.box_clear();
        self.controller.update(dt, vehicles_waiting, clear);

        for a in Direction::ALL {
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
                    limit = limit.min(ls - (VEHICLE_LENGTH + SAFETY_GAP));
                }
                if !green && v.before_stop_line() {
                    limit = limit.min(v.path.stop_s() - VEHICLE_LENGTH / 2.0);
                }
                v.s = (v.s + SPEED * dt).min(limit).max(v.s);
                leader = Some(v.s);
            }
        }

        let before = self.vehicles.len();
        self.vehicles
            .retain(|v| v.s < v.path.total() + VEHICLE_LENGTH / 2.0);
        self.passed += (before - self.vehicles.len()) as u64;
        self.time += dt;
    }
}
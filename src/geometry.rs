use std::f64::consts::{FRAC_PI_2, PI};
pub const WINDOW_SIZE: f64 = 900.0;
pub const WINDOW_CENTER: f64 = WINDOW_SIZE / 2.0;
pub const LANE_WIDTH: f64 = 50.0;
pub const ROAD_HALF_WIDTH: f64 = LANE_WIDTH;
pub const INTERSECTION_MIN: f64 = WINDOW_CENTER - ROAD_HALF_WIDTH;
pub const INTERSECTION_MAX: f64 = WINDOW_CENTER + ROAD_HALF_WIDTH;
pub const VEHICLE_LENGTH: f64 = 40.0;
pub const VEHICLE_WIDTH: f64 = 22.0;
pub const SAFETY_GAP: f64 = 15.0;
pub const SPEED: f64 = 140.0;
pub const APPROACH_LEN: f64 = WINDOW_CENTER - ROAD_HALF_WIDTH;
pub const SPAWN_POSITION: f64 = VEHICLE_LENGTH / 2.0;
pub const LANE_LENGTH: f64 = APPROACH_LEN - SPAWN_POSITION;
pub const CAPACITY: usize = (LANE_LENGTH / (VEHICLE_LENGTH + SAFETY_GAP)) as usize;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct V2 {
    pub x: f64,
    pub y: f64,
}

impl V2 {
    pub const fn new(x: f64, y: f64) -> Self {
        V2 { x, y }
    }
    fn add(self, o: V2) -> V2 {
        V2::new(self.x + o.x, self.y + o.y)
    }
    fn sub(self, o: V2) -> V2 {
        V2::new(self.x - o.x, self.y - o.y)
    }
    fn mul(self, k: f64) -> V2 {
        V2::new(self.x * k, self.y * k)
    }
    fn right(self) -> V2 {
        V2::new(-self.y, self.x)
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Direction {
    North,
    South,
    East,
    West,
}

impl Direction {
    pub const ALL: [Direction; 4] = [
        Direction::North,
        Direction::South,
        Direction::East,
        Direction::West,
    ];

    pub fn index(self) -> usize {
        match self {
            Direction::North => 0,
            Direction::South => 1,
            Direction::East => 2,
            Direction::West => 3,
        }
    }
    fn heading(self) -> V2 {
        match self {
            Direction::North => V2::new(0.0, 1.0),
            Direction::South => V2::new(0.0, -1.0),
            Direction::West => V2::new(1.0, 0.0),
            Direction::East => V2::new(-1.0, 0.0),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TurnDirection {
    Left,
    Straight,
    Right,
}

impl TurnDirection {
    pub const ALL: [TurnDirection; 3] = [TurnDirection::Left, TurnDirection::Straight, TurnDirection::Right];
    pub fn color(self) -> (u8, u8, u8) {
        match self {
            TurnDirection::Right => (255, 200, 0),
            TurnDirection::Straight => (0, 170, 255),
            TurnDirection::Left => (225, 70, 205),
        }
    }

    pub fn color_name(self) -> &'static str {
        match self {
            TurnDirection::Right => "yellow",
            TurnDirection::Straight => "blue",
            TurnDirection::Left => "magenta",
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct VehiclePose {
    pub x: f64,
    pub y: f64,
    pub angle: f64,
}
#[derive(Clone, Copy, Debug)]
pub struct VehiclePath {
    spawn_point: V2,
    incoming_direction: V2,
    outgoing_direction: V2,
    intersection_exit_point: V2,
    arc: Option<Arc>,
    pub intersection_path_length: f64,
}

#[derive(Clone, Copy, Debug)]
struct Arc {
    center: V2,
    radius: f64,
    start_angle: f64,
    delta: f64,
}

fn wrap_angle(mut a: f64) -> f64 {
    while a > PI {
        a -= 2.0 * PI;
    }
    while a <= -PI {
        a += 2.0 * PI;
    }
    a
}

impl VehiclePath {
    pub fn new(approach: Direction, route: TurnDirection) -> VehiclePath {
        let c = V2::new(WINDOW_CENTER, WINDOW_CENTER);
        let d = approach.heading();
        let r = d.right();
        let lane_off = LANE_WIDTH / 2.0;
        let spawn_point = c.add(r.mul(lane_off)).sub(d.mul(WINDOW_CENTER));
        let entry = spawn_point.add(d.mul(APPROACH_LEN));

        match route {
            TurnDirection::Straight => VehiclePath {
                spawn_point,
                incoming_direction: d,
                outgoing_direction: d,
                intersection_exit_point: entry.add(d.mul(2.0 * ROAD_HALF_WIDTH)),
                arc: None,
                intersection_path_length: 2.0 * ROAD_HALF_WIDTH,
            },
            TurnDirection::Right | TurnDirection::Left => {
                let (outgoing_direction, center, radius) = if route == TurnDirection::Right {
                    (r, entry.add(r.mul(lane_off)), lane_off)
                } else {
                    let rad = 3.0 * lane_off;
                    (r.mul(-1.0), entry.sub(r.mul(rad)), rad)
                };
                let intersection_exit_point = c.add(outgoing_direction.right().mul(lane_off)).add(outgoing_direction.mul(ROAD_HALF_WIDTH));
                let v0 = entry.sub(center);
                let v1 = intersection_exit_point.sub(center);
                let start_angle = v0.y.atan2(v0.x);
                let a1 = v1.y.atan2(v1.x);
                let delta = wrap_angle(a1 - start_angle);
                debug_assert!((delta.abs() - FRAC_PI_2).abs() < 1e-6);
                VehiclePath {
                    spawn_point,
                    incoming_direction: d,
                    outgoing_direction,
                    intersection_exit_point,
                    arc: Some(Arc {
                        center,
                        radius,
                        start_angle,
                        delta,
                    }),
                    intersection_path_length: radius * FRAC_PI_2,
                }
            }
        }
    }
    pub fn stop_s(&self) -> f64 {
        APPROACH_LEN
    }
    pub fn box_exit_s(&self) -> f64 {
        APPROACH_LEN + self.intersection_path_length
    }
    pub fn total(&self) -> f64 {
        self.box_exit_s() + APPROACH_LEN
    }

    pub fn pose(&self, s: f64) -> VehiclePose {
        if s <= APPROACH_LEN {
            let p = self.spawn_point.add(self.incoming_direction.mul(s));
            return VehiclePose {
                x: p.x,
                y: p.y,
                angle: self.incoming_direction.y.atan2(self.incoming_direction.x),
            };
        }
        if s < self.box_exit_s() {
            if let Some(a) = self.arc {
                let elapsed_time = (s - APPROACH_LEN) / self.intersection_path_length;
                let th = a.start_angle + a.delta * elapsed_time;
                let p = V2::new(
                    a.center.x + a.radius * th.cos(),
                    a.center.y + a.radius * th.sin(),
                );
                let angle = th + if a.delta > 0.0 { FRAC_PI_2 } else { -FRAC_PI_2 };
                return VehiclePose {
                    x: p.x,
                    y: p.y,
                    angle: wrap_angle(angle),
                };
            }
            let p = self.spawn_point.add(self.incoming_direction.mul(s));
            return VehiclePose {
                x: p.x,
                y: p.y,
                angle: self.incoming_direction.y.atan2(self.incoming_direction.x),
            };
        }
        let p = self.intersection_exit_point.add(self.outgoing_direction.mul(s - self.box_exit_s()));
        VehiclePose {
            x: p.x,
            y: p.y,
            angle: self.outgoing_direction.y.atan2(self.outgoing_direction.x),
        }
    }
    pub fn stop_point(&self) -> (f64, f64) {
        let p = self.spawn_point.add(self.incoming_direction.mul(APPROACH_LEN));
        (p.x, p.y)
    }
}
pub fn vehicle_corners(p: VehiclePose) -> [(f64, f64); 4] {
    let (c, s) = (p.angle.cos(), p.angle.sin());
    let (hl, hw) = (VEHICLE_LENGTH / 2.0, VEHICLE_WIDTH / 2.0);
    let mut out = [(0.0, 0.0); 4];
    for (i, (lx, ly)) in [(hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)]
        .iter()
        .enumerate()
    {
        out[i] = (p.x + lx * c - ly * s, p.y + lx * s + ly * c);
    }
    out
}
pub fn rects_overlap(a: VehiclePose, b: VehiclePose, shrink: f64) -> bool {
    let ca = vehicle_corners(a);
    let cb = vehicle_corners(b);
    for pose in [a, b] {
        let axes = [
            (pose.angle.cos(), pose.angle.sin()),
            (-pose.angle.sin(), pose.angle.cos()),
        ];
        for (ax, ay) in axes {
            let proj = |cs: &[(f64, f64); 4]| {
                let mut mn = f64::MAX;
                let mut mx = f64::MIN;
                for (x, y) in cs {
                    let v = x * ax + y * ay;
                    mn = mn.min(v);
                    mx = mx.max(v);
                }
                (mn, mx)
            };
            let (start_angle, a1) = proj(&ca);
            let (b0, b1) = proj(&cb);
            if a1 - shrink <= b0 || b1 - shrink <= start_angle {
                return false;
            }
        }
    }
    true
}

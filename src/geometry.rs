use std::f64::consts::{FRAC_PI_2, PI};
pub const WORLD: f64 = 900.0;
pub const CENTER: f64 = WORLD / 2.0;
pub const LANE_W: f64 = 50.0;
pub const ROAD_HALF: f64 = LANE_W;
pub const BOX_MIN: f64 = CENTER - ROAD_HALF;
pub const BOX_MAX: f64 = CENTER + ROAD_HALF;
pub const VEH_LEN: f64 = 40.0;
pub const VEH_WID: f64 = 22.0;
pub const SAFETY_GAP: f64 = 15.0;
pub const SPEED: f64 = 140.0;
pub const APPROACH_LEN: f64 = CENTER - ROAD_HALF;
pub const SPAWN_S: f64 = VEH_LEN / 2.0;
pub const LANE_LENGTH: f64 = APPROACH_LEN - SPAWN_S;
pub const CAPACITY: usize = (LANE_LENGTH / (VEH_LEN + SAFETY_GAP)) as usize;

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
pub enum Approach {
    North,
    South,
    East,
    West,
}

impl Approach {
    pub const ALL: [Approach; 4] = [
        Approach::North,
        Approach::South,
        Approach::East,
        Approach::West,
    ];

    pub fn index(self) -> usize {
        match self {
            Approach::North => 0,
            Approach::South => 1,
            Approach::East => 2,
            Approach::West => 3,
        }
    }
    fn heading(self) -> V2 {
        match self {
            Approach::North => V2::new(0.0, 1.0),
            Approach::South => V2::new(0.0, -1.0),
            Approach::West => V2::new(1.0, 0.0),
            Approach::East => V2::new(-1.0, 0.0),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Route {
    Left,
    Straight,
    Right,
}

impl Route {
    pub const ALL: [Route; 3] = [Route::Left, Route::Straight, Route::Right];
    pub fn color(self) -> (u8, u8, u8) {
        match self {
            Route::Right => (255, 200, 0),
            Route::Straight => (0, 170, 255),
            Route::Left => (225, 70, 205),
        }
    }

    pub fn color_name(self) -> &'static str {
        match self {
            Route::Right => "yellow",
            Route::Straight => "blue",
            Route::Left => "magenta",
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub angle: f64,
}
#[derive(Clone, Copy, Debug)]
pub struct Path {
    start: V2,
    d_in: V2,
    d_out: V2,
    exit_point: V2,
    arc: Option<Arc>,
    pub box_len: f64,
}

#[derive(Clone, Copy, Debug)]
struct Arc {
    center: V2,
    radius: f64,
    a0: f64,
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

impl Path {
    pub fn new(approach: Approach, route: Route) -> Path {
        let c = V2::new(CENTER, CENTER);
        let d = approach.heading();
        let r = d.right();
        let lane_off = LANE_W / 2.0;
        let start = c.add(r.mul(lane_off)).sub(d.mul(CENTER));
        let entry = start.add(d.mul(APPROACH_LEN));

        match route {
            Route::Straight => Path {
                start,
                d_in: d,
                d_out: d,
                exit_point: entry.add(d.mul(2.0 * ROAD_HALF)),
                arc: None,
                box_len: 2.0 * ROAD_HALF,
            },
            Route::Right | Route::Left => {
                let (d_out, center, radius) = if route == Route::Right {
                    (r, entry.add(r.mul(lane_off)), lane_off)
                } else {
                    let rad = 3.0 * lane_off;
                    (r.mul(-1.0), entry.sub(r.mul(rad)), rad)
                };
                let exit_point = c.add(d_out.right().mul(lane_off)).add(d_out.mul(ROAD_HALF));
                let v0 = entry.sub(center);
                let v1 = exit_point.sub(center);
                let a0 = v0.y.atan2(v0.x);
                let a1 = v1.y.atan2(v1.x);
                let delta = wrap_angle(a1 - a0);
                debug_assert!((delta.abs() - FRAC_PI_2).abs() < 1e-6);
                Path {
                    start,
                    d_in: d,
                    d_out,
                    exit_point,
                    arc: Some(Arc {
                        center,
                        radius,
                        a0,
                        delta,
                    }),
                    box_len: radius * FRAC_PI_2,
                }
            }
        }
    }
    pub fn stop_s(&self) -> f64 {
        APPROACH_LEN
    }
    pub fn box_exit_s(&self) -> f64 {
        APPROACH_LEN + self.box_len
    }
    pub fn total(&self) -> f64 {
        self.box_exit_s() + APPROACH_LEN
    }

    pub fn pose(&self, s: f64) -> Pose {
        if s <= APPROACH_LEN {
            let p = self.start.add(self.d_in.mul(s));
            return Pose {
                x: p.x,
                y: p.y,
                angle: self.d_in.y.atan2(self.d_in.x),
            };
        }
        if s < self.box_exit_s() {
            if let Some(a) = self.arc {
                let t = (s - APPROACH_LEN) / self.box_len;
                let th = a.a0 + a.delta * t;
                let p = V2::new(
                    a.center.x + a.radius * th.cos(),
                    a.center.y + a.radius * th.sin(),
                );
                let angle = th + if a.delta > 0.0 { FRAC_PI_2 } else { -FRAC_PI_2 };
                return Pose {
                    x: p.x,
                    y: p.y,
                    angle: wrap_angle(angle),
                };
            }
            let p = self.start.add(self.d_in.mul(s));
            return Pose {
                x: p.x,
                y: p.y,
                angle: self.d_in.y.atan2(self.d_in.x),
            };
        }
        let p = self.exit_point.add(self.d_out.mul(s - self.box_exit_s()));
        Pose {
            x: p.x,
            y: p.y,
            angle: self.d_out.y.atan2(self.d_out.x),
        }
    }
    pub fn stop_point(&self) -> (f64, f64) {
        let p = self.start.add(self.d_in.mul(APPROACH_LEN));
        (p.x, p.y)
    }
}
pub fn corners(p: Pose) -> [(f64, f64); 4] {
    let (c, s) = (p.angle.cos(), p.angle.sin());
    let (hl, hw) = (VEH_LEN / 2.0, VEH_WID / 2.0);
    let mut out = [(0.0, 0.0); 4];
    for (i, (lx, ly)) in [(hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)]
        .iter()
        .enumerate()
    {
        out[i] = (p.x + lx * c - ly * s, p.y + lx * s + ly * c);
    }
    out
}
pub fn rects_overlap(a: Pose, b: Pose, shrink: f64) -> bool {
    let ca = corners(a);
    let cb = corners(b);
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
            let (a0, a1) = proj(&ca);
            let (b0, b1) = proj(&cb);
            if a1 - shrink <= b0 || b1 - shrink <= a0 {
                return false;
            }
        }
    }
    true
}

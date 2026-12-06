use macroquad::prelude::*;
use road_intersection::geometry::*;
use road_intersection::light::TrafficController;
use road_intersection::sim::Sim;

const GRASS: Color = Color::new(0.227, 0.439, 0.243, 1.0);
const ASPHALT: Color = Color::new(0.243, 0.251, 0.275, 1.0);
const LINE_WHITE: Color = Color::new(0.92, 0.92, 0.92, 1.0);
const LINE_YELLOW: Color = Color::new(0.91, 0.78, 0.2, 1.0);

fn rgb(c: (u8, u8, u8)) -> Color {
    Color::from_rgba(c.0, c.1, c.2, 255)
}

fn rect(x: f64, y: f64, w: f64, h: f64, col: Color) {
    draw_rectangle(x as f32, y as f32, w as f32, h as f32, col);
}
fn rot_rect(cx: f64, cy: f64, ang: f64, lx: f64, ly: f64, w: f64, h: f64, col: Color) {
    let (s, c) = ang.sin_cos();
    let pt = |u: f64, v: f64| {
        let (x, y) = (lx + u, ly + v);
        vec2((cx + x * c - y * s) as f32, (cy + x * s + y * c) as f32)
    };
    let (a, b, cc, d) = (pt(0.0, 0.0), pt(w, 0.0), pt(w, h), pt(0.0, h));
    draw_triangle(a, b, cc, col);
    draw_triangle(a, cc, d, col);
}

fn draw_roads() {
    clear_background(GRASS);
    rect(INTERSECTION_MIN, 0.0, 2.0 * ROAD_HALF_WIDTH, WINDOW_SIZE, ASPHALT);
    rect(0.0, INTERSECTION_MIN, WINDOW_SIZE, 2.0 * ROAD_HALF_WIDTH, ASPHALT);
    for &x in &[INTERSECTION_MIN - 1.0, INTERSECTION_MAX] {
        rect(x, 0.0, 2.0, INTERSECTION_MIN, LINE_WHITE);
        rect(x, INTERSECTION_MAX, 2.0, WINDOW_SIZE - INTERSECTION_MAX, LINE_WHITE);
    }
    for &y in &[INTERSECTION_MIN - 1.0, INTERSECTION_MAX] {
        rect(0.0, y, INTERSECTION_MIN, 2.0, LINE_WHITE);
        rect(INTERSECTION_MAX, y, WINDOW_SIZE - INTERSECTION_MAX, 2.0, LINE_WHITE);
    }
    let (dash, gap) = (22.0, 16.0);
    let mut p = 0.0;
    while p < INTERSECTION_MIN - dash {
        rect(WINDOW_CENTER - 1.0, p, 2.0, dash, LINE_YELLOW);
        rect(p, WINDOW_CENTER - 1.0, dash, 2.0, LINE_YELLOW);
        let q = INTERSECTION_MAX + 6.0 + p;
        rect(WINDOW_CENTER - 1.0, q, 2.0, dash, LINE_YELLOW);
        rect(q, WINDOW_CENTER - 1.0, dash, 2.0, LINE_YELLOW);
        p += dash + gap;
    }
    rect(INTERSECTION_MIN, INTERSECTION_MIN - 5.0, LANE_WIDTH, 5.0, LINE_WHITE);
    rect(WINDOW_CENTER, INTERSECTION_MAX, LANE_WIDTH, 5.0, LINE_WHITE);
    rect(INTERSECTION_MIN - 5.0, WINDOW_CENTER, 5.0, LANE_WIDTH, LINE_WHITE);
    rect(INTERSECTION_MAX, INTERSECTION_MIN, 5.0, LANE_WIDTH, LINE_WHITE);
}

fn draw_vehicle(sim_v: &road_intersection::sim::Vehicle) {
    let p = sim_v.pose();
    let body = rgb(sim_v.route.color());
    let (hl, hw) = (VEHICLE_LENGTH / 2.0, VEHICLE_WIDTH / 2.0);
    let glass = Color::from_rgba(40, 50, 70, 255);
    rot_rect(p.x, p.y, p.angle, -hl, -hw, VEHICLE_LENGTH, VEHICLE_WIDTH, body);
    rot_rect(p.x, p.y, p.angle, 4.0, -hw + 3.0, 8.0, VEHICLE_WIDTH - 6.0, glass);
    rot_rect(
        p.x,
        p.y,
        p.angle,
        -14.0,
        -hw + 4.0,
        6.0,
        VEHICLE_WIDTH - 8.0,
        glass,
    );
    let lamp = Color::from_rgba(255, 255, 190, 255);
    rot_rect(p.x, p.y, p.angle, hl - 2.0, -hw + 2.0, 2.0, 4.0, lamp);
    rot_rect(p.x, p.y, p.angle, hl - 2.0, hw - 6.0, 2.0, 4.0, lamp);
}

fn draw_light(sim: &Sim, a: Direction) {
    let path = VehiclePath::new(a, TurnDirection::Straight);
    let pose = path.pose(0.0);
    let (dx, dy) = (pose.angle.cos(), pose.angle.sin());
    let (rx, ry) = (-dy, dx);
    let (sx, sy) = path.stop_point();
    let lx = sx + rx * (LANE_WIDTH / 2.0 + 18.0) - dx * 12.0;
    let ly = sy + ry * (LANE_WIDTH / 2.0 + 18.0) - dy * 12.0;
    rect(
        lx - 12.0,
        ly - 12.0,
        24.0,
        24.0,
        Color::from_rgba(25, 25, 28, 255),
    );
    let (c, glow) = if sim.controller.is_green(a) {
        (
            Color::from_rgba(60, 235, 90, 255),
            Color::from_rgba(60, 235, 90, 70),
        )
    } else {
        (
            Color::from_rgba(240, 50, 45, 255),
            Color::from_rgba(240, 50, 45, 70),
        )
    };
    draw_circle(lx as f32, ly as f32, 15.0, glow);
    draw_circle(lx as f32, ly as f32, 8.0, c);
    let q = sim.queue_len(a);
    let critical = TrafficController::is_critical(q);
    for i in 0..CAPACITY {
        let px = lx - dx * (22.0 + 9.0 * i as f64);
        let py = ly - dy * (22.0 + 9.0 * i as f64);
        let col = if i < q {
            if critical {
                Color::from_rgba(255, 150, 30, 255)
            } else {
                Color::from_rgba(230, 230, 230, 255)
            }
        } else {
            Color::from_rgba(40, 70, 44, 255)
        };
        rect(px - 3.0, py - 3.0, 6.0, 6.0, col);
    }
}

fn draw_hud() {
    let white = Color::from_rgba(240, 240, 240, 255);
    draw_text(
        "Arrows: spawn   R: random   Esc: quit",
        14.0,
        WINDOW_SIZE as f32 - 14.0,
        20.0,
        white,
    );
}

pub fn draw(sim: &Sim) {
    draw_roads();
    for v in &sim.vehicles {
        draw_vehicle(v);
    }
    for a in Direction::ALL {
        draw_light(sim, a);
    }
    draw_hud();
}

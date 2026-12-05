mod render;

use macroquad::prelude::*;
use road_intersection::geometry::*;
use road_intersection::rng::Rng;
use road_intersection::sim::Sim;

const STEP: f64 = 1.0 / 120.0;

fn window_conf() -> Conf {
    Conf {
        window_title: "Road Intersection".to_owned(),
        window_width: WORLD as i32,
        window_height: WORLD as i32,
        window_resizable: false,
        ..Default::default()
    }
}

#[macroquad::main(window_conf)]
async fn main() {
    let args: Vec<String> = std::env::args().collect();
    let auto = args.iter().any(|a| a == "--auto");
    let screenshot = args
        .iter()
        .position(|a| a == "--screenshot")
        .and_then(|i| args.get(i + 1))
        .cloned();

    let mut sim = Sim::new(Rng::from_time().next_u64());
    let mut autopilot = Rng::from_time();

    println!("Road intersection - arrows: spawn from S/N/W/E, r: random side, Esc: quit");
    println!("Route colours: right = yellow, straight = blue, left = magenta");
    println!(
        "Lane capacity = floor({} / ({} + {})) = {} vehicles",
        LANE_LENGTH, VEH_LEN, SAFETY_GAP, CAPACITY
    );

    if let Some(path) = screenshot {
        for i in 0..(40.0 / STEP) as u32 {
            if i % 20 == 0 {
                sim.try_spawn_random();
            }
            sim.step(STEP);
        }
        render::draw(&sim);
        next_frame().await;
        render::draw(&sim);
        get_screen_data().export_png(&path);
        println!(
            "saved {path} (spawned {}, passed {})",
            sim.spawned, sim.passed
        );
        return;
    }

    let mut acc = 0.0;
    let mut auto_timer = 0.0;

    loop {
        if is_key_pressed(KeyCode::Escape) {
            break;
        }
        if is_key_pressed(KeyCode::Up) {
            sim.try_spawn(Approach::South);
        }
        if is_key_pressed(KeyCode::Down) {
            sim.try_spawn(Approach::North);
        }
        if is_key_pressed(KeyCode::Right) {
            sim.try_spawn(Approach::West);
        }
        if is_key_pressed(KeyCode::Left) {
            sim.try_spawn(Approach::East);
        }
        if is_key_pressed(KeyCode::R) {
            sim.try_spawn_random();
        }

        let frame = (get_frame_time() as f64).min(0.1);
        acc += frame;
        while acc >= STEP {
            sim.step(STEP);
            acc -= STEP;
        }

        if auto {
            auto_timer += frame;
            if auto_timer > 0.6 {
                auto_timer = 0.0;
                if autopilot.below(3) != 0 {
                    sim.try_spawn_random();
                }
            }
        }

        render::draw(&sim);
        next_frame().await;
    }
}

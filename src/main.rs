mod render;

use macroquad::prelude::*;
use road_intersection::geometry::*;
use road_intersection::sim::Sim;

const STEP: f64 = 1.0 / 120.0; 

fn window_conf() -> Conf {
    Conf {
        window_title: "Road Intersection".to_owned(),
        window_width: WINDOW_SIZE as i32,
        window_height: WINDOW_SIZE as i32,
        window_resizable: false,
        ..Default::default()
    }
}

#[macroquad::main(window_conf)]
async fn main() {
    let args: Vec<String> = std::env::args().collect();
    let auto = args.iter().any(|a| a == "--auto");

    let seed = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(42);
    rand::srand(seed);

    let mut sim = Sim::new();

    println!("Road intersection - arrows: spawn from S/N/W/E, r: random side, Esc: quit");
    println!("TurnDirection colours: right = yellow, straight = blue, left = magenta");
    println!("Lane capacity = floor({} / ({} + {})) = {} vehicles", LANE_LENGTH, VEHICLE_LENGTH, SAFETY_GAP, CAPACITY);


    let mut acc = 0.0;
    let mut auto_timer = 0.0;

    loop {
        if is_key_pressed(KeyCode::Escape) {
            break;
        }
    
        if is_key_pressed(KeyCode::Up) {
            sim.try_spawn(Direction::South);
        }
        if is_key_pressed(KeyCode::Down) {
            sim.try_spawn(Direction::North);
        }
        if is_key_pressed(KeyCode::Right) {
            sim.try_spawn(Direction::West);
        }
        if is_key_pressed(KeyCode::Left) {
            sim.try_spawn(Direction::East);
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
                if rand::gen_range(0, 3) != 0 {
                    sim.try_spawn_random();
                }
            }
        }

        render::draw(&sim);
        next_frame().await;
    }
}

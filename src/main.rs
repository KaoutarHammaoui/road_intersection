use macroquad::prelude::*;
mod render;

const STP:f64=1.0/120.0;

fn window_conf() ->Conf{
    Conf{window_title: "Road intersection".to_owned(), window_width:900,window_height:900,..Default::default()}
}

#[macroquad::main(window_conf)]

async fn main() {
    // let args:Vec<String>=std::env::args().collect();
    // let auto = args.iter().any(|a| a=="--auto");

    // let mut acc=0.0;
    // let mut auto_timer=0.0;
    loop{
        // next_frame().await;
        // println!("Hello, 900.0!");

        if is_key_pressed(KeyCode::Escape){
            break;
        }


        //2 be done when zouhir part is done
        // if is_key_pressed(KeyCode::Up){}
        // if is_key_pressed(KeyCode::Down){}
        // if is_key_pressed(KeyCode::Right){}
        // if is_key_pressed(KeyCode::Left){}
        // if is_key_pressed(KeyCode::R){}

        // let frame=(get_frame_time() as f64).min(0.1);
        // acc+=frame;
        // while acc>=STP{
        // }

        // if auto{}
        render::draw_roads();
        next_frame().await;
    }
}

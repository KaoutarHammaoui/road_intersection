use macroquad::prelude::*;

const GRASS: Color = Color::new(0.227, 0.439, 0.243, 1.0);
const ASPHALT: Color = Color::new(0.243, 0.251, 0.275, 1.0);
const LINE_WHITE: Color = Color::new(0.92, 0.92, 0.92, 1.0);
const LINE_YELLOW: Color = Color::new(0.91, 0.78, 0.2, 1.0);

// fn rgb(c:(u8,u8,u8)) ->Color{Color::from_rgba(c.0,c.1,c.2,255)}

fn rect(x:f64,y:f64,w:f64,h:f64,col:Color){
    draw_rectangle(x as f32,y as f32, w as f32,h as f32,col);
}

//it'll be used later for drawing vehiculse
// fn rot_rect(cx:f64,cy:f64,ang:f64,lx:f64,ly:f64,w:f64,h:f64,col:Color){
//     let (s,c)=ang.sin_cos();
//     let pt=|u,v|{
//         let (x,y)=(lx+u,ly+v);
//         vec2((cx + x * c - y * s) as f32, (cy + x * s + y * c) as f32)
//     };
//     let (a,b,cc,d)=(pt(0.0,0.0),pt(w,0.0),pt(w, h), pt(0.0, h));
//     draw_triangle(a,b,cc,col);
//     draw_triangle(a,cc,d,col);
// }

pub fn draw_roads() {
    clear_background(GRASS);
    rect(100.0, 0.0, 2.0 * 50.0, 900.0, ASPHALT);
    rect(0.0, 52.0, 900.0, 2.0 * 50.0, ASPHALT);

    // edges
    for &x in &[52.0 - 1.0, 502.0] {
        rect(x, 0.0, 2.0, 52.0, LINE_WHITE);
        rect(x, 502.0, 2.0, 900.0 - 502.0, LINE_WHITE);
    }
    for &y in &[52.0 - 1.0, 502.0] {
        rect(0.0, y, 52.0, 2.0, LINE_WHITE);
        rect(502.0, y, 900.0 - 502.0, 2.0, LINE_WHITE);
    }

    let (dash, gap) = (22.0, 16.0);
    let mut p = 0.0;
    while p < 52.0 - dash {
        rect(450.0 - 1.0, p, 2.0, dash, LINE_YELLOW);
        rect(p, 450.0 - 1.0, dash, 2.0, LINE_YELLOW);
        let q = 502.0 + 6.0 + p;
        rect(450.0 - 1.0, q, 2.0, dash, LINE_YELLOW);
        rect(q, 450.0 - 1.0, dash, 2.0, LINE_YELLOW);
        p += dash + gap;
    }

    // Stop lines (one per lane entering the box)
    rect(52.0, 52.0 - 5.0, 50.0, 5.0, LINE_WHITE); 
    rect(450.0, 502.0, 50.0, 5.0, LINE_WHITE); 
    rect(52.0 - 5.0, 450.0, 5.0, 50.0, LINE_WHITE); 
    rect(502.0, 52.0, 5.0, 50.0, LINE_WHITE); 1
}
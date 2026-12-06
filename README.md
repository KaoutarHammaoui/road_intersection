# road_intersection

A traffic-light controlled intersection simulation in Rust, rendered with
[macroquad](https://macroquad.rs). Two roads cross, one lane per direction; cars choose a route
(left / straight / right) when they spawn and can never change it. Lights are red/green only.

## Run

```bash
rustup update        #if needed
cargo run --release  
```

Optional dev flags:
- `cargo run --release -- --auto`: random traffic keeps spawning on its own.

On Linux the window needs the usual desktop libraries (X11/Wayland + OpenGL), which any desktop has.

## Controls

| Key | Effect |
|-----|--------|
| `↑` | spawn a car **from the south** (moves up) |
| `↓` | spawn a car **from the north** (moves down) |
| `→` | spawn a car **from the west** (moves right) |
| `←` | spawn a car **from the east** (moves left) |
| `r` | spawn a car from a random side |
| `Esc` | quit |

One key press spawns one car (hold-to-repeat is not used).

Each car gets a random turn direction. Spamming keys cannot stack cars: a spawn is refused if the lane is at capacity, or if the previous car on that lane has not moved at least `VEHICLE_LENGTH + SAFETY_GAP` beyond the spawn point.

## Turn direction colours

| Colour     | Turn direction    |
|------------|-------------------|
| 🟨 yellow  | turns **right**   |
| 🟦 blue    | goes **straight** |
| 🟪 magenta | turns **left**    |

Traffic lights: **green** / **red** disc next to each stop line.
The small squares behind each light show the lane's queue against its capacity
(they turn orange when the lane is critical, i.e. one car away from capacity or full).

## Lane capacity (Dynamic Congestion Rule)

```
lane_length = stop line -> spawn point        = 400 - 20 = 380 px
capacity    = floor(380 / (40 + 15))          = 6 vehicles
```

Constants live in `src/geometry.rs` (`VEHICLE_LENGTH = 40`, `SAFETY_GAP = 15`, `LANE_LENGTH = 380`, `CAPACITY = 6`).

## How it works

```
src/geometry.rs  layout, lane paths (straight / quarter-circle arcs), collision helpers
src/light.rs     adaptive traffic-light controller
src/rng.rs       lightweight xorshift64* PRNG
src/sim.rs       vehicles, spawning rules, movement, safety distance
src/lib.rs       library crate exposing geometry, light, rng, and sim
src/render.rs    macroquad drawing (cars are rotated rectangles that follow the arcs)
src/main.rs      window, CLI flags, input, fixed-timestep loop (1/120 s)
```

### Vehicles
* Fixed speed (`SPEED = 140` px/s): a car moves at full speed until constrained by a red light or a leading car.
* A car stops (a) at the stop line when its light is not green, and (b) when the car ahead on the same lane is closer than `VEHICLE_LENGTH + SAFETY_GAP` (55 px center-to-center).
  Followers therefore queue behind a stopped car and set off once the leader moves.
* The route is a precomputed `VehiclePath`: approach lane → (straight or quarter-circle arc inside the intersection box) → exit lane.

### Traffic-light strategy
* **Collision-free by construction:** only one approach is green at a time, and the next green is
  only given after a minimum *all-red* interval (`0.8 s`) **and** once the intersection box is completely empty.
  Cars from different sides are never in the box together, whichever routes they took
  (including left turns across oncoming traffic).
* **Adaptive:**
  * green lasts at least `3 s` and at most `25 s` (when another lane has waiting cars), and is cut short as soon as the current lane's queue is empty;
  * candidate lanes are scored by *urgency* = `queue + 1.0 × waiting_time` (+ `8.0` if critical), and a more urgent lane preempts the current green once its urgency exceeds the current lane's by more than `1.0`;
  * anti-starvation: any lane waiting `12 s` or more takes top priority and triggers a switch once the `3 s` minimum green has elapsed;
  * a lane whose queue is one car away from capacity (`queue + 1 >= CAPACITY`) is **critical**: it receives a `+8.0` urgency bonus, giving it priority in selection and helping keep its green active against non-critical lanes (up to the `25 s` max or anti-starvation limit).
* Spawning is refused when a lane is at capacity, so the waiting queue never exceeds `CAPACITY`.

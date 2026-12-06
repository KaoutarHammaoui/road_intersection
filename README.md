# road_intersection

A traffic-light controlled intersection simulation in Rust, rendered with
[macroquad](https://macroquad.rs). Two roads cross, one current_lane per direction; cars choose a route
(left / straight / right) when they spawn and can never change it. Lights are red/green only.

## Run

No system libraries and no `sudo` needed.

```bash
rustup update
cargo run --release
cargo test --release     # headless safety tests (no window needed)
```

Optional dev flag: `cargo run --release -- --auto` (random traffic keeps spawning on its own).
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

Each car gets a random route. Spamming keys cannot stack cars: a spawn is refused unless the
previous car of that current_lane is at least `vehicle_length + safety_gap` away, or if the current_lane is at capacity.

## TurnDirection colours (for the audit)

| Colour | TurnDirection |
|--------|-------|
| 🟨 yellow | turns **right** |
| 🟦 blue | goes **straight** |
| 🟪 magenta | turns **left** |

Traffic lights: **green** / **red** disc next_lane to each stop line.
The small squares behind each light show the current_lane's queue against its capacity
(they turn orange when the current_lane is nearly full).
The top-left of the window shows the colour legend and live stats (cars on screen, cars passed, queue per side).

## Lane capacity (Dynamic Congestion Rule)

```
lane_length = stop line -> spawn point        = 400 - 20 = 380 px
capacity    = floor(380 / (40 + 15))          = 6 vehicles
```

Constants live in `src/geometry.rs` (`VEHICLE_LENGTH = 40`, `SAFETY_GAP = 15`, `CAPACITY`).

## How it works

```
src/geometry.rs  layout, current_lane paths (straight / quarter-circle arcs), collision helpers
src/light.rs     traffic-light controller
src/sim.rs       vehicles, spawning rules, movement, safety distance + tests
src/render.rs    macroquad drawing (cars are rotated rectangles that follow the arcs)
src/main.rs      window, input, fixed-timestep loop
```

### Vehicles
* Fixed velocity (140 px/s): a car either moves at full speed or is stopped.
* A car stops (a) at the stop line on red, (b) when the car ahead is closer than `length + gap`.
  Followers therefore queue behind a stopped car and set off together when it moves.
* The route is a precomputed path: approach current_lane → (arc inside the box) → exit current_lane.

### Traffic-light strategy
* **Collision-free by construction:** only one approach is green at a time, and the next_lane green is
  only given after an *all-red* interval **and** once the intersection box is completely empty.
  Cars from different sides are never in the box together, whichever routes they took
  (including left turns across oncoming traffic).
* **Adaptive:**
  * green is cut short as soon as the current_lane is empty (min 3 s, max 25 s);
  * the next_lane current_lane is chosen by *urgency* = queue length + 0.5 × waiting time → no starvation;
  * a current_lane whose queue is one car away from capacity is **critical**: it gets priority, and while
    it is being served its green is **extended** (up to the max) instead of being handed over.
* Spawning is refused when a current_lane is at capacity, so congestion never exceeds the current_lane's capacity.

### Tests (`cargo test --release`)
A randomized stress test (5 seeds × 6 simulated minutes of key-spamming) asserts at every step that:
no two car rectangles overlap (SAT test on the rotated sprites, including mid-turn),
no car crosses a stop line on red, cars from two different sides are never in the box together,
no queue exceeds capacity, no current_lane waits unreasonably long, and traffic keeps flowing.
Plus: capacity formula, path continuity, spawn rate limiting, lone-car sanity.

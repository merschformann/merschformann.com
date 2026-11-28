# merschformann.com

Content of [merschformann.com](https://www.merschformann.com). Plain HTML/CSS/JS, no build step.

## Robot floor

The robots driving around in the background are a small, browser-sized take on the
path planning from [RAWSim-O](https://github.com/merschformann/RAWSim-O):

- `js/mapf.js`: floor generation, motion physics (acceleration, braking, turning on the spot),
  continuous-time reservations, and a safe-interval space-time A\* planner. Robots are
  coordinated via token passing, which makes the floor deadlock- and collision-free by construction.
  No DOM in here.
- `js/floor.js`: canvas rendering, layout (the content card is cut out of the floor), and interaction.

Click/tap the floor to send the nearest idle robot to the closest free bay.

## Local preview

```sh
python3 -m http.server 8000   # then open http://localhost:8000
node tools/stress-test.mjs    # headless check: collisions & planning failures (should be 0)
```

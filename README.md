# LIFTGrind

Live barbell tracker for the phone browser: tap the bar end, and LIFTGrind follows the end cap, draws the bar path with drift from a vertical start line, and shows bar speed, height and reps. After a set, a results graph with a movable cursor shows height, speed and lift phase at any moment.

Live: https://rextherunt77.github.io/liftgrind/

- `src/core.js`: plate measurement, end-cap tracker, rep detection and metrics (no DOM).
- `src/app.html`: the UI; `/*CORE*/` is replaced by `core.js`.
- `python3 build.py` writes `index.html`.

Video stays on the phone. Nothing is uploaded.

# LIFTGrind

Live barbell tracker for the phone browser: tap the bar end, and LIFTGrind follows the end cap, draws the bar path with drift from a vertical start line, and shows bar speed, height and reps. After a set, a results graph with a movable cursor shows height, speed and lift phase at any moment.

Live: https://rextherunt77.github.io/liftgrind/

- `src/core.js`: plate measurement, end-cap tracker, rep detection and metrics (no DOM).
- `src/app.html`: the UI; `/*CORE*/` is replaced by `core.js`.
- `python3 build.py` writes `index.html`.

Video stays on the phone. Nothing is uploaded.

## More

- Installable (manifest + service worker; works offline after first visit).
- Front/back camera switch.
- Track point: plate centre, or the sleeve end (tap the plate once for scale, then the sleeve tip; the plate is tracked alongside and the tip is searched next to it).
- Phase pictures: frames at set-up, lift-off, end of first pull, hip contact, full extension, max height, catch and recovery are kept in memory per rep.
- Replay: the set video (recorded in memory with MediaRecorder; a test video uses the file) with the bar path drawn as it plays.
- LIFTcode: the athlete's phone shares each finished rep (numbers, path, phase pictures) with a coach's phone peer-to-peer, the same way as WOD Code (Trystero over public Nostr relays). Add `?net=local` to test two tabs in one browser.

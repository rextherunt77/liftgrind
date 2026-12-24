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
- Angle correction: the plate's ellipse gives the camera's side angle; horizontal numbers are corrected for it. Adjust panel nudges the crosshair and ring in small steps.
- Body tracking (MediaPipe Pose Landmarker, heavy model after the bar by default, full or lite in Settings; live tracking uses lite instead of heavy): shoulder, elbow, wrist, hip, knee and ankle on the side seen best over the set. The model is stored on the phone (cache `liftgrind-models`). settlePose/badPoses drop frames whose points cannot be a lifter (feet moving, shins sideways, joints jumping): the lite and full models take a big dark plate for hips and legs and are still sure of it. Angles use MediaPipe's 3D world landmarks.
  - Clean: elbow turnover time (peak bar speed to upper arm ≥70° forward), peak elbow speed (°/s), rack elbows high/low (upper arm ≥75°).
  - Snatch: time to lockout, press-out check.
  - All lifts: catch position (squat/power from hip vs knee height), depth, torso angle.
- Speed and frame stepping: test video has ◀| |▶ frame buttons and a speed button (1×, ½×, ¼×, ⅛×); stepping back only shows the picture, frames are analysed once in order. Replay has the same speeds plus Frame buttons and a frame counter (coach replay too). Arrow keys step on a computer.
- Intro tour on first start (10 short steps, Skip/Back/Next); open it again from Settings or the start screen.
- Version number next to the title (from the cache name in sw.js; bump it on each release).
- Finding the plate by itself (Settings, on by default): see 0.19.0. A tap always overrides.
- Automatic feedback per rep (rep card, results, coach view): verdict plus cues from drift, path type, DX1/DX2/DX3, speed vs best rep, hips rising first (torso angle change lift-off → end of first pull), early arm bend before hip contact, elbow turnover and rack height (clean), lockout and press-out (snatch), catch torso and depth.
- Hidden joints: each joint keeps the body model's confidence; angles only use joints seen with confidence ≥ 0.5 (others are drawn dashed and faint). Torso uses whichever shoulders and hips are clearly seen, on either side. Feedback lists what it could not judge.
- Feedback icons: green check, yellow warning, red cross on the verdict, each cue, the results table and the coach card. Video button in the controls opens another video at any time; a camera button returns to live.
- Performance: the body model runs in a Web Worker (classic worker, importScripts of vision_bundle.cjs; main-thread fallback at ≤8/s), one frame in flight, so bar tracking never waits. Re-search when the bar is lost is lighter. Auto lock is off by default (test option). ?mp=local loads MediaPipe from ./mp for offline testing.
- New version notice: build.py writes version.json; the app checks it (no cache) on start, when it comes back on screen and every 10 min, and shows a bar with Reload. The service worker always revalidates pages and app files, so one reload is enough.
- Ring tool (ring button): drag/pinch/oval handles to fit a ring to the plate rim; Snap to edge fits an oval to the outline (LG.snapEllipse); Use ring locks with the ring's height as the plate size and width/height as the camera angle. Taps also try the edge snap after the circle fit.
- Analyse (videos): visits every frame in order (seek, wait for the frame, track, body model awaited), progress bar, then results; chime, vibration and a system notification if the app is in the background.
- Tracker allows for dropped frames (prediction, search and jump scale with the time since the last frame).
- Layout: see 0.20.0. LIFTcode is in Settings.
- Bar centre mode (track point button / Settings): near plate + far plate (auto-suggested: circle search on the hands' side, checked against a standard bar 1310 mm between collars, ~1380 mm plate centre to centre, and a plausible phone lens), both tracked; the tracked point is the midpoint, scale from the harmonic mean of the plate sizes, camera angle from the plates' sideways gap vs bar length; Bar tilt tile. Bar setting: 20 kg / 15 kg.

## 0.13.0 – bar line tool
- In bar centre mode the ring button lays a straight bar over the real one: orange dots on the end caps, white dots size the two plates, drag anywhere else to move it.
- No precise taps needed: the nearest dot within a thumb's width is taken and moves with the finger's slide, a 3x magnifier shows the dot up close, and arrow buttons fine-tune the chosen dot.
- Snap plates fits both plates to their edges; plate positions along the bar use perspective, so the bar centre is the true middle. Use bar locks both plates.

## 0.14.0 – find the whole bar automatically
- Bar centre mode: when a video opens (and when the ring button is pressed), LIFTGrind looks for both plates by itself and lays the bar over them in the bar tool. Check it and press Use bar, or drag to fix. Settings → "Find the whole bar by itself" (on by default).
- Uses the lifter's hands and leg length (body model) for where the bar is and how big a plate should look; plate sizes are searched in bands; pairs must fit a standard bar, pass through the hands and look like the same kind of plate.
- Tested on the test clip and mirrored, zoomed, darker and low-resolution versions: all found. A small, far-away lifter in a wide landscape picture was not.

## 0.15.0 – bar first, then body; plate check pass
- Tapping the plate: sizes are tried band by band and the biggest circle with a clean rim is taken. Before, a close plate with rings inside (hub, change plates) could be measured ~3x too big, so the tracker followed the lifter's body and legs.
- Analyse runs the bar alone first (no body model), then a second pass over the same frames checks every position against the round plate of the locked size: a plate there fine-corrects it; if not, the plate is looked for near the last one found (small sideways steps only); a frame with no plate near the last one is marked lost instead of kept wrong. Reps are counted again from the checked positions and phase pictures retaken.
- Then "Add body analysis" runs the body model only on the frames around each rep (optional).
- Hang lifts: lifting the bar from the floor to the hips is not a rep. A rep's top needs 2 frames under the highest point (one jittery frame no longer ends it).
- Tested on a side-on hang clean clip (1 rep, ~122 cm) and the old test clip.

## 0.15.1 – Analyse plays instead of seeking; body model only on request
- Analyse (and the checking and body passes) play through the video and pause on each frame while it is worked on, instead of seeking to each frame. Phones seek slowly (each seek decodes from the last key frame) and some seeks never finish, which made Analyse stall. If a phone gives no frame callback, it falls back to seeking. Twice as fast on the test computer.
- The body model is not loaded or run unless asked: "Add body analysis" after the bar loads it. Live skeleton while filming/playing is a separate setting, off by default.
- The video's end no longer opens the results in the middle of an analysis.

## 0.15.2 – coloured end cap
- At lock, the end cap's colour is read from the plate centre (grey or black caps are ignored) and named in the message ("End cap colour: purple").
- The checking pass looks for a blob of that colour near the bar every frame. Where both are seen it learns where the cap sits relative to the plate centre (it moves off-centre when the camera sees the sleeve at an angle); where the plate edge is unclear (fast catch, partly out of frame) the cap gives the plate centre.
- Test clips: the hang clean's catch is now tracked through; on the old clip the bar overhead (plate half out of frame) is now followed.

### 0.15.3
- Clean/Snatch: a pull that only reaches hip height (e.g. floor to hang start) is no longer counted as a rep; the next lift starts from standing.

### 0.16.0
- Settings > Open an older version: every earlier release stays at v/<version>/ with an orange "back to latest" button. Release step: run `python3 versions.py` after build.

### 0.16.1
- Version choice is now a normal setting: pick it and Save. The app keeps opening that version until "back to latest".

### 0.17.0
- Quick tracking while playing: when the picture tracker loses the bar or only guesses (fast pull, spinning plate, blur in the catch), the round plate edge (or the coloured end cap) is searched along the bar line and the tracker is put back on it. Guesses far off the bar line are dropped. Analyse stays for exact numbers.

### 0.18.0
- New tracking engine in plate mode: pyramidal Lucas-Kanade optical flow on ~80 corner points of the plate, checked forward and back, plate move fitted as shift + spin + size (RANSAC), plate edge re-centres it every 8 frames. The picture tracker and the plate/cap search take over only when the flow loses the plate.
- Videos play at normal speed (no automatic slow-down), so the path is drawn in real time.

### 0.18.1
- Analyse plays straight through at half speed (skipping frames that come while one is being worked on) instead of pausing and restarting the video on every frame, which froze some Android phones. The body pass still pauses on each frame.

### 0.19.0
- New plate tracker (`LG.Plate`). Optical flow on the plate as before, but every frame is checked against the plate's round edge and its look from hub to rim, so it no longer slides onto the ceiling or wall in the catch while showing green. It works on a cut-out around the plate, copied the fastest way for the phone (both ways are timed on the first frames). When the plate is lost, earlier views of it are looked for around the bar.
- Bar end out of the picture: the visible part of the plate is enough, also with its centre outside. When the plate is gone, the bar is read from the plate on the other end (`LG.Ends`); the crosshair is amber, and a max height read that way is marked with ≈.
- Finds the plate by itself (`LG.findPlate`), without the body model. It locks when it is sure (camera: same place three times in a row), otherwise it shows a dashed ring to tap.
- Analyse needs one pass; the second one only runs when the bar was lost for a while.
- Bar centre mode follows both plates with the new tracker. Sleeve mode uses it for the plate.
- Settings saved the switches for auto find, live body and whole-bar find in a way that turned them off (or could not turn them off). Fixed.
- Settings shows the measured tracking speed on this phone.

### 0.19.1
- Phases come from height and vertical speed, always in order: end of the first pull = the short slow-down at knee height, hip contact = the hardest push with the bar at the thighs. Before, they came from sideways movement, which misleads when the camera is not side-on. Hang lifts show the bottom of the dip instead of the first pull.
- Not judged unless seen: elbow turnover and rack need the arm to be seen turning in a believable time; joints behind the near plate do not count; drift and arm bend are not judged with the camera more than 25° from side-on. A rep with nothing to judge says so.
- The camera angle is also read from the two plates and the bar length. A lock on the far plate gives a tip to tap the nearer one.

### 0.19.2
- The camera angle was forgotten when a new set started on the same lock (back to the start, replay, back from the results), so drift was judged again at a steep angle. The angle now stays, and reps are recalculated if it is measured later.

### 0.20.0
- Lift screen redesign: tiles, picture, rep line and buttons have fixed places, so nothing moves when a message or a rep comes in.
- One tip at a time on a strip over the picture (`TIPS` gives the order, errors first). Only "bar lost" and camera errors show while the bar moves. Hints about the filming go away by themselves.
- The last rep is one line under the picture (verdict, peak speed, height); tap it for the details. Drift and "not seen clearly" are said once.
- One row of buttons: back, play, forward, Analyse, Finish set, More. The rest is under More. The ring, bar and Adjust tools take the place of that row while they are open.
- The tiles are reps, speed and height. Drift is in the rep details and results, camera angle and bar tilt in the results.
- Icons on the buttons: `data-i="name"` on a button draws the icon before its text (CSS mask, colour follows the text).

### 0.20.1
- Intro tour rewritten for the 0.20 lift screen and the 0.19 tracking (finds the plate by itself, dashed ring, colours, rep line, Analyse, More).

### 0.21.0
- Picture view fills the screen: title and Close on top, the picture, the numbers in tiles, then Previous / Next. Each part keeps its place. A sideways swipe also changes the picture.
- Sharp pictures: the large view fetches the frame again from the set's video in full size (`sharpen`), and only uses it when a patch around the bar matches the small picture.
- On a key moment the results name that moment ("Max height"), not the phase that starts there ("Catch").

### 0.21.1
- Automatic find also looks for oval plates (camera turned away), and takes the bigger near plate over the round, small one on the far end when both can be the two ends of one bar (`nearEnd` in core.js: size, height difference and bar length).
- An oval plate is locked with its own outline, also when tapped. Before, a tap on such a plate could measure a much too big circle, and a tap on the sleeve end locked on the end cap.
- Arm bend before hip contact is not judged when the near plate is locked: it hides the hands, and the guess gave false warnings.

### 0.22.0
- Results: "What to improve" is a section of its own under the graph and its buttons. Each yellow or red cue has a card with a slow loop (quarter speed, 4:5, cropped to the lifter) from the set's own video. The loop stops on the moment and points at the fault: red or yellow = now, dashed green = aim. Tap to pause. Several cues in a rep: swipe sideways.
- `fixSpot` says which frame and what to draw per cue key, `fixCut` cuts the frames (only for cards on the screen, the last 3 clips stay in memory), `fixSnap` falls back to the phase picture when there is no video.
- Torso is not read from shoulders or hips behind the near plate, and a high catch is only claimed when the legs were seen at the bottom and the hips were more than 3 cm above the knees.

### 0.22.2
Bugs found by going through the whole app with the test clips, a fake camera and made-up bar paths:
- Reps: touch-and-go reps are all counted (`Session.low`: the lowest point on the floor starts the next rep). Standing up after a pause in the squat, front squats and jerks are not counted as cleans or snatches. A hang lift filmed from the hang on is found; its heights are estimates from the body height (`floorEst`, shown with ≈).
- Heights: saving Settings or using Adjust measured the floor from the last place the bar was still, for example the shoulders (126 cm became 68 cm). The floor now stays where it was (`Session.resize`), also when a new set starts, and bar centre mode keeps its scale.
- Changing the lift or the settings with the results open updates the numbers and tips. An emptied drift limit goes back to the default.
- Live camera after a video no longer stands still. The screen stays on after coming back to the app. Turning the phone drops the lock with a message instead of tracking the wrong place.
- Opening a video, New set, Track and Live camera stop a running analysis; Finish set and the frame buttons wait for it.
- LIFTcode: a new code no longer sends the reps shared with the last coach, the coach also gets the body numbers, and what comes from the other phone is checked before it is shown (`cleanPack`).
- Updating keeps the downloaded body model and leaves the offline files of the other Grind apps alone.

### 0.23.0
- Which way the lifter faces is read from the feet (toes in front of heels) with the light body model on the phase pictures after a set, or from the body pass (`findFacing`, `faceVote`). Before, it was guessed from the first pull, which was backwards on all three test clips, and the "Lifter stands" setting was backwards too. The results show the direction and one tap changes it. Drift counts only away from the lifter once the direction is known; until then it is the largest distance either way, and toward/away, path type and DX numbers are left out. Path types are not used for hang lifts (their start line is not on the floor).
- Receive height: where the falling speed of the bar peaks, so where the lifter starts to take its weight (`recvIdx`). The lowest point is now called Bottom. Drop = max height minus receive height.
- History (IndexedDB `liftgrind`/`sets`): numbers and bar paths of each set, weight on the bar, a graph over time, two sets compared. No video or pictures. The same video analysed again replaces its set.
- Replay > Save: the rep's video with the bar path and numbers drawn on it, at the chosen replay speed (`exportRep`).
- Phone on its side: picture on the left, tiles and buttons on the right; the same for replay and pictures.
- Hang lifts: touch-and-go without a pause at the hips is counted.
- The camera is recorded in pieces (`recTick`): pieces without a lift are thrown away, and past 250 MB the oldest lifts lose their video.
- LIFTcodes have 7 characters (4 still work for athletes on an older version).
- Crash log: the last 60 events and errors stay on the phone (`note`, `LOG`). If the app was cut off, the next start says so. Settings > Report a problem: the user copies, shares or opens the report as a GitHub issue. Nothing is sent by itself.

### 0.23.1
- Analyse no longer hangs when the phone's video player stops in the middle ([issue 11](https://github.com/rextherunt77/liftgrind/issues/11)). Only a new frame counts as progress. After about 7 s without one, the video is loaded again and goes on from the same frame (`walkFrames`, `reloadVid`), then frame by frame, and if nothing helps it says where it stopped and keeps the reps found so far.
- A seek that never finished no longer passes the old picture off as a new frame.
- The crash log says where and how the video stopped.

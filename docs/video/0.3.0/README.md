# Kinebrick Studio 0.3.0: the highlights video

About 10½ minutes, narrated, edited in DaVinci Resolve. One `.ron` here is one **shot**: a model,
a camera and what happens, recorded by the app itself (`record.ps1`). Shots that need hands on
the app in ways a recipe can't script are recorded live (see the end).

## Recording

```powershell
cargo build --release -p kb_app
.\docs\video\0.3.0\record.ps1                  # every shot, into target\video-0.3.0\<shot>\video.mp4
.\docs\video\0.3.0\record.ps1 3a-cam 4b-seesaw # some of them
```

- **UI shots** (`1a`–`1c`, `2a`–`2d` and `5a`, listed in `record.ps1`) are 2560×1440 with the
  cursor and keycaps, no captions.
- **Showcase shots** are 3840×2160 with no cursor. The 3D view is about 2200×1250 of that frame:
  crop it in Resolve (Inspector › Zoom/Position) to fill the picture.
- A shot is: push in for 6 s while it plays, then orbit 60–120° for 8 s. Tune a shot's
  `camera` / `camera-to:` / `orbit:` and re-record it; the actions are in
  `data/tutorials/README.md`. To find a good view, open the model, set the view by hand and use
  the Tutorial editor's **Use current view**, or read it from a `--record-steps` run.
- Everything is on the recorded clock, so a heavy model records slowly but plays smoothly.
- **Camera moves in the model instead**: set camera keys on the model's timeline (Simulate ›
  Play › Advanced, the **Camera** row: **Set view** at each time), save it, and drop the
  `camera-to:` and `orbit:` actions from its shot: the recording follows the model's keys. The
  examples then show their move whenever they are played, and a video render follows it too.

`cargo test -p kb_app tutorial` checks that every shot here reads, finds its model and uses known actions.

## Structure and shot list

The narration below is a first draft to rewrite in your own words (about 140 words a minute).

### 0:00 Cold open (15–20 s), `00-cold-open`

No title yet: the best moving shot, the camera slowly turning. **Swap the model for your best
GBC module** (copy the `.ldr` into this folder and set `model:` to its name).

> Kinebrick Studio doesn't just show your LEGO model. It runs it.

### 0:20 Intro sting (5–7 s), made in Resolve

Bricks drop and snap into the logo, then "0.3.0" stamps in, with a click and a music hit. Build
the logo from parts in the app, put each part on the timeline so it drops in, record that as a
shot, then add the type and glow in Fusion.

### 0:27 What's coming (15 s)

A grid of seven tiles, one per chapter: a still from each chapter's best shot, with its title.
Each chapter card later zooms out of its tile.

> This is version 0.3, and it is the biggest release yet. Seven things to show you.

### 0:45 1 · Build faster (1:00): `1a-snap-gear`, `1b-place-pin`, `1c-submodel`

> Building first. Parts snap to the right connection now: a gear finds its axle by its axle
> hole, and a part turns up to 45 degrees to fit. Tab steps to the next way it can go. Parts you
> select can become a submodel that moves as one piece, and be released again where they stood.

Live shots: the **Connect tool** joining a pin to a hole; **R** turning about a connection;
**L** selecting everything linked; opening a Studio `.io` file with its custom parts.

### 1:45 2 · Flexible parts (1:30): `2a-chain` … `2f-tread`

> Everything that bends: chains and treads, with parts on the links; rubber bands, which work as
> belts or as springs; strings wound by a winch; hoses, tubes and cables that bend live and hang
> as real ones do. Hoses and cables made in LDCad convert when you open the file.

### 3:15 3 · Mechanisms (2:00): `3a-cam` … `3h-actuator`

The heart of the video. Open with the **Mechanism folds** in the Selection pane (a live shot:
select a gear, open its fold, show the ratio; drag a limit's end in 3D), then a montage of the
gallery, 4–6 s a shot, cut to the music.

> Kinebrick knows how LEGO mechanisms work. Select a part and the Selection pane shows what it
> does: its gear ratio, its limits, what drives it. Cams, Geneva drives, ratchets, friction
> drives, worms, slip clutches, linkages and actuators all run. There is a gallery of them under
> Examples › Mechanisms to open and take apart.

### 5:15 4 · Physics (1:30): `4a-pendulum` … `4g-train`

> Parts now have weight. A pendulum swings, a seesaw tips and rests on the ground. A car drives
> on the floor and stands on its shocks. Loose parts come to rest on the model, and a train
> keeps to its track, with a ramp beside it to tip the cart as it passes.

### 6:45 5 · Power and air (1:30): `5a-controllers` … `5f-compressor`

> Wire a motor to a battery box or a speed regulator with a real cable, and turn the dial on the
> part itself. Motors have real torque: they slow under load and they stall. And pneumatics:
> pumps, tanks, valves and cylinders, with the air flowing through the tubes.

### 8:15 6 · Checks and files (0:45), live

Shots: a jammed gear train in **Checks** with its fix applied; the placement check with
Before/After; **Compare with…** between two versions; **Export clean LDraw**.

> When something won't move, Checks tells you why and offers a fix. Compare two versions of a
> model to see what changed, and export clean LDraw for any other program.

### 9:00 7 · Help and AI (0:45), live

Shots: **Help › Tutorials** running the gear-train tour; an AI agent (Settings › Agents) setting
up a mechanism in the open window, side by side with the chat.

> New to it? Interactive tutorials walk you through, in the app. And if you use an AI assistant,
> it can now read your model and help set it up.

### 9:45 Outro (30 s)

Where to download, where to report issues (the public releases repository), what is next, then
the end screen (20 s, two video slots and Subscribe).

## Shots to record live

Record with OBS at 2560×1440, 30 fps, the app at 100% UI:

- Connect tool, R about a connection, L select linked, a Studio `.io` file opening
- the Mechanism folds and dragging a limit
- Checks with a fix, Before/After, Compare with…, Export clean LDraw
- the guided tour, and an agent at work

## In Resolve

1. **Project** 2560×1440, 30 fps. Put each chapter in its own timeline, then nest them into the
   master timeline.
2. **Transitions**: one chapter card (number and title on a stud-plate background, the app's
   colours), made once in Fusion as a Title template with the text as a parameter, 2–3 s, with
   the same brick click every time.
3. **Voice**: record a scratch read first and fit the shots to it. Record the final read in
   Fairlight against the locked cut, at about −12 dB peaks.
4. **Music** from the YouTube Audio Library, ducked under the voice to about −20 to −25 dB.
5. **Markers** at each chapter start, for the chapter list in the description (the first at
   0:00, each at least 10 s).
6. **Export** at 2560×1440 H.264 or H.265, about 40 Mbit/s: YouTube gives 1440p uploads a better
   encode, even watched at 1080p.
7. **Shorts**: 3–4 vertical 30 s cuts of the best payoff shots (from the 4K showcase shots,
   cropped to 9:16).

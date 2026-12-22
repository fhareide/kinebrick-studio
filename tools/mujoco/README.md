# MuJoCo side-by-side check

A development check, not part of the app: runs an example in MuJoCo beside our engine and plots
each part's turn about Z over time, ours solid and MuJoCo's dashed.

```bash
python3 -m venv /tmp/mjvenv && /tmp/mjvenv/bin/pip install "mujoco<3.3" matplotlib
mkdir -p /tmp/mj/Pendulum
KB_TRACE=/tmp/mj/Pendulum/kb.csv KB_MJCF=/tmp/mj/Pendulum \
  ./target/release/kinebrick-studio data/examples/Pendulum.ldr --screenshot /tmp/x.png --drive play --sim-time 5
/tmp/mjvenv/bin/python tools/mujoco/run.py /tmp/mj/Pendulum 5 /tmp/mj/Pendulum/mj.csv
/tmp/mjvenv/bin/python tools/mujoco/plot.py /tmp/mj Pendulum
```

- `KB_MJCF=<dir>` writes `model.xml` and `drive.json` there after headless play
  (`kb_sim::mjcf`); `KB_MJCF_CELL` sets the shape grid (LDU, default 3).
- `KB_TRACE=<csv>` writes our own trace: each body's turn about Z every 1/40 s.
- `plot.py <dir> <name>…` writes `<dir>/compare.png`.

MuJoCo collides convex shapes only: each part's mesh is split into small cells, moved half an LDU
inside its surface as our collision shapes are. Bodies made of pins and axles alone collide with
nothing, and parts joined (or joined through one part, a pin) never collide, as in our engine.

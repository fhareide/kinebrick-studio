# Plan: cable parts, real lengths, the 9V end and adapters

Follows `play-controls.md` §3 (cables). The user's request (2026-11-09): a cable dragged in from
the parts list becomes helper driven; the PF extension wire 60656 has two different ends, one of
which sits on old 9V parts; joining a PF motor to the 9V speed regulator puts an adapter between
them; cables have fixed lengths.

## Decisions (asked 2026-11-09)

- **Dropped in, every cable part becomes a cable helper**: the PF extension wires (60656 8886
  20 cm, 58118 8871 50 cm), the 9V wire 75652, and the PF and Powered Up devices drawn with a
  coiled cable (`…c01`: 58120c01, 21980c01 …), which become the bare device and its own wire.
  Other systems in the library (NXT, EV3, old 4.5 V / 12 V, Circuit Cubes) have no plug system
  here and stay plain parts.
- **The 9V end** (58124c02, LDCad's 58125b: a plain 2 × 2 antistud bottom) sits only on 9V
  sockets. Its PF top takes a plug like any PF plug's.
- **Fixed lengths** for PF extension wires, 9V wires and device leads.
- **Adapter**: the extension's 9V end on the 9V socket, its PF end laid toward the device, the
  device's plug stacked on that PF end.

## Data (`data/flex.ron`, part data)

- `PathFamily.start_fit`: the start end's fitting when not `fit` (pf_cable: `Plug(NineV)`).
- `PathFamily.stock`: lengths it is sold in, each with its name and the library part drawing it
  coiled: pf_cable 8886 (500 LDU, 60656) and 8871 (1250, 58118); 9v_cable the 9V wire lengths
  in studs (BrickLink 5306bc*: 11 … 378 L), 75652 among them. The LDraw coils agree: 60656's
  wire is 560 LDU, 58118's 1263.
- `PathFamily.coiled`: library parts drawing a device with its wire (lead families).
- `FixedCable.length` (part data): a device's own wire. No official figure exists; PF devices
  use 540 LDU (27 studs, measured on an XL motor), Powered Up 625 (25 cm). Every LDraw coil is
  the same shared subpart (u9190c01 / u9218c01), so the library can't tell them apart.
- New cable exits for Powered Up devices that had none, from where their coil starts.

## Behaviour

- **Drop**: the coil part is replaced, in the same undo step, by a `CURVE` of its family,
  `length=` its stock, plugs free where the part drew them, the far plug moved out along the
  coil so the wire bows instead of coiling. A plug dropped onto a socket sits on it. A device
  becomes its bare part with an id, its wire on it.
- **Cable action** (Shift+C): a lead gets its device's length; when it can't reach a PF socket,
  an extension (the shortest that reaches) goes between, its PF end on the socket and the
  lead's plug on its 9V end; to a 9V socket an adapter always goes between. An extension wire
  between two sockets has its 9V end on a 9V socket only. Too far apart even with the longest:
  refused, saying how far and how long the wires are.
- **Plug drag**: a plug goes only on sockets its end fits; a PF lead's plug dropped on a 9V
  socket brings the adapter.
- **Fixed length**: any curve with `length=` reaches no further (end drags, moving parts let
  go and say so). `U` / `I` step through the stock.
- **Slack**: a fixed-length wire whose plugs are closer than its length bows out through a bow
  point made at layout time (`Curve::bowed`), not kept in the file. The point sits beside the
  middle, the way both plugs face, as little out as lets the length fit.

## Stacking, wires on the floor (follow-up)

- **Plug tops in cables**: a cable's member draws its plugs; `curve_ui::member_plugs` reads them
  and `cable_tops` gives each PF plug (58124c01/c02, 2 ways) and 9V plug top (6625c01, 4 ways)
  a seat 16 LDU above it. `part_ends` offers them as sockets; a plug in a cable counts as taking
  a seat. The end goes `on=` the cable's piece id (`c1.0`): `helpers::ensure_id` gives a
  generated part its piece id instead of an id line inside the generated block. A plug is not
  offered its own cable's tops. Power: `controls::nets` already joins `on=c1.0` to `c1`.
- **Wires rest on the floor** (Drive mode, `Shift+W`) was removed: a wire keeps its saved shape
  until it moves (see `swept-curves.md`, "Keeping the saved shape"). To lay one on the floor,
  hold *Relax* while editing it (`flex-editing.md`, "Relax"): weight per family (`sag` in
  `flex.ron`), the floor, and the part's length kept.
- **Save back**: Keep pose saves the moved rods' shapes as guide points (as it does hoses); the member
  is saved in the file and stays on reload (checked: reloaded and saved again, identical).

## Not done

- The bow ignores other parts: a wire may pass through a part beside it.
- An adapter's free PF end is laid between the two parts once; it does not follow when the
  regulator or the motor moves later (it is a free end).
- A device moved further than its own wire reaches lets go of its wire, as any part does: the
  wire stays on the socket and the device comes off it.
- A cable's free end (a plug on nothing) stays where it was laid when wires drop: it does not fall
  to the floor itself.
- The 22168 light and other lights with two leads, NXT / EV3 and other systems: not covered.
- Lead lengths are estimates (PF 540 LDU, Powered Up 625): no official figures.

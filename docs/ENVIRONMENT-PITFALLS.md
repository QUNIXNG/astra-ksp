# Local environment pitfalls (KSP + kRPC + the bridge)

Troubleshooting notes for running ASTRA against this machine's KSP setup. Every entry here was
confirmed against a live game, not assumed — the source missions are linked. When a new
quirk survives a retry, add it here instead of leaving it in a mission retro.

## `vessel.flight()` with no argument reports zero speed

This is not a bug — it is the kRPC contract. A bare `vessel.flight()` defaults to the vessel's
surface reference frame (origin at the centre of mass, moving with the craft), so the craft's
speed relative to itself is zero by definition: `speed`, `vertical_speed`, `horizontal_speed`
and `velocity` all come back exactly (0, 0, 0) in every situation. Verified by probe
(`orbit.radius` differencing matches `flight(body.non_rotating_reference_frame).vertical_speed`
to 0.003%) and by the upstream report krpc#444 (closed, works-as-intended).

Always pass a frame:

- `vessel.flight(body.reference_frame)` — ground-relative vertical/horizontal speed;
- `vessel.flight(body.non_rotating_reference_frame)` — orbital speed, identical to `orbit.speed`.

Never rely on the bridge's `/state` for this either: it does not expose a `vertical_speed` field
at all.

Related: `activate_next_stage()` called while the game is paused makes the kRPC client process exit
silently (no exception, no output). Unpause first.

## The bridge's `/revert` has a limited budget

After roughly the 4th revert in one flight the HTTP endpoint answers 409 and further reverts must be
done manually in the game UI. Plan missions as if each flight has ~4 free reverts.

## Restarting `astra serve` / killing the serve process

- edited serve code only takes effect after the process is restarted (killing it lets PiDeck pull it
  back up automatically);
- killing the serve process leaves the game paused — POST `/pause` afterwards to unpause, or the
  next tool call hangs on a frozen sim.

## The node attitude "stall" was aerodynamic, not MechJeb

First report (issue MuMech/MechJeb2#2843) claimed `mj_execute_node` stalls at ~25–30°. A vacuum
retest on the same vessel (103 km Kerbin orbit, **q = 0 Pa**, 500 m/s prograde node, throttle 0)
edisproved it: the node executor converged 33.5° → 0.07° in 5.6 s (peak 12.8°/s) and satisfied the
1° ignition gate. The original atmospheric test was turning at a steady 1.2–1.6°/s — misread as a
stall after cutting the sample at 45 s. Retraction posted as comment 7402796096; data:
`.scratch/diff_test_vac.log` (script `diff_test_vac.py`), atmospheric run in `.scratch/diff_test.log`.

`mj_execute_node` works; slow attitude convergence in atmosphere is the vessel/environment limit
below, not a controller defect. Lesson: before blaming a controller, sample until convergence or
clear divergence, and re-run the comparison in vacuum where aero torque cannot mask torque limits.

## High-speed aerodynamics defeat reaction wheels

Above ~300 m/s in atmosphere the aerodynamic torque (~3.7 MN·m on the probe launcher) dwarfs
reaction wheels + gimbal (~164 kN·m). kRPC ap and SAS cannot flip the vessel nose-first either way
(the launcher is dart-stable both ends). Expect attitude authority only below that; for descents,
parachutes re-orient the craft by themselves.

## Reverts are precious

Nine vessels were lost across the 2026-12-03 return campaign. Two of the losses were pure
diagnostic experiments that a second kRPC client probe would have avoided: when a failure repeats,
stop flying and instrument first.

## An interlock abort pauses the game, freezing kRPC autopilot readings

When `fly_until` / `fly_descent` stop on an interlock (flameout, impact,
part_lost) the bridge pauses the game to preserve the scene — with
`pauseMenuOpen: false`, so `/state` looks normal except `paused: true`. While
paused the kRPC autopilot advances zero physics frames: `ap.error` stays frozen
at whatever it was, which reads exactly like the "engaged but not turning" bug.
A 2026-12-04 probe run (second kRPC client, 1 Hz, `probe_ap.log`) showed err
frozen at 101° for 30 s of game-pause, then converging 101° → 24° in 18 s once
time resumed — the controller was healthy all along. Before diagnosing an
"unresponsive" autopilot, check `/state` → `paused`; the residual true stall is
the high-dynamic-pressure regime covered above. Probe pattern: run a second
krpc.connect client logging `ap.engaged/ap.error/head-vs-retrograde` at 1 Hz
while the mission runs, then align its timestamps against `/state` ut.

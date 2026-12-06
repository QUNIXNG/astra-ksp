<div align="center">

<img src="https://github.com/QUNIXNG/astra-ksp/raw/main/docs/media/banner.jpg" width="100%" alt="ASTRA, an AI flight crew for Kerbal Space Program">

English | [简体中文](README.md)

### Give an AI a running game of Kerbal Space Program, and it flies the mission itself.

79 MCP tools, one loop: observe → compute → decide → act → verify. The game pauses while the AI thinks.

[![KSP1](https://img.shields.io/badge/Kerbal%20Space%20Program-1.12.5-blue)](https://www.kerbalspaceprogram.com/)
[![Python 3.11+](https://img.shields.io/badge/Python-3.11%2B-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![MCP](https://img.shields.io/badge/interface-MCP-6f42c1)](https://modelcontextprotocol.io/)
[![kRPC](https://img.shields.io/badge/telemetry-kRPC%200.8.0-1f8fff)](https://krpc.github.io/krpc/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Release](https://img.shields.io/badge/release-source%20package%20(Python%20required)-orange)](#install)

[Install](#install) · [Fly](#fly) · [How it works](#how-it-works) · [Safety](#safety-and-side-effects) · [Tools](docs/TOOLS.md) · [Lessons](knowledge/lessons.md)

</div>

ASTRA turns KSP 1 into 79 MCP tools: instruments, calculators, direct controls and short control
reflexes. The AI uses them as astronaut and mission control — it reads the live part catalog,
designs a rocket, launches it, plans and executes the transfer, lands, sends a kerbal out to plant
a flag, and flies home.

Every number is computed from live telemetry. There are no mission scripts: the AI chooses target
altitudes, burn times, staging, landing sites and margins one decision at a time.

[Watch the flight reel](https://github.com/shoal-rat/astra-ksp/releases/tag/v2.0.0) · [Tool reference](docs/TOOLS.md) · [Architecture](docs/ARCHITECTURE.md)

## What it does

- **Design.** Search the loaded part catalog, inspect parts, and build a `.craft` file.
  `design_check` reports per-stage Δv, TWR, steering authority and electric power.
- **Fly.** MechJeb flies by default: `mj_maneuver` plans and flies an orbit change in one call,
  `mj_ascent` launches. `compute_*` estimates and cross-checks, `fly_burn` is for when one exact node
  matters, and `fly_until` flies a program the AI wrote itself.
- **Land.** `fly_descent` predicts a suicide burn by numerical integration, samples the terrain
  ahead (evenly spaced, a mandatory midpoint in every gap, then a bounded bisection of the stretches
  that drop or already sit high), cancels horizontal drift, hovers, and leaves SAS holding the
  settled lander. Pass `target_lat_deg` + `target_lon_deg` and it becomes a targeted landing: the
  brake and the terminal phase aim their horizontal thrust at the target through a minimum-energy
  (ZEM/ZEV) feedback, and the report says how many metres off it touched down. Leave them out and
  nothing changes — the lander settles on its current ground track.
- **Explore.** Control rosters and seats, EVA, jetpack hops, walking, flags and return to the
  capsule through a Harmony patch on the stock EVA controls.
- **Verify and record.** Burns report the Δv actually applied; launches report who is aboard;
  every tool call is written to `log.jsonl`, with decisions in `journal.md` and on an in-game
  CAPCOM panel (F8).

Published evidence: 473 calls across 8 flight logs, 5 completed and 3 deliberately aborted. The
first AI-designed crewed rocket reached an 80.3 × 79.6 km Kerbin orbit; the Duna lander touched
down at 1.22 m/s, 0.01 m/s sideways, 377 Kerbin days after launch. What went wrong along
the way is in [lessons](knowledge/lessons.md).

## Install

Requires:

- Windows and **Kerbal Space Program 1.12.5**
- **kRPC 0.8.0**, **MechJeb2**, **ModuleManager**, and **Harmony** (`GameData/000_Harmony`)
- Python 3.11+
- An MCP-capable model client, which decides the model.

This is a **flight system bolted to KSP 1.12.5**, not a portable agent platform: telemetry, control,
the part catalog, EVA and save/load all reach the game process through kRPC, Harmony patches and the
C# plugin in this repository, orbit changes go through MechJeb2, and the plugin is compiled on the
spot with the local .NET Framework `csc.exe`. Change the game version or drop any one of those
prerequisites and the code has to follow — `tests/test_krpc_contract.py` exists to catch exactly
that kind of breaking upgrade.

ASTRA finds KSP through Steam's `libraryfolders.vdf` and a running `KSP_x64.exe`. Set
`ASTRA_KSP_DIR` to override discovery.

**Download build (no git):** grab `astra-ksp-<version>-win64.zip` from
[Releases](https://github.com/QUNIXNG/astra-ksp/releases/latest), unzip it, and run one command in
that folder. It creates the venv, installs the dependencies, and builds plus installs the plugin:

```powershell
pwsh -NoProfile -File install.ps1
```

That zip is a **source package**, not a drag-and-drop executable: `install.ps1` builds the venv and
compiles the C# bridge with the local Python 3.11+ and .NET Framework `csc.exe`, so none of the
requirements above go away. Marketing assets (`docs/media`) and the history file (`docs/history`)
are deliberately left out to keep the download small — `tests/` is in and the installer pulls in
pytest, so `.venv/Scripts/python.exe -m pytest -q` works right after installing. Those assets live in
the repo; install from source below if you want them.

**From source:**

```bash
git clone https://github.com/QUNIXNG/astra-ksp.git
cd astra-ksp
python -m venv .venv
.venv/Scripts/python.exe -m pip install -e ".[media,test]"
```

Close KSP, then build and install the bridge plugin. This compiles against your KSP install with
the in-box .NET Framework compiler (`csc.exe`) and writes into `GameData/KspAutomationBridge/`:

```bash
.venv/Scripts/astra.exe bridge install
```

The bridge writes a bearer token to
`GameData/KspAutomationBridge/PluginData/bridge.cfg` on first start. The Python client reads it
automatically. Other local clients must send `Authorization: Bearer <token>`.

Optionally create a clean save and start the game. `newsave` copies settings and the roster from
an existing save (`--from` names its folder); on a Chinese KSP install the stock folder may be
`默认` rather than `default`.

```bash
.venv/Scripts/astra.exe newsave astra --from default
.venv/Scripts/astra.exe up --save astra
```

## Fly

There are two ways to use the same tool set.

- **MCP client (human flight director).** Open this folder in any MCP-capable client.
  `.mcp.json` starts the ASTRA MCP server and the bundled crew brief turns the session into
  the flight crew. For example:
  *"Land a kerbal on the Mun, plant a flag, and bring them home."*
- **Manual calls.** Keep control state between calls with the daemon:

  ```bash
  .venv/Scripts/astra.exe serve --http
  .venv/Scripts/astra.exe call telemetry detail=brief
  .venv/Scripts/astra.exe step 5 --repeat 12
  ```

  `astra step` is the decision boundary for flying by hand: run the game for a fixed number of
  **game** seconds (default 10, measured as UT, not wall-clock), stop it again, and print one line —
  altitude, vertical speed, apsides, stage, mass, throttle. The next slice is chosen from that line.
  Under time warp it shortens the poll and, when the warp is so coarse that a slice cannot be cut
  that fine, it refuses instead of pretending. `--no-pause` keeps the sim running for a stretch
  already known to be safe; `--json` is for scripts. `--repeat N` is a **batch**: N slices in one
  call with no chance to decide in between, so repeat the command for real per-slice decisions.
  It refuses to run under `ASTRA_PAUSE_STYLE=none`, since handing the pause back is the whole point.
  It exists because handing a long burn to an executor that only stops when its trigger fires,
  without reading the orbit in between, is how a 68 km ellipse once became an escape trajectory.

`astra tools -v` prints every tool. [`docs/TOOLS.md`](docs/TOOLS.md) is the same reference;
[`AGENTS.md`](AGENTS.md) shows how to register the server in other MCP clients.

## How it works

A language model needs seconds to answer; a rocket in the atmosphere does not wait. ASTRA pauses
the game whenever a tool returns, without opening KSP's ESC menu. Telemetry, node edits and control
changes still work while paused. Game time advances only during reflexes (`fly_*`), MechJeb calls
with `watch`, crew actions, staging, checkpoints and vessel switches.

A **reflex** is a 20 Hz control loop on kRPC streams, stepping up to 50 Hz in the last 500 m or above
20 kPa dynamic pressure. The AI supplies its stopping
condition — a metric such as `surface_altitude <= 6000` or an event such as `landed` — and the
reflex executes until that condition fires, an interlock trips, or a time bound expires. Interlocks
cover flameout, part loss, SOI change, overheating, impact risk, loss of control and low power.
They stop the reflex and return control; they never fly the vehicle themselves.

Tools are instruments, calculators, controls or reflexes. None flies a whole mission, and no
parameter default may encode a mission decision. The design rules live in
[`knowledge/doctrine.md`](knowledge/doctrine.md); the playbooks teach how to derive numbers, not
which numbers to enter.

```text
Model (MCP client)
  │  MCP · 79 tools · pause on every tool return
  ▼
astra (Python) — tools · reflex engine (~20 Hz) · physics · craft writer · journal · recorder
  │ kRPC 0.8.0: telemetry, control, nodes, warp
  │ KspAutomationBridge 2.3.0: part database, EVA, MechJeb, pause, CAPCOM, recorder
  ▼
KSP 1.12.5 + MechJeb2 + ModuleManager + Harmony
```

## Safety and side effects

- The bridge listens only on `127.0.0.1:48500`. It requires the bearer token described above, but
  the token is not an OS sandbox: software running as the same user can read `bridge.cfg`. Do not
  expose the port or publish the token.
- Loading a save writes it back as `persistent.sfs` before the scene starts, matching KSP's stock
  load dialog. `game_load_save` reports `persistent_save_overwritten: true`. Switching vessels and
  leaving flight can also write the persistent save.
- `game_launch` refuses an occupied launch site unless called with `recover_site=true`; the old
  craft is then recovered explicitly, not silently.
- Use a dedicated save for unattended experiments. Checkpoints are helpful, but a bad restore can
  still discard progress made after it.
- The bridge controls the game through KSP internals (kRPC, Harmony, MechJeb). Keep backups of
  anything you cannot afford to lose.

The full boundary — what listens, the token, the DNS rebinding guard, and what is deliberately left
unprotected — is in [`docs/SECURITY.md`](docs/SECURITY.md).

## Filming

The bridge reads frames back off-screen and pipes H.264 to ffmpeg. Each recording directory holds
`video.mkv`, `frames.csv` and `marks.csv`; the AI's paused deliberation is never filmed. The
`media` extra installs ffmpeg, or an existing `ffmpeg` on `PATH` can be used.

```bash
.venv/Scripts/astra.exe record --dir recordings/my-flight
```

## Repository layout

| Path | Contents |
|---|---|
| `src/astra/` | MCP server, tools, kRPC/bridge clients, physics, craft writer, reflex engine, agent runner |
| `csharp/KspAutomationBridge/` | KSP plugin: part database, EVA, MechJeb, scene/pause control, CAPCOM, screenshots, recorder |
| `knowledge/` | doctrine, playbooks and accumulated flight lessons |
| `docs/` | architecture, bridge API, generated tool reference, mission logs and media |
| `tests/` | offline tests, including a closed-loop landing simulator |

## Development

```bash
.venv/Scripts/python.exe -m pytest -q
```

That one command runs both offline suites (`tests/` plus `csharp/KspAutomationBridge/Tests/`, which
drives the bridge contract through `BridgeTestHost.cs` over real HTTP) — about 760 tests, no game
required.

Releasing, packaging and the acceptance steps are in
[`docs/RELEASE_CHECKLIST.md`](docs/RELEASE_CHECKLIST.md); the security boundary is in
[`docs/SECURITY.md`](docs/SECURITY.md).

Tests never launch, load, save, warp or modify the game. Read
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) before adding a tool. In short: tools are synchronous
functions registered with `@tool("<group>")`, every parameter is described for the AI, results use
SI units, expected failures raise `AstraError(message, hint)`, and defaults must not encode mission
decisions. [`docs/BRIDGE_API.md`](docs/BRIDGE_API.md) documents every bridge endpoint; regenerate
the tool reference with `astra tools --markdown`.

## Credits

Built on [Kerbal Space Program](https://www.kerbalspaceprogram.com/),
[kRPC](https://krpc.github.io/krpc/), **MechJeb2**, **ModuleManager**, **Harmony**, the
[Model Context Protocol](https://modelcontextprotocol.io/) Python SDK, pydantic, Pillow,
and **imageio-ffmpeg**.

This is a fork of [shoal-rat/astra-ksp](https://github.com/shoal-rat/astra-ksp). The upstream
project and its flight logs remain the source for the original design and evidence.

## License

MIT. Copyright (c) 2026 Weike Zhang. See [LICENSE](LICENSE).

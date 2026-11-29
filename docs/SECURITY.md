# Security boundaries

ASTRA drives a single-player game on the machine you run it on. There is no server, no account and
no remote API. This document says exactly what opens a socket, what protects it, and what is
deliberately left open.

## What listens

| Surface | Address | Auth | Opened by |
|---|---|---|---|
| kRPC | whatever the kRPC mod is configured for (default 50000/50001) | none | the kRPC mod, **not** ASTRA |
| Bridge (KSP plugin) | `127.0.0.1:<port>`, default 48500 | bearer token | `csharp/KspAutomationBridge/Bridge.cs` |
| MCP daemon (`astra serve --http`) | `127.0.0.1:48600` (`ASTRA_DAEMON_PORT`) | none | `src/astra/server.py` |
| MCP over stdio (`astra serve`, the `.mcp.json` default) | no socket at all | n/a | the MCP client |

The plugin's port is read from `GameData/KspAutomationBridge/PluginData/bridge.cfg` (`port = N`),
falling back to `Bridge.DefaultPort`.

## The bridge

**Loopback only.** The listener is started on `IPAddress.Loopback` — `Bridge.cs:92`. There is no
option to bind another interface; a remote host cannot reach it even with the token.

**Token.** On first run the plugin generates 32 bytes from `RandomNumberGenerator` and stores them
as hex in `bridge.cfg` (`Bridge.cs:168-195`, `BridgeSecurity.NewToken`). Every request must carry
`Authorization: Bearer <token>`; a missing or malformed header is a 401 (`Http.cs:976`). The
comparison is constant-time over an equal-length string (`BridgeSecurity.FixedTimeEquals`), so the
token cannot be guessed by timing.

**Fail closed.** If the token cannot be written to disk, the HTTP server is not started at all:
"never expose an unauthenticated control server if the token cannot be persisted"
(`Bridge.cs:70-71`). `BridgeSecurity.IsAuthorized` returns true for an empty expected token, which
exists only for the offline test host — the game plugin always creates one.

**DNS rebinding guard.** Requests whose `Host` header is not `127.0.0.1`, `localhost` or `::1` are
refused with 403 (`Http.cs:879-901`). Without it, a web page could point a hostname it controls at
127.0.0.1 and read bridge responses, since a "simple" cross-site GET needs no preflight.

**The client refuses non-local bridges.** `Bridge.__init__` raises if `ASTRA_BRIDGE_URL` is not a
`127.0.0.1`/`localhost` URL (`src/astra/bridge.py`), so a prompt injection cannot redirect ASTRA's
own control traffic to another machine.

## What is deliberately not protected

- **No TLS.** The traffic never leaves the loopback interface, so there is nothing to intercept on
  the wire; adding TLS would only create a certificate to distribute.
- **The token is a plain file.** Any process running as your user can read `bridge.cfg` and control
  the game. This is the same trust level as the save files themselves.
- **The MCP daemon has no auth.** `astra serve --http` binds loopback and accepts any local client.
  Use the stdio mode (the default in `.mcp.json`) if you want no socket at all.
- **kRPC is the mod's own exposure.** ASTRA neither configures nor authenticates it. If kRPC is
  bound to `0.0.0.0` in its settings, that is a wider hole than anything in this repository and
  worth fixing there.
- **The bridge can do whatever the game can.** Warp, staging, EVA, saving and loading are all
  first-class endpoints. That is the point of the tool; the boundary is the token, not a per-action
  permission list. Long-running reflexes can be cancelled from outside by creating the stop file
  (`ASTRA_STOP_FILE`, default `.cache/STOP`), which is how a human takes the controls back without
  killing the process.
- **There is no operating-system sandbox.** The plugin is a KSP add-on and the client is a Python
  process, so both run with your user's rights: file access, network access and the ability to read
  the token are the same rights your own shell has. An `astra serve --http` daemon is a local socket
  with no auth, and the token file has no ACL — anything running as you is inside the boundary. Run it
  as a user that has nothing else worth protecting if that matters to you.
- **The game's save files are not protected objects.** `game_load`, switching vessels and leaving the
  flight scene call `GamePersistence.SaveGame(..., SaveMode.OVERWRITE)` on `persistent.sfs`; reverting
  or loading past a point loses everything after it — exactly like the stock load dialog. `game_load_save`
  says so in its reply (`persistent_save_overwritten: true`). When this flies unattended, give it a
  save of its own and keep a copy of anything you cannot lose; checkpoints roll back, they do not
  restore progress written after the point you reload.

## Rotating or disabling

- New token: delete `authToken` from `PluginData/bridge.cfg` and restart KSP; the plugin writes a
  fresh one.
- Pin a token: set `ASTRA_BRIDGE_TOKEN` for the client — it takes precedence over the file.
- Disable the HTTP bridge entirely: remove the plugin DLL from `GameData/KspAutomationBridge/`.
  ASTRA then reports the bridge as unreachable on any tool that needs it. kRPC read-only tools
  keep working, which is not enough to fly, and is worth knowing before you debug it.

## Reporting

Open an issue with the affected version (`astra tools --json` prints the tool surface; the bridge
logs its version to `KSP.log` on startup). Do not paste `bridge.cfg`, tokens or save files into an
issue.

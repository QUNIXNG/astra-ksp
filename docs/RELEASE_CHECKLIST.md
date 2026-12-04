# Release checklist

Run top to bottom before tagging. Each step names the command and what the output has to say; if a
step is skipped, say so in the release notes rather than leaving it implied.

## 1. Decide the version and whether the bridge changed

- Version lives in exactly one place: `version = "x.y.z"` in `pyproject.toml`. Nothing else is
  generated from it, so grep for the previous version before bumping:

  ```bash
  rg -n "<previous version>" --glob '!.git' --glob '!docs/history/**'
  ```

- The bridge has its own version in `csharp/KspAutomationBridge/Properties/AssemblyInfo.cs`
  (`AssemblyVersion` / `AssemblyFileVersion`). Bump it only when C# changes. A Python-only release
  keeps the bridge version, and the CHANGELOG must say so — an existing install then needs nothing
  rebuilt.

## 2. Sync the two READMEs

`README.md` (Chinese) and `README.en.md` (English) are separate files, not a translation pipeline.
Both must be updated in the same commit:

- version-independent facts: tool count, prerequisites, install commands, test command;
- the tool count is not a fact you remember — it is the number in `docs/TOOLS.md`'s header
  (`NN tools in 9 groups`) after step 3. `test_docs_contract.py` fails if that file is stale, so
  let the test tell you the real number.
- section structure: the anchor list at the top of each file must resolve, so a renamed section
  means editing both the heading and the link.

## 3. Regenerate the tool reference

```bash
.venv/Scripts/python.exe -m astra tools --markdown > docs/TOOLS.md
```

Commit the result. The contract test compares this file against the live registry with line endings
normalized, so a CRLF file on Windows is fine — but commit it, do not leave a dirty tree.

## 4. Tests and lint

```bash
.venv/Scripts/python.exe -m pytest -q
.venv/Scripts/python.exe -m ruff check .
```

`pytest -q` runs both offline suites (`tests/` and `csharp/KspAutomationBridge/Tests/`) — about 760
tests, no game needed. Anything skipped must be a documented skip (`pytest.skip` with a reason), not
a collection error. Step 7 expects a *different* count from this one; the package ships fewer tests.

### If MechJeb2 moved

MechJeb2 is a development build that is rebuilt often, and the bridge is compiled against its
assembly (`using MuMech;` plus a `Reference` to `GameData/MechJeb2/Plugins/MechJeb2.dll`) — nothing
here is reflection. So when MJ changes, rebuild before releasing and before flying:

```bash
.venv/Scripts/python.exe -m astra bridge build     # a moved type or member fails here, at compile time
.venv/Scripts/python.exe -m astra bridge install   # KSP must be closed; the dll is memory-mapped
```

Check the deploy by hash, not by file time: `csharp/build/KspAutomationBridge.dll` against the copy
in `GameData/KspAutomationBridge/Plugins/`. Do not compare with an older release’s hash — `csc`
embeds a fresh MVID, so two builds of the same source differ.

Then in game: `mj_status` (it walks every autopilot module, so a renamed or removed module shows up
first) and one `mj_plan` with `place=false`. A bridge built against a different MJ generation
compiles fine and fails only at run time, with `MissingMethodException` or `TypeLoadException`.

That is the smoke test. The acceptance test is to fly each of the three control tools once, because
they fail in ways `mj_status` cannot show:

1. `mj_ascent` to an 80 km orbit. It does not ignite from the pad (the bridge stages once for it),
   and it reaches apoapsis by placing a circularization node for the node executor — a
   `control.throttle` of 0.00 at that moment means `LEAD`, not a stall. Its circularization
   reliably parks at roughly 96 × 64.6 km rather than a round orbit; topping that up is a
   ~11 m/s node, which is the right size for step 2.
2. `mj_execute_node` with that small node: it aligns, cuts off on its own criteria and removes the
   node when the remaining Δv is spent. Keep `autowarp` off below ~70 km — KSP refuses to warp
   there and the executor sits in `INITIAL_WARP` waiting for a time that never comes.
3. `mj_land` on a powered descent: expect a self-planned ignition, throttle closing with altitude
   and a touchdown near `touchdown_speed_mps`. It deploys the legs itself when its own
   `展开着陆架` toggle is on — do **not** use `vessel.control.gear` to check that: it is the gear
   action-group switch and reads `False` with all four legs `Deployed` (measured). Read
   `ModuleWheelDeployment.stateString` per leg instead, which is what `mj_land` reports back in
   `gears`, and never toggle deployed legs: one toggle drives the whole set and retracts it.

A craft without the TWR cannot test any of this: the lander needs TWR ≥ 1.5 at touchdown mass (a
single engine rated for the full stack's weight gives 0.7 and lands at 200 m/s).

## 5. CHANGELOG

Add a `## <version> — <date>` section at the top, grouped under **Added**, **Breaking changes** and
**Fixed and improved**. Breaking changes means: a tool's arguments or reply shape changed, a
documented behaviour changed, an environment variable or port moved, or the bridge had to be
rebuilt. Existing prompts and save files are written against those, so they belong at the top of
what a reader scans.

## 6. Build the package

```bash
pwsh -NoProfile -File scripts/package_release.ps1
```

It prints the file count, raw and zipped size, and the size of every top-level directory inside the
package. Check:

- `docs/media`, `docs/history`, `docs/video` and `scripts/showcase` are listed as left out, not
  included — they are repository assets, not runtime ones;
- no `__pycache__`, `*.egg-info`, `csharp/build` or `build/` in the package;
- the printed zip size is in the same ballpark as the previous release (the 2.3.1 package is
  ~0.71 MB zipped for ~2.3 MB of source).

## 7. Smoke-test the package, not the working tree

The package is what users download, so install and test the extracted copy with **its own** venv.
`<repo>/.venv` proves nothing here: it holds an editable install pointing at the working tree's
`src/`, so `import astra` resolves to the checkout, not to what the zip contains.

```bash
rm -rf /tmp/astra-pkg && mkdir -p /tmp/astra-pkg && cd /tmp/astra-pkg
unzip -q <repo>/dist/astra-ksp-<version>-win64.zip
cd astra-ksp-<version>
pwsh -NoProfile -File ./install.ps1 -SkipBridge        # creates ./.venv, needs PyPI access
.venv/Scripts/python.exe -m pytest -q
.venv/Scripts/python.exe -m astra tools --markdown | head -4
```

Check:

- `install.ps1` exits 0 and `pytest` exists in the venv it just created — the installer pulls the
  `test` extra, which is what makes the README's "`pytest` works right after install" true for a
  download, not just for a checkout with `dev`;
- the pip step really reached the index. A warm wheel cache can satisfy the install offline, so add
  `PIP_NO_CACHE_DIR=1` when you want the published versions proven;
- `pytest` reports 0 failed and no collection errors. Do not expect step 4's number: the package
  excludes `scripts/showcase`, so `tests/test_showcase_captions.py` skips at module level, before its
  16 tests are ever collected. On 2.4.1 the package printed **677 passed, 6 skipped** over **682
  collected**; the working tree prints **693 passed, 5 skipped** over **698 collected**. Both add up
  once the module skip is counted right: 682 = 677 + 5, and the sixth "skipped" is that one module,
  which pytest lists in the summary without counting it as collected (on the tree it is shipped, so
  698 = 693 + 5 and nothing is skipped wholesale);
- every skip carries a documented reason (`pytest.skip` with a message), not a collection accident;
- the tool header reads `77 tools in 9 groups` — read it from inside the packaged venv, since that
  is the registry a user actually gets.

If `install.ps1` or `pyproject.toml` changed, this run *is* their test; do not skip it.

## 8. Publish

- Upload both `dist/astra-ksp-<version>-win64.zip` and its `.sha256` (the script writes it in the
  format the earlier releases use: 64 lowercase hex characters plus CRLF).
- Copy the CHANGELOG section into the release notes, with **Breaking changes** kept verbatim.
- After publishing, download the asset once and compare hashes:

  ```powershell
  (Get-FileHash astra-ksp-<version>-win64.zip -Algorithm SHA256).Hash.ToLower()
  ```

## 9. What this checklist does not cover

- A live flight. Nothing here starts KSP; releases that change flight behaviour still need a real
  session before the tag, and the release notes should say which missions were re-flown.
- Mod compatibility beyond the pinned versions (KSP 1.12.5, kRPC 0.8.0, MechJeb2, ModuleManager,
  Harmony). `tests/test_krpc_contract.py` catches a kRPC upgrade at test time; nothing catches a
  MechJeb one except rebuilding the bridge, which fails at compile time if a type or member moved
  and at run time if one changed behaviour. Rebuild it after every MJ update; step 4 says how.

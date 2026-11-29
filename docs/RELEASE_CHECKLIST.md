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

`pytest -q` runs both offline suites (`tests/` and `csharp/KspAutomationBridge/Tests/`) — about 680
tests, no game needed. Anything skipped must be a documented skip (`pytest.skip` with a reason), not
a collection error.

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

The package is what users download, so test the extracted copy:

```bash
rm -rf /tmp/astra-pkg && mkdir -p /tmp/astra-pkg && cd /tmp/astra-pkg
unzip -q <repo>/dist/astra-ksp-<version>-win64.zip
cd astra-ksp-<version>
<repo>/.venv/Scripts/python.exe -m pytest -q
```

Expect the same pass count as step 4 minus skips, and no collection errors. A test that reads
something the package deliberately excludes must skip, not fail — that is what
`tests/test_showcase_captions.py` does for `scripts/showcase`.

If the release touches `install.ps1`, also run it from the extracted copy with `-SkipBridge` to
confirm the venv path works without KSP installed.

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
  Harmony). `tests/test_krpc_contract.py` catches a kRPC upgrade; nothing catches a MechJeb one.

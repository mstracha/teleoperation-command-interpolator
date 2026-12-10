# Delegated TCI QA command library

Use these commands for bounded defensive QA in the Teleoperation Command Interpolator repository. This Markdown file records visible, manually reviewed procedures. It grants no permissions and provides no bypass for approval requirements, sandboxing, or other security controls.

## Prerequisites and scope

- Start in the repository root. Confirm the requested files, permitted actions, and expected result before running commands.
- Use the installed x64 MSVC toolchain, Git, CMake, NMake, and CTest. The established local build tree is `out/build/task046-z7`, configured for NMake with testing enabled. If that tree or the toolchain is unavailable, report the blocker. Reconfiguring the tree or changing tools requires separate authorization.
- For a local commit, the originating Atlas campaign chat must provide the exact paths and commit message within the user's standing authorization. Creation and maintenance of this library are limited to `docs/QA_COMMAND_LIBRARY.md`.
- This workflow excludes network and hardware access, AgentWorkbench and ATS dispatch files, custom instrumentation, creation of PowerShell or CMD launcher files, pushes, history rewrites, deletion, and scope expansion. Obtain direct user authorization before any excluded action.

## Review status and diffs

Run these read-only commands from the repository root. Replace the example path with the exact authorized paths after `--`.

```text
git status --short --branch
git diff HEAD -- docs/QA_COMMAND_LIBRARY.md
git diff --cached --name-only
```

The status shows the current branch and working-tree changes. The diff against `HEAD` includes staged and unstaged changes to tracked paths. Git lists a new file with `??` until it is staged. Read a new Markdown file directly before staging it. If unrelated changes are already staged, leave the index alone and report the conflict.

## Check whitespace

```text
git diff --check
git diff --cached --check
```

Both commands should exit with status `0` and report no whitespace errors. The first checks unstaged tracked changes. The second checks staged changes and is required after staging a new file.

## Build with MSVC and NMake

Use the x64 Native Tools Command Prompt for Visual Studio and run from the repository root. On the established Windows installation, the first line initializes the same toolchain in an ordinary CMD session. Run the second line after initialization succeeds.

```bat
call "C:\Program Files\Microsoft Visual Studio\18\Professional\VC\Auxiliary\Build\vcvars64.bat"
cmake --build out/build/task046-z7
```

Initialization reports `Environment initialized for: 'x64'`. A successful build exits with status `0` after all targets are built. Run CTest only after a successful build so the tests exercise current binaries.

## Run CTest

Run the full registered suite with this command.

```text
ctest --test-dir out/build/task046-z7 --output-on-failure --no-tests=error
```

For a focused run, list registered names and select the exact test with an anchored expression. This example selects `CommandRingBufferTests`.

```text
ctest --test-dir out/build/task046-z7 -N
ctest --test-dir out/build/task046-z7 -R "^CommandRingBufferTests$" --output-on-failure --no-tests=error
```

Success means CTest exits with status `0`, runs the intended test or suite, and reports zero failures. Record the observed totals. A focused run helps isolate a failure. Run the full suite before committing under the standing authorization.

## Stage and commit exact paths

Start with an empty staging area. After reviewing the intended changes and passing the full suite, stage only the authorized paths. This example uses the library path and its initial commit message.

```text
git add -- docs/QA_COMMAND_LIBRARY.md
git diff --cached --check
git diff --cached --name-only
git diff --cached -- docs/QA_COMMAND_LIBRARY.md
```

Confirm that the staged path list matches the authorized path list exactly and that the staged diff matches the reviewed content. If either differs, stop before committing. With those checks complete, commit the named paths using the authorized message verbatim.

```text
git commit -m "docs: add delegated QA command library" -- docs/QA_COMMAND_LIBRARY.md
```

## Verify the commit and final status

```text
git log -1 --format=%H --name-only
git status --short --branch
```

The first command prints the full commit hash and the paths in the commit. Verify those paths against the authorization. A clean checkout shows a branch line with no entries beneath it. If unrelated changes were present at the start, report the actual final status and leave those changes in place.

## Report back

Provide a self-contained final report that the originating Atlas campaign chat can retrieve. Use an authorized delivery channel if one was specified.

```text
Objective and scope — [what was requested and which paths were in scope]
Finding and evidence — [what source review and tests established]
Files reviewed — [exact paths]
Files changed — [exact paths, or none]
Diff check — [pass or failure]
MSVC/NMake build — [pass, failure, or not run and why]
CTest — [full or focused, exact passed and failed totals, or why it was not run]
Remaining concerns — [specific concern or none within scope]
Commit — [full hash and exact message, or no commit]
Final Git status — [branch and clean status or remaining paths]
```

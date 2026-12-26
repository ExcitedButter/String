# String World repository contract

Read the root README before editing or committing. It defines architecture,
module boundaries, task documentation, validation and the commit protocol.
Apply nested AGENTS.md files in the directories you edit.

## Ownership and layout

- Keep exactly four code areas: `tasks/`, `String_World/`,
  `String_Agent/`, `Rendering/`. Do not add root-level task directories.
- Give each task one folder in `tasks/<group>/<id>/` with a README and a stable ID.
  Keep the directory in `tasks/README.md` up to date. Put related scenarios,
  seeds, views, controller variants and sensor data inside the same folder.
- Reusable physics, contact, materials, force/sensor models, acoustics and solver
  patches belong in `String_World/`. Do not bury a simulator update in a
  task folder or import task policies from solver code.
- Shared renderers belong in `Rendering/`; task camera presets remain with tasks.
  Reusable agent workflow belongs in `String_Agent/` (the Harness); its
  AGENTS.md applies there.
- Preserve the original solver implementation, licenses and reference manifest. Its manifest is a pinned
  provenance baseline, not a file to regenerate to make checks pass. Original
  bundled demos are retained baseline/regression material; new applications are
  managed under tasks. New extension paths are validated separately.

## Scientific and data boundaries

Preserve original object motions, time mapping, model boundaries and immutable
Event records. Do not silently rewrite recorded outputs or turn replay and
reconstructed sensor signals into claims of validated contact dynamics. New
research outputs/caches belong outside the repository (`SW_OUT`). Existing
curated evidence is not automatically loaded as a new task's answer. Use portable
checkout-relative paths or documented overrides, never personal absolute paths.

## Before completing a change

- Update root/task documentation when ownership, paths, interfaces or run commands
  change. A task README must state its backend/build, inputs, commands, outputs,
  acceptance checks and limits; distinguish scene code from reusable solver code.
- Inspect the task inventory with `python3 -B tasks/run.py --list`. Check the
  affected plans, run the relevant tasks and verify the links in changed docs.
  Keep standalone test scripts outside the release and preserve runtime checks.
  Changes to numerics need the affected backend's physical regression checks.
  Report missing dependencies or checks not run; never invent success.
- Inspect `git status`, `git diff --check` and staged changes. Stage only related
  source/docs/curated fixtures, not run outputs, caches, environments or binaries.
- Use `<type>(<scope>): <imperative summary>` as described in README. For code or
  migration commits, include Changes, Validation, Limits and Data in the body;
  `.gitmessage` is a template. Keep task and solver changes separately reviewable
  and preserve branch ancestry/contributor attribution when integrating work.

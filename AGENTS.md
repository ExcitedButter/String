# String World repository contract

Read the root README before editing or committing. It defines architecture,
module boundaries, task documentation, validation and the commit protocol.
Apply nested AGENTS.md files in the directories you edit.

## Ownership and layout

- Keep exactly four code areas: `Objects/`, `String_World_Solver/`,
  `String_World_Harness/`, `Rendering/`. Do not add root-level task directories.
- Every maintained task/scenario/policy belongs in `Objects/`: bimanual tasks in
  `Objects/bimanual/`, audio tasks in `Objects/audio_signal/`, tactile scenarios
  in `Objects/tactile/{fem,mujoco}/`. The name is Objects, not Object.
- Each task has its own folder/README or a named family README section with a
  stable task ID, config/assets, run command and checks. Keep the task index
  current; seeds, views and parameter variants do not become duplicate tasks.
- Reusable physics, contact, materials, force/sensor models, acoustics and solver
  patches belong in `String_World_Solver/`. Do not bury a simulator update in a
  task folder or import task policies from solver code.
- Shared renderers belong in `Rendering/`; task camera presets remain with tasks.
  Reusable agent workflow belongs in Harness; its AGENTS.md applies there.
- Preserve the original solver snapshot and licenses. Its manifest is a pinned
  provenance baseline, not a file to regenerate to make checks pass. Original
  bundled demos are retained baseline/regression material; new applications are
  managed under Objects. New extension paths are validated separately.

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
- Run `python -B Objects/validate_repository.py` and the relevant tests; for a
  layout change also run `python -B -m unittest discover -s Objects/tests`.
  Changes to numerics need the affected backend's physical regression checks.
  Report missing dependencies or checks not run; never invent success.
- Inspect `git status`, `git diff --check` and staged changes. Stage only related
  source/docs/curated fixtures, not run outputs, caches, environments or binaries.
- Use `<type>(<scope>): <imperative summary>` as described in README. For code or
  migration commits, include Changes, Validation, Limits and Data in the body;
  `.gitmessage` is a template. Keep task and solver changes separately reviewable
  and preserve branch ancestry/contributor attribution when integrating work.

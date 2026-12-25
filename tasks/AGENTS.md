# Tasks

Keep one top-level directory per task. Put the scene, policy, small inputs,
checks and README in `tasks/<id>/`. Group seeds, cameras, media, sound and
touch variants under that same ID. Update the task directory in `README.md`.

Document the goal, stable ID, dependencies, commands from the repository root,
output location, checks and limits. Shared simulator and sensor code belongs in
`String_World/`. Shared viewers and render helpers belong in `Rendering/`.
Follow the root README and AGENTS.md for validation and commit requirements.

Write new runs outside the checkout under `SW_OUT`. Preserve original Event and
Schema records and timing. Historical `out/` folders describe the archived runs.
Keep checksums used by the downloader next to the corresponding replay.

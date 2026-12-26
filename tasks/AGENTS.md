# Tasks

Keep one directory per task within its group. Put the scene, policy, small inputs,
checks and README in `tasks/<group>/<id>/`. Group seeds, cameras, media, sound and
touch variants under that same ID. Update the task directory in `README.md`.

Document the goal, stable ID, dependencies, commands from the repository root,
output location, checks and limits. Shared simulator and sensor code belongs in
`String_World/`. Shared viewers and render helpers belong in `Rendering/`.
Follow the root README and AGENTS.md for validation and commit requirements.

Use daily_life for the 35 everyday tasks, Olympics for basketball and biology for surgery (Demo 12).
Publish each new task only after the owner confirms completion. Keep energy,
Plato (PULATO) and films outside the public task tree. Keep temporary checks
and standalone test scripts outside the release. Preserve runtime validation.
Use daily_life/tactile for the 19 touch and bimanual tasks. Keep the ID and
external output path stable when changing groups.
Keep unfinished projects outside the release. Put only reviewed playback clips
in Git. Keep the A1–A5 basketball cuts together under basketball/videos/.

Write new runs outside the checkout under `SW_OUT`. Preserve original Event and
Schema records and timing. Historical `out/` folders describe the archived runs.
Keep checksums used by the downloader next to the corresponding replay.

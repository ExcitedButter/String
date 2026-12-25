# Tasks and object assets

Follow root README/AGENTS.md. Put new tasks in an existing family or a clearly
named Objects subdirectory. Keep each task's scene, policy, inputs, small configs,
evaluation and README together. Put reusable solver/sensor code in
String_World_Solver and shared renderers in Rendering. The canonical imported
families are bimanual/, audio_signal/, tactile/fem/ and tactile/mujoco/.

Each task must have either a dedicated folder/README or a named section in its
family README with its stable ID, config/assets, runner and checks. Link each
entry from the family task index and keep Objects/README.md's directory current.
Shared runners are allowed; seeds, notes and camera views are task variants.

Use the task README fields required by the root README and portable paths.
New raw results go outside the checkout under SW_OUT; imported out/ files are
curated historical evidence. Preserve every existing Event/Schema and its input,
model and timing boundaries. An imported result is not a newly passed check.

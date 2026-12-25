# G1 body with Sharpa Wave hands

`g1_sharpa.urdf` is written by `../build_g1_sharpa.py G1_DESCRIPTION_DIR`. It is used for drawing only (`../g1viz.py`); the
solver never loads it.

| Part | Source | Licence |
|---|---|---|
| Body: links, joints, limits and the meshes in `meshes/g1/` | Unitree G1, `g1_29dof_rev_1_0.urdf` from `unitree_ros/robots/g1_description` (https://github.com/unitreerobotics/unitree_ros) | BSD 3-Clause, text in `LICENSE.unitree_ros` |
| Hands: every link from `{left,right}_hand_flange` outward | this repository, `String_World_Solver/FEM/asset/robot/yam_sharpa` (meshes are referenced there, not copied) | as that folder states |

Changes to the G1 model: the rubber hands and the floating base joint are removed, and each Sharpa hand is fixed to
`{side}_wrist_yaw_link` by the joint `{side}_wrist_to_sharpa` at 4.55 cm along the forearm. The mount is our choice, not a
published adapter: fingers along the forearm, palms facing each other, thumbs up when the forearms point forward.

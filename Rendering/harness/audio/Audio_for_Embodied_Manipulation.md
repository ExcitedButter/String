# How does sound change a robot’s next move?

If two images look almost identical but the sounds differ, **should the robot choose different actions?** A thud during transport can send it back to retrieve a part. A rattle can tell it which box to carry. A changing stream of impacts can tell it when to stop pouring. These decisions test recovery, selection and closed-loop control.

## From tabletop experiments to mobile manipulation

| Scene | What the robot can infer | Published evidence | A mobile experiment to try |
|---|---|---|---|
| An object falls during transport | Impacts and bounces can signal a loss outside the camera view and suggest where to search first. | A real arm used partial visual trajectories and impact sounds to find and retrieve a block. A separate room-scale simulation tested identification and localization of fallen objects. [1][2] | Remember the direction, return to search, pick up the missing part and finish the delivery. |
| Running water or a doorbell | The sound can identify the destination, the object and the action. Go to the sink to turn off the tap or to the door to open it. | Habitat-Echo simulated both tasks. A two-source setting also required handling events in a specified order. [3] | Place the sources in separate rooms. Score navigation, action choice and completion independently. |
| A loose part inside one of several opaque boxes | The boxes are silent at rest. After shaking one, the robot can take it or put it back and inspect another. | S2A2 tested active shaking to find a sound source. HEAR tested a real robot shaking a bottle to infer its contents. [4][5] | Pick boxes from different shelves, inspect them and carry the target to a workbench. |
| Coffee brewing in a moka pot | A sputter near the end of brewing can signal the transition from waiting to pouring while the pot looks much the same. | HEAR tested this transition on a real arm in its Moka Coffee task. [5] | Let the robot prepare another station and return to the pot when it hears the sputter. |

## How much can audio help with control?

### When should the robot stop pouring?

In *See, Hear, and Feel*, an arm poured **40 g** of beads from containers that initially held 60 g or 100 g. Vision helped align the openings. As the receiving cup filled, the impacts changed. The authors used a contact microphone attached to the object and ran ten trials at each starting weight. [6]

| Policy input | Mean weight error, lower is better |
|---|---:|
| Vision | 40.87 g |
| Vision + Audio | 15.20 g |
| Vision + Touch | 5.58 g |
| Vision + Audio + Touch | **1.41 g** |

Adding audio to vision and touch reduced the reported error from **5.58 g to 1.41 g**. These measurements come from a tabletop experiment with contact sensing. A mobile robot using far-field microphones would need its own evaluation. [6]

### Tool use and occluded contacts

| Physical robot task | Decision | Published observation |
|---|---|---|
| Erase a whiteboard | Is the eraser rubbing the surface or hovering just above it? | In *ManiWAV*, the vision-only policy sometimes hovered or pressed too hard. The full policy with contact sound improved success from **40% to 85%**. [7] |
| Flip a bagel with a spatula | Did the edge hit the side or slide underneath? | The robot should reposition the spatula in the first case and lift it in the second. *ManiWAV* used this task to illustrate how sound distinguishes contact modes. [7] |
| Pack a crowded bin | Did the object hit an obstacle hidden behind the wall? Which direction should the robot move? | *See, Hear, and Feel* reported that hard impacts signaled contact and touch indicated tilt. A robot can move around a plate and gently compress a towel. [6] |

## Two proposed experiments

### Recover a dropped part and resume delivery

Ask the robot to deliver the parts on a tray to a workbench. At a random time, let one part fall outside the camera’s field of view. By the time the robot stops and turns, the impact may be over. It must remember the direction, search, grasp the part and resume delivery. This combines tabletop recovery and room-scale localization in a single mobile task. [1][2]

| Condition | Expected behavior | Capability under test |
|---|---|---|
| A part falls and bounces left | Stop, search left first, pick up the part and resume | Detection, direction and recovery |
| Parts collide and stay on the tray | Continue carrying the tray | Distinguishing a collision from a loss |
| Another object falls nearby while the load stays intact | Check the load and continue | Assigning an impact to its source |

Measure complete deliveries, missed drops, unnecessary interruptions, correct initial search directions and successful re-grasps. Compare stereo, muted and channel-swapped inputs. If swapping channels changes the first search direction but leaves drop detection stable, the experiment can separate spatial localization from event detection.

### Shake, select and deliver a box

Ask the robot to deliver the box containing a loose part. Use two visually identical opaque boxes. Match the total weight with a fixed mass in the second box, randomize positions and keep both boxes silent at rest. Let the robot choose which box to inspect first and generate evidence by shaking it. This design draws on active listening in S2A2 and HEAR. [4][5]

Measure selection accuracy, mean number of inspections, incorrect pickups and complete deliveries. Log the decision after each shake to distinguish a policy that uses the new evidence from one that always inspects both boxes in a fixed order.

The drop task tests memory, spatial search and recovery. The box task offers a lower-cost way to control location, mass and visual cues while testing whether sound changes target selection.

## Papers and projects

1. Bu & Huang. [Object Permanence Through Audio-Visual Representations](https://arxiv.org/abs/2010.09948).
2. Gan et al. [Finding Fallen Objects via Asynchronous Audio-Visual Integration](https://openaccess.thecvf.com/content/CVPR2022/html/Gan_Finding_Fallen_Objects_via_Asynchronous_Audio-Visual_Integration_CVPR_2022_paper.html). CVPR 2022.
3. Ju et al. [From Instruction to Event: Sound-Triggered Mobile Manipulation](https://arxiv.org/abs/2601.21667).
4. [S2A2: Audio-Visual Imitation Learning for Manipulation Tasks Using Acoustic Spatial Information](https://azuma413.github.io/projects/s2a2/).
5. [Towards the Vision-Sound-Language-Action Paradigm: The HEAR Framework for Sound-Centric Manipulation](https://hear.irmv.top/). Project and physical demonstrations.
6. Li et al. [See, Hear, and Feel: Smart Sensory Fusion for Robotic Manipulation](https://proceedings.mlr.press/v205/li23c/li23c.pdf). CoRL 2022. Table 3 reports the pouring errors.
7. [ManiWAV: Learning Robot Manipulation from In-the-Wild Audio-Visual Data](https://openreview.net/pdf?id=wSWMsjuMTI). CoRL 2024. Figure 6 shows the whiteboard results.

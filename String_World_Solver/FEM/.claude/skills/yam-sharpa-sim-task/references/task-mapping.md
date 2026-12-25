# Mapping a new task onto the recipe

Work through these eight questions before writing code; their answers are the design, and most failures
of the shuffle were answers that had been assumed instead of decided.

## 1. The objects and what they are made of

Which things deform, which are fixed, which must move rigidly? Deformable things are `cloth` shells
(cards, strips, laces, sheets) or `tet` bodies (soft balls, pads); fixed things are static `tri` colliders
(a shoe, a board, a tray); anything rigid that must move is a keyframed collider driven by the IK (the
hands) or by a scripted keyframe file. There is no rigid-body dynamics and no object pushes the hands
back. Choose materials from `references/scene-config.md` and test each object alone first (resting,
hanging, folded) for a minute of GPU time.

## 2. The fixtures and the frame

Place the task in the rig frame: table at z = 0, the workspace around y = 30 cm, the two hands mirrored
about x = 0. Fixtures that both hands work on sit on the centreline; things one hand holds and the other
works on need the arms' reach checked early with a throwaway key-pose solve (`solve_multi` from the
preshape, filter by table clearance). The arms' comfortable reach at table height is a band around the
bases; a palm facing the table edge is not reachable there (lessons item 3).

## 3. The contacts

For each phase, which hand part touches which object surface, and with what face? Fingertip pads
(`<finger>_DP`, pad normal), the thumb pad or tip, the backs of the phalanges, the palm. Write each contact
as a Point target on the link plus an Axis for the pad normal, and remember the contact surfaces are round:
a fingertip is a 16 mm bulb; its vertical band is a few millimetres high. A pinch (thumb pad against a
finger pad) holds a strip by friction when the gap between the two prescribed pads equals the strip's
thickness plus the contact offset (`d_hat`); set that gap in the IK from the object's thickness, and give
the pinch a friction of 0.7-1.0 on both colliders.

## 4. The grasp formation

Decide which object vertices are prescribed while the grasp forms and when they are released (two stages,
the inner ones first). For a lace end pinched between two pads: the rows under the pads ride the thumb
pad for the first second; for a card packet: the two upper rows ride the thumb. The release step is the
first step the task is physical, and it goes into the README's one-line statement.

## 5. The phases

List them with a verb, a duration and a hand (reach 2 s, approach 1 s, grasp 0.4 s, lift, thread, pull,
release, withdraw, home). Each becomes a segment of the schedule and a frame range to measure. Phases that
touch objects move at constant speed (`cruise`); free motions with min-jerk. Nothing faster than about
5 cm/s while in contact: the shipped push runs at 5 cm/s, the riffle slide at 0.8 mm/s.

## 6. What to measure per phase

Before the first run, write the number that says the phase worked: the object's vertices that moved, a
height, a gap, a count (cards released, eyelets threaded), an alignment (edges within x mm). Put it in a
small script run on `x_<step>.npy` (start from `scripts/body_state.py`), so every run is judged the same
way and the user reads a table, not a feeling.

## 7. What can go wrong (and is known)

Read `references/lessons.md`. The recurring ones: a prescribed hand pinches something (abort), a round
surface sorts objects by height instead of pushing them, friction glues a released object to a held one,
a straight object leans and topples instead of leaving, the hand dips into the table to reach a face.

## 8. The honest statement

One sentence for the README: what is prescribed (the grasp's formation, for how many frames), what is
physical (everything after), and what the result is in numbers. If part of the task could only be done
by scripting (a knot, a thread through a hole), say so rather than hiding it in a keyframe file.

---

## Worked mapping: "lace up a shoe with the YAM + Sharpa"

- **Objects**: the shoe is a static `tri` collider (its upper with the eyelet holes, friction 0.5); the lace is
  a `cloth` strip (6 mm wide, 1.5 mm thick, `self_collision: true`, friction 0.4 against the shoe, 0.8-1.0
  against the pads), long enough to thread. Test the lace alone: it must hang through an eyelet and slide
  when pulled by a prescribed vertex before any hand exists.
- **Contacts**: each lace end is pinched between the thumb pad and the index pad (gap = 1.5 mm + `d_hat`),
  the pad normals facing each other. Threading uses the lace's own stiffness: the pinched end is pushed
  through the eyelet along the hole's axis, released, and re-pinched on the other side by the other hand.
- **Grasp formation**: the lace vertices under the pads ride the thumb pad for the first second after the
  pads close, then are freed in two stages; from then on the pinch holds by friction alone.
- **Phases per eyelet pair**: approach above the eyelet, pinch the end, insert (constant speed along the
  hole axis, 2-3 cm), release, regrasp from below with the other hand, pull through (constant speed, the
  length that must pass), tension (a short pull along the shoe's axis), release; then the next pair.
- **Measurements**: lace vertices on each side of each eyelet's plane (threaded or not), the lace's tension
  as the distance between its anchored end and the free end, slip of the pinched vertices relative to the
  pads during a pull (more than 2 mm per pull means the pinch is too weak: more friction or a tighter gap).
- **Likely trouble**: the pinch slipping under a long pull (friction, gap), the lace end buckling at the hole
  instead of entering (insert slower, from closer, with a stiffer lace or a shorter free length past the
  pads), the fingers of the two hands colliding at the regrasp (check `arm_gap_exact_cm` per phase), the
  pads pinching the lace against the shoe's upper (an infeasible configuration: approach from above the
  hole, not along the shoe).
- **Honest statement**: "the lace is prescribed only while each pinch forms (N frames per grasp); every
  insertion, pull and release is contact and friction; k of the 2m eyelets were threaded, the lace slipped
  x mm per pull".

## Worked mapping: "fold a cloth sheet in half"

- A `cloth` sheet (30 x 30 cm, 0.5 mm, `self_collision: true`) on the mat; two pinches at two adjacent
  corners (one per hand), lift to 8 cm, carry over the far edge in an arc (constant speed), lower, release,
  press flat with the backs of the fingers (flat surfaces, lessons item 2), withdraw.
- Measure: the corners' height, the fold line's position against the sheet's midline, the sheet's maximum
  height after the press, the overhang of the top layer past the bottom one.

## Worked mapping: "stack loose cards into one squared deck"

- The shuffle's last phase alone: cards flat on the mat, the hands push from both sides with a tall flat
  surface. Measure the deck's length and width and the outer-edge spread per card. The round fingertips
  stop at a deck length of about 150 mm (lessons items 2 and 17); a squared deck needs the flat backs of
  the fingers or a flat tool.

## Worked (and built) mapping: "pack a plastic bag" (tool/ik/gen_bag_motion.py, tool/gen_bag_pack.py, 2026-11-03/04)

- **Objects**: the bag is one `cloth` body (two panels of a structured grid joined at the seams and handle tops; 36 x 30 cm
  with 8 cm straps, 93k triangles at 2.2 mm, `plastic` tensor bending, 0.25 mm film, membrane scaled 0.3); ten `tet`
  objects from analytic shapes through tetgen (`tool/gen_bag_objects.py`), flat-bottomed (lesson 24), none taller than
  42 mm. The layout (bag, pinch point, lanes and push slots, object positions, packing order) lives in one module,
  `tool/bag_pack_layout.py`, read by the IK (cm) and the scene generator (m). The bag was 26 x 26 first: its mouth, held
  up at one point, was 45 mm high where the two hands clear each other, and no second lane fitted (lessons 36-37).
- **Contacts**: the left hand's fingers, palm up and along the rim, slide 5 mm under the bag's curled front rim (the lip
  rests on the fingers' tops), and the thumb closes on the film over the index finger's middle phalanx, which it reaches
  with the fingers straight; the rim is lifted 9.5 cm, the lowest that keeps the lips above the objects (36 cm bag with 4.5 cm side gussets: front 65
  mm over the back panel at lane A, 46-53 at lane B, the back rim within 0.4 / 0.4-1.3 mm of the table at the lanes while
  the objects go in; on the flat bag it hung 9 / 12-15 mm there, and at an 11.5 cm lift 25 mm, under which the ball went:
  lesson 40). The right hand pinches each object between the thumb's pad and the
  index and middle pads along the y axis (thumb on the robot's side), 5 mm narrower than a soft object, 3 mm than a stiff
  one, pad targets 5.5 mm below the pinch height (lesson 29), then sets it down 5 cm in front of the lip and PUSHES it in
  with the backs of the same fingers, low on its near face (`--place push`): the object passes under the lip and lifts the
  film itself; the hand never goes under the film (lesson 36). The push ends with the object's near face about 1 cm inside
  the lip, so its whole footprint rests on the back panel, whose edge the object must climb: every flat-bottomed object
  has a 5 mm round base edge (check the hull-made ones too: the first mouse had a 4 mm vertical skirt and dragged the
  whole bag 5 cm) and the table's friction (0.7) exceeds the object-film friction (0.5), or the base edge shoves the
  film's edge ahead of it and the bunched film springs the object back out (lesson 41). The back panel's edge must lie
  flat when a lane's first object reaches it: on a flat bag the mouth is a taut loop once the rim is held up and the
  edge hangs 4-16 mm off the table, every first object hooked it, dragged the film 5 cm and was carried back out when
  the film retracted; the bag has side gussets for that (lesson 44). Each lane's later objects meet the edge the first
  one flattened and shove the earlier ones deeper, and the
  last object of each lane is shoved a second time, to 12 cm inside (`--tuck`): what stands within ~6 cm of the mouth
  spills when the bag is lifted by its rim (lesson 43).
- **Grasp formation**: the rim is prescribed from the frame the thumb is about to touch the film (stage 2 of a two-stage
  run: the front-panel film within 3 mm of the index and middle fingers and 25 mm of the thumb tip at that step becomes
  a held free region attached rigidly to the nearest collider triangles; the left thumb's bag contact is excluded).
  Restart one checkpoint BEFORE the thumb lands: once it has pressed the lip, the lip has slid off the finger (measured:
  35 film vertices on the finger at 8 mm of thumb height, none once it was down). Object grasps are contact only.
- **Phases**: left reach, enter, pinch, hold, lift (to OPEN), hold_open, hang (the wrist may turn: with the pinch
  orientation kept the arm reaches only ~37 cm up), hang_hold (the curl and scoop options exist and were measured to fail,
  see lesson 26); right per object reach, align, descend, close, lift, carry, lower, release, clear, back, down (pad-tracking
  phases that re-pose the hand upright behind the object: the grasp's inclined hand put a lane-B push's wrist 12 cm from the
  arm base and the arm swung the hand 6 cm), push1 [push2], lift, retreat, rise; after the last object the tucks (tback,
  tdown, tpush1, tfree, tlift, tretreat, trise per `--tuck` object), then withdraw. Free moves interpolate the wrist pose
  between key poses solved in the same arm branch (lesson 28). A change after step S (the tucks, the hang) is run as a
  stage-2 variant restarted from the checkpoint at S with the new bake (`gen_bag_pack.py --name <variant> --stage2-from
  bag_pack_s1 --pinch-step 1000`, then its `restart` pointed at the stage-2 run's `ckpt_*_S.npy`): the held rim's
  keyframes are rebuilt from the s1 pinch and are identical up to S.
- **Measurements** (`tool/analyze_bag_pack.py`): rim height and gape, each object's centroid, whether it is between the
  panels inside the bag's footprint AND the film's height over its footprint (an object "over the bag" with the film at
  3 mm is lying on the front panel: lesson 35), the hands' lowest points. Before simulating, `tool/check_bag_grasp.py
  <motion.npz>` reports where the baked hand mesh overlaps each object at its grasp frame (patch height against the pinch
  height, dent depth and push direction on the ball; lesson 29), and `scripts/tent_profile.py` the mouth's height map of a
  run frame (the lip where an object enters must be higher than the object).

## Worked (and built) mapping: "play the harp" (tool/gen_harp.py, tool/ik/gen_harp_motion.py, src/strings, 2026-11-06)

1. **Objects**: the 47 strings of a concert pedal harp, C1-G7, from a measured instrument (Le Carrou's thesis, 2006,
   Annexe A: the Camac Atlantide Prestige's lengths 7.7-154 cm, gauges, the angle of every string to the soundboard
   and its anchor position along it) in real materials (nylon rho 1100 / E 3 GPa / 307 MPa on top, natural gut rho 1320 /
   E 3 GPa in the middle, steel-core copper-wound wires at the bottom; tensions 45-510 N, 9.9 kN in all; losses from
   the Cuesta-Valette air model + the material bending loss + one end Q calibrated on Le Carrou's measured decay of the
   real harp's 5th-octave C, 0.68 s^-1). A first version was a 22-string lap harp on the table (53 cm tall); the user
   rejected it as "too low" against a real harp. They are NOT solver bodies: the solver's 2 ms implicit step cannot
   carry 33-3136 Hz (lesson 46); they are the `strings` block, a fine-stepped module of their own (at most 256 nodes
   per string, so the 1.45 m wires are coarser, 5.7 mm).
2. **Fixtures**: the harp frame (soundbox frustum, neck through the string ends, column, capital, base, pedals, 2124
   triangles) as a static collider that nothing touches. Staging (lesson 51): a concert harp is a floor instrument
   that leans on the seated harpist's shoulder and its playable strings are 0.8-1.2 m above the floor, so it stands on
   the floor 0.75 m below the table, between the arms, the shoulder 10 cm in front of the bases and 52 cm above the
   table, the column 85 cm out; the robot's table is its lap and is cut short (y < 14 cm) where the soundbox leans in.
   The reach map (IK, 4 min on the CPU: the fingertip straight into the plane on a y-z grid) is roomy over y 15-65, z
   10-55 cm; the pluck points sit on a playing height 28 cm above the table (C3-C5 at y 36-55 cm). The measured anchor
   spacing (3.2 cm bass -> 2.0 treble) and string-to-board angles (31 -> 44 deg) give neighbour gaps of 13-14 mm at
   the playing points; the thesis's integer-degree angles are smoothed by a cubic (two neighbours whose listed angles
   differ by a degree would converge 7 mm half-way up).
3. **Contacts**: fingertip against one string (penalty + Coulomb inside the module, lesson 47/48), the two hands never
   meet (opposite sides of the plane; mesh gap 2.2 cm at the closest double note).
4. **Grasp formation**: none. A harpist's placement (the pad on the string, the fingertip between two strings) is
   impossible for this hand: the fingertip bulb is 14.7 mm across and the gaps are 12-14 mm (at the first try the back of
   the finger pushed the next string up 7.6 mm at every note and both sounded). The pluck is a strum: the fingertip
   comes to 6 mm before the plane beside the string and sweeps across it along the in-plane normal, dipping 3.5 mm past
   the plane at the string; the string rides over the bulb and slides off; the release is contact and friction (lesson 49).
   On the lap harp the geometry was bent to help (strings meeting the board at 70 deg made the perpendicular gap 94 % of
   the anchor spacing); the concert harp's measured geometry gives 13-14 mm gaps at the playing points without any
   bending, and the same strum (v5 of the lap harp) was carried over unchanged. Third delivery (the user: "both arm and
   finger", "fingering rule", "smooth and natural"): index, middle and ring under a group fingering, each finger's pluck
   point 2 cm lower on its string (the fingers stack along the string in the only roomy wrist posture, lesson 52), the
   finger's closing prescribed over the strum with the arm carrying the rest, explicit curl schedules for the idle
   fingers. The frame: Blender (tool/blender_harp.py), one smooth shell.
5. **Phases per note**: move (beside the plane) -> place -> pluck (the 0.15 s strum) -> back; the melody as (beat, hand,
   note) with a tempo; 0.5 s per note is the floor for one finger.
6. **Measure**: per string the peak frequency in cents from f0, the partials, T60 of the fundamental, the largest
   displacement (`tool/analyze_harp.py`), and the solver's `strings_contact` per step (which strings the finger touched:
   the neighbours must stay silent). The sound (`tool/harp_audio.py`) is the bridge force the module records, not an
   added sample: if it sounds wrong the physics is wrong.
7. **Known failures**: lessons 47-49.
8. **Honest statement**: the hands are a recorded trajectory; every string's motion, including whether and when it
   leaves the fingertip, is the string model under contact; the soundboard is rigid (its losses are one Q); the
   sound is synthesised from the simulated bridge forces through a fixed body filter.

# Measured lessons from the card-shuffle work

Each item cost runs to learn. Numbers are from the shipped rig (cards 116 x 90 mm at scale 1.25, 0.3 mm
thick, 27 per packet) but the mechanisms are general. When a new task shows the same symptom, start here.

## About prescribed colliders

1. **A prescribed collider has infinite force.** Anything caught between two parts of a hand, between a hand
   and the table, or between two hands cannot escape; the solver's line search fails on every iteration
   (`outer 500`, `alpha_mean 0.000`) and the abort rule stops the run. Raising the cap never helps: find the
   pinch (section views at the last good step) and change the motion.
2. **Rounded fingertips cannot push a face taller than their vertical band.** The fingertip bulb is about
   16 mm across; pushing a 15 mm-tall stack of cards, the cards at the bulb's upper slope rode up and were
   pinched under the next finger segment, locking the solver at 141 mm of deck length; raising the
   fingertips 4 mm made the lower slope lift the cards instead. Only a flat, tall surface (the finger's
   straight segment, the back of the fingers) squares the deck, and the straight segment is reachable only
   with the bulb below the table, which is physically wrong (the user rejected it). Plan pushes with the
   contact surface's height in mind from the start.
3. **The hand model's workspace limits:** at table height the arm cannot present the palm vertically to the
   table edge (arm4 saturates, the fingers droop 13° or more); flat vertical surfaces that ARE reachable
   there are the backs of the distal phalanges with the hand turned over (a lift, flip, lower sequence of
   about 3.5 s keeping 12 cm above the objects). The thumb's opening swings its tip about 0.5 mm per
   degree toward the centre and rises slowly.
4. **The IK keeps the hand above the table (0.2 cm gap on the fingertip caps); the solver does not.** A
   motion that dips into the table runs fine and looks wrong. Watch `table_exact_cm` in the report.

## About the grasp and the release

5. **Compression is what makes a release a snap.** A card released fully bowed drops 20-30 steps to the mat;
   released as it straightens over a rounded tip it falls 66 to 50 mm in 70 steps and then hangs on its
   held neighbour. A straight object (zero compression) leaning on a support does not leave on its own:
   remove the support and the whole leaning stack topples together (30 cards in 20 steps).
6. **Too much bow is as bad as none.** 4-5 mm of compression along a 116 mm card holds and snaps well;
   8-9 mm bends each card to 90° and a freed card stands up instead of falling inward.
7. **A rigid flank entering a stack sorts the objects by geometry, not by intent.** With the thumb's flank
   at 45° to the packet's end face, the inner cards were compressed 10 mm, the middle 2-4, the outer 0,
   and the outer five were shoved 7-16 mm out of the cap's reach during the bow; nothing after the bow
   could meter them. Where the contact surface meets the stack decides the whole release; measure the
   per-object offsets right after the grasp forms.
8. **Friction transport:** a surface moving along a held edge carries the edge with it (measured in isolation:
   a bowed card's loaded end on a static perpendicular plate does not creep; on a moving plate it follows
   ~80 %). A release by sliding only works where the object has its own spring to leave with; under a cap
   that keeps deepening, the ends migrate into the friction cone (within ~5 mm of the bottom at friction 0.7)
   and are carried for the rest of the motion.
9. **Opening a joint to release works only if the objects are loaded.** Freezing the thumb and opening the
   last knuckle dropped every remaining straight card at about 5° of opening; opening while still sliding
   rotated the pad into the ends and pushed the outer cards up the flank instead.

## About friction and materials

10. **Friction is the most sensitive quantity.** Thumb friction: 2 releases cards in bunches, 1.0 and 0.7 one
    at a time but slow falls, 0.5 a real snap but one card per hand slips off during the bow. Card-to-card
    friction: 0.02 lets released cards land in 40-60 steps; 0.05 and 0.1 glue a released card to its held
    neighbour through the lagged friction force (it hangs and creeps) and even change the bow itself (two
    cards moved 10 mm at step 500, 12 instead of 20 released by step 1160). Lowering the thumb's cap
    friction to 0.5 or 0.3 to improve the release wrecked the grasp (7 cards per hand slipped off before the
    riffle): the same friction holds and lets go. Mat friction 0.5 keeps landed objects in place; 1.5 pins
    the feet of cards that tent against others so they only creep.
11. **The lagged normal force (friction model "paper")** means every switch from prescribed to free, and
    every new contact, starts with one friction-less step: stage hand-overs and expect a small slip.
12. **Softer bending (the user wanted cards at half the paper's k_bend)** makes release gentler and drag
    easier; it does not change where an object leaves a rigid surface, which is geometry and the friction
    cone.

## About the solver's limits

13. **Many parallel, coincident edges** (a squaring deck, a stack of thin shells edge to edge) raise the
    edge-edge pair count several-fold and slow steps to seconds; `drop_parallel_edge_pairs` exists for
    cloth-like configurations. Thin shells meeting exactly edge to edge at the same height cannot pass
    each other; interleave or offset them.
14. **`mu_max` 0.03** keeps resting thin objects still; the paper's estimate (1.35 kg) lets them jitter.
15. **A run's cost tracks the pair count:** 0.2 s per step at a few hundred pairs, seconds at thousands;
    the log's `|C|` is the early warning that a configuration is becoming expensive.

## About the landing and the end state

16. **A block drop lands fanned.** Fourteen cards falling together landed rotated 15-40° in the plane, and a
    push that squares only along one axis then squeezed the rotated ones out sideways (over 55 cm of
    scatter in the worst run); five cards dropped together landed straight and squared cleanly. The
    quality of the end depends on the size of the last block.
17. **Pushes stop short on purpose.** The shipped push stops 16 mm short of the card's half length per
    side; closer, the fingertips lock (item 2). A push that must square fully needs a different contact
    surface, not more travel.

## From the bag-packing demo (2026-11-03)

23. **Two layers of a shell closer than their thickness floor at t = 0 make the first step infeasible** (`outer 500`,
    `alpha_mean 0.000` from frame 1): second-ring pairs are not excluded, so a bag's front panel must start at least
    2 x half-thickness (0.5 mm with margin) above the back panel off the seams. The debug penetration check does not
    report it; the symptom is the stalled first step.
24. **A resting sphere rolls away under the lagged friction** (88 mm in 1.2 s for a 40 mm ball, stiff or soft, either
    normal-force model; 1.5 mm without friction). Round objects that must stay put get a small flat underneath
    (`tool/gen_bag_objects.py` cuts 1.5 mm off the ball); flat-bottomed objects do not move.
25. **The rigid-coarse preconditioner costs 8x per PCG iteration on a 43k-vertex shell** with 11 bodies (10 s against
    1.2 s per step at the same iteration count): turn `linear_solver.rigid_coarse` off for large cloth; `rel_tol` 3e-3
    saves a further fifth, a 0.3x membrane a third, and dt 2 ms is 43 % cheaper per simulated second than 4 ms (fewer
    PCG iterations per step more than pay for the doubled step count). Measure with 30-step restarts from a checkpoint
    (`tool/gen_bag_pack.py` writes them) before committing hours.
26. **A 30 g bag on a table moves with anything that pushes its film**, and a finger sliding along a rim meets every
    authored feature in its path: the bag's cutout corners rolled into 2 cm "ears" slid it 36 mm; a half-rolled lip in
    the roll's taper zone 23 mm; a creased, vertical flap (meant as a tall slot) was a wall the fingertips pushed, 20 mm.
    What works is a curled lip (an arc) the fingers slide under and lift, rolled uniformly over the whole span the
    fingers cover (the transition to flat film within 3 mm, outside the fingers), and the entry only as deep as the lip
    is open (the index 1.5 cm behind the rim). Check the slide with the bag's centroid before the pinch frame; the
    pinch misses when the rim runs ahead of the pads.
27. **The Sharpa thumb cannot reach straight fingertips** (3.3 cm short) but reaches the index finger's middle phalanx
    easily: pinch a sheet lying along the finger there, not at the pads. Curling the fingers to bring the pads to the
    thumb slid the sheet off them, and a scoop (rising and advancing) lifted it but dragged the bag 30 mm: lifting the
    lip of a 0.25 mm film costs ~0.3 N against the 30 g bag's 0.15 N of table friction. Palm-up entry with the fingers
    along the rim (yaw 90) keeps the hand's body outboard and the arm 19 deg off its limits; fingers pointing into the
    bag put the palm over the mouth, where the other hand must work.
28. **Carry rigid hand poses by interpolating the wrist pose between key poses solved in the same arm branch** (a weak
    continuity anchor), not by soft orientation terms: with soft axes the arm flipped 170 deg during a carry and set the
    object down 20 cm away from the target.
29. **A side pinch holds a round object only if the pads meet it at its equator.** The fingertip bulbs touch above the
    IK's pad points: with the pad targets at the ball's centre height, the contact patches sat 2.5-4.5 mm above the
    equator and both pads pushed the soft 40 mm ball down 8-14 deg; the lift then dragged the dented sides up while the
    squeeze pressed the ball into the table (stretched 6 mm) until it popped out, and a rigid block pinched the same way
    was lifted cleanly. Pad targets 5.5 mm below the pinch height put the patches within 1.5 mm of the equator. Check
    the overlap of the baked hand mesh with the object's analytic shape at the grasp frame BEFORE simulating (patch
    height, push direction); the solver's contact patch matched it to a millimetre. Looking at extents is not a measure
    of the squeeze: a 5 mm dent per side left the ball's overall width within 0.5 mm.
30. **A two-sided pinch must meet flat objects on their faces, not across a corner.** The block lay with its faces along
    x and y under a 45 deg pinch axis: the thumb pressed one corner, the index and middle pads the two faces beside the
    opposite corner; it was lifted (6 cm, 135 contact vertices) and then pivoted about the thumb during the carry, had
    yawed 20 deg after 0.2 s and tumbled out at 45 deg, landing in front of the bag where the hand then pushed it
    around. Draw the plan view of the pads on the object before trusting a lift: `tool/bag_pack_layout.py` now turns
    each object so the side named by `pinch_width` faces the pinch axis (+45 for an x side, -45 for a y side).
31. **A friction grip that creeps is an unconverged contact, not a friction problem.** The soft ball pinched between the
    pads (patches at its equator, 5 N of squeeze, friction 0.8 against a 0.13 N weight) slid down through them at 0.06 mm
    per step during a 15 cm/s lift and dropped after 14 cm; friction 1.5 and `eps_v` 1e-5 made it drop EARLIER, while
    `K_min` 6 with 8 inner Newton iterations (against 2 and 4) held it with no slip at all, at about three times the cost
    per step. With few multiplier updates per step the lagged normal force under-estimates the real squeeze and the
    friction bound with it. Test such settings as 600-step restarts from the checkpoint before the grasp
    (`tool/make_restart_variant.py`; give `--from` as `output/<run>/ckpt_x_<step>.npy`).
32. **A bag mouth held up at one point gapes at most about a quarter of its width, and only next to the hold.** The 26 cm
    mouth lifted 8 cm at the pinch gaped 69 mm there, 41 mm 4 cm to the side of the fingertips and 17 mm 10 cm away;
    lifting 15 cm (carried 8 cm into the bag so the front panel stayed slack) gaped the same 70 mm and raised the whole
    mouth ring 8-12 cm with it, because the front rim's half-width bounds how far its middle can rise above its corners
    and the corners are tied to the back rim. A 36 mm block inserted where the gape was 30 mm pushed the front panel down
    and rode on it. Insert next to the hold, or let the inserting hand's fingers lead so their backs lift the film over
    the object (pinch axis along the insertion direction).
33. **Check the pads' facing in the solver, not only their positions.** With the pinch axis turned from 45 deg to y
    (fingers leading into the bag), the IK still put every pad point within 2 mm but the thumb's contact normal came out
    40 deg off the axis: it pressed the block's corner, slid it 2 cm sideways during the close, and the carry lost it.
    The thumb's facing term at weight 3 (6 pinned arm joints at their limits) brought it within 6 deg; the open pads
    had also to be 2 cm wider than the object, because the descending fingertip bulbs pushed it 1.8 cm at 1.2 cm.
    A right-hand-only bench (`tool/gen_grasp_bench.py`: the objects and one hand's colliders over one grasp's frames, no
    bag) runs a full align / close / lift / carry cycle in 4 minutes (10 at K_min 6 / 8 inner iterations, which a soft
    object needs; a stiff block holds at the defaults) and reports the contact normals and where the object went.
34. **tetgen's `maxvolume` is ignored without `fixedvolume=True`** (a 40 mm sphere came out as 535 tets), and the convex
    hull of "the points above a cut plus their shadow" makes a dome on a cylinder, not a sphere with a flat: project
    only the cut-off points.
35. **"Over the bag" is a failure; read the film's height, not the centroid's.** `analyze_bag_pack.py` reported the first
    inserted block as "over the bag (front panel above it at 3 mm)": the front panel's nearest vertex was at z = 3 mm, i.e.
    UNDER the 44 mm block. Two objects were "packed" this way (measured: film over the block's footprint z 0.7-11.7 mm,
    the block at 1-44) before the misreading was caught, at the cost of a day's run. The script now prints the film's
    height over each object's footprint; only INSIDE (centroid between the panels, film above the top) is success.
36. **A hand holding an object from above cannot pass under a flat bag's lifted rim.** The hanging pinch presents a
    vertical finger back from the fingertips (z 4) to the knuckles (z 15); the lip (20 mm at the lane, 45-50 where the
    hands clear each other) met it and was pushed down and under the hand (stage 3 cm: the whole hand went over the lip;
    1.5 cm: the film buckled under the object). A claw (palm flat over the object, index and middle bent) is not
    reachable for the Sharpa thumb across a 4 cm object (pad error 0.6 cm at best), and even a flat palm sits 3.5 cm above
    the object. Lifting the rim higher does not help: from 8.8 to 10.5 cm the back rim rose with it (mean 20 to 44 mm,
    the straps tie the two rims at the corners) and the gape at the lane stayed ~40 mm at 7 cm depth. What is left is the
    physical way: set the object down in front of the lip and shove it in from behind with the finger backs, low on its
    near face (a push below d / 2 mu never tips a box); the object leads, passes under a lip higher than itself and lifts
    the film with its own top, and the hand stays outside the film. Objects taller than the lip at the lane (cup 50, can
    45 mm) were shortened to 42 / 40 mm rather than moved closer to the left hand (the hands clear by 6 mm there).
37. **The two hands' clearance fixes the lane.** The left fingertips protrude 3.7 cm beyond the apex (the thumb pinches
    the index's middle phalanx) and the right hand's index is 1.7 cm left of the object: the object cannot be nearer the
    apex than ~7.5 cm, where the lip is half the apex height. Pushes toward slots off the lane go straight +y past the
    left fingertips first (to y = 36) and turn after.

38. **A sphere set down after a carry rolls away; nothing in the solver stops it.** The 40 mm ball with a 15 mm flat rested
    without drift when placed, but set down by the pinch it rolled off at 2 cm/s (the pads' opening gives a sideways kick:
    the finger pads faced 19 deg off the axis) and kept rolling with no hand contact: the carry had turned the flat aside
    and there is no rolling resistance. It left the pushing fingers' path (two fingertips side by side cannot hold a
    sphere off-centre either). A squashed ball (40 x 40 x 27 mm) has to rise 6 mm to roll off its flat and stays put, but
    it pivots out of the pinch 0.3 s into the carry: an oblate spheroid's vertical curvature radius at the equator is
    b^2 / a = 10 mm and the pads cannot hold it. What works is the sphere with a 21 mm flat (3 mm cut) pushed in a
    three-finger cradle (`--cradle ball`: the ring extended beside the index and middle, the middle behind the ball's
    centre and the index and ring 2.3 cm to either side), which catches it wherever the release left it within 1.5 cm.
    Measured: set down 1 mm from its target, pushed INSIDE (film 48-71 mm over it); but the Sharpa fingers cannot spread
    (index to ring 4.1 cm, the bulbs 2.5 cm apart inside), so the "cradle" pinched the ball: the rising hand lifted it
    7 mm and dropped it outside the lip, and after a 2.5 cm back-off (`--push-free`, now done for every object before the
    hand rises, since the plain two fingers dragged the capsule back 1.7 cm too) the pinched ball came back with the
    fingers. What is left is the plain two-finger push on the stable ball (set down within 3 mm, so the fingers are
    centred): `--cradle` stays available, off.
39. **On a lying cylinder the thumb's patch must be at the axis.** With the pad targets 5.5 mm below the pinch height, the
    thumb's bulb touched the capsule and the bottle 2.5-3 mm above their axes (a 10 deg tilt of the squeeze) and the soft
    capsule rolled out of the pinch during the carry (lifted 7 cm, lost 0.2 s into the 50 cm/s move). Per-object thumb
    offsets (`--pad-dz-thumb-of capsule:0.85,bottle:0.8`, the thumb tip still 2.5 mm off the table) and a 22 cm/s carry.
    Stiff objects (E 5e6) survive such offsets: their squeeze force, hence friction, is an order of magnitude larger.
40. **The back panel's lifted edge decides whether a pushed object goes in or under.** The straps couple the two rims, so
    the back rim rises with the lift (36 cm bag, at the lanes: 9 mm for 9.5 cm, 13 for 10, 25 for 11.5, 33 for 12.5); an
    object whose mid-height is below that edge pushes it up and slides under the back panel (the 39 mm ball at a 25 mm
    edge ended under both panels), one whose mid-height is above it climbs onto the panel. Carrying the rim 5 cm into
    the bag while lifting dragged the whole bag 3 cm and lifted the back rim more. The lift is the lowest that keeps the
    front lip above the objects of each lane.
41. **A sharp base edge shoves the film's edge; a round one climbs it.** The back panel's edge lying flat on the table
    (1 mm, after the first object flattened it) stopped the can (a 1 mm chamfer): its base edge met the film's edge head
    on and pushed it 5 cm ahead of itself (the film's table friction, 0.5, equalled the object-film friction, so nothing
    pinned it); the shoved film bunched under the ball already inside and lifted it onto a 2 cm fold, and when the
    fingers backed off the bunched edge sprang both out against them (the can tilted). The sphere had climbed the same
    edge: a round base meets the film at a shallow angle, where the horizontal push is below the friction that pins it
    (tan(angle) < mu_table + mu_object) and the object rides up. Shipped: 5 mm round base edges on every flat-bottomed
    object (`gen_bag_objects.base_fillet`), the table's friction 0.7 above the object-film 0.5 so the panel under a
    pushed object stays with the table, and slots 1 cm deeper so the whole footprint ends on the panel (the capsule,
    pushed to 5 mm inside the lip, had only its far third on the edge's slope and rolled back out at 6 cm/s: a lying
    cylinder with a 1 mm flat has no rolling resistance once moving). Check the edge of every shape, including the ones
    a hull makes for you: the mouse, "an ellipsoid cut by the table" built as the hull of the points above the table and
    their shadow, had a 4 mm vertical skirt around its base (the lowest kept points were 4 mm up), met the flat edge head
    on as the can had, and dragged the whole bag, with seven objects standing on the back panel, 5 cm along the table
    before springing half-way back; the angle where the film's edge touches, 0.5 mm up, is what matters (26-31 deg with a
    5 mm fillet, 22 deg on a lying cylinder's 1 mm flat, 58 deg on the ball's bare rim, 90 on the skirt).
42. **Diagnose contacts by listing them.** "What touches the object, panel by panel, with its x-y-z range" at the push
    end, the back-off end and the lift end told the shove apart from a lip problem in one call; the section view with
    the panels, the object and the hand drawn separately confirmed it. Both are two short numpy scripts over
    `x_<step>.npy` (the skill's `section_view.py` only splits bodies with `.obj` files; tet bodies need the sidecar's
    counts).

## About the process

18. **Change one thing, keep the verified frames.** Every variant was checked with the motion diff before
    simulating; the one time a base motion was swapped by mistake cost a run and the user's confidence.
19. **Stop at the first sign.** The user's rule: a run that has shown its failure is stopped at once; nothing
    is learned by finishing it, and the GPU is the bottleneck. One simulation at a time.
20. **Keep outputs until inspected, delete only on instruction.** The user reads the `.bgeo` sequences
    themselves; a deleted run output before they looked was a real complaint.
21. **Measure before explaining.** Every mechanism above was found by printing offsets along the card axis
    and across the stack, contact heights and normals, and section views; none from watching clips.
22. **Report numbers in the user's units** (simulation steps, millimetres, cards, hand changes) and say what
    was tried and what it showed, including the failures: the decisions that mattered (ship, change the
    bow, accept a dip) were theirs.

43. **Lifting a bag by the middle of one rim spills what stands near the mouth.** The mouth is a loop; held at one point, its
    opposite point (the back rim's middle, for a hold on the front rim) hangs half the loop below the hold: 22-24 cm on the
    36 cm bag, with the bag's bottom 28 cm down. In the steady hang that is enough (seven objects at the bottom stayed), but
    while the bag is being lifted the back panel next to the mouth is the lowest part of the bag (the bottom seam leaves the
    table when the hold is 30 cm up, the back rim's middle only at ~36), so objects within ~6 cm of the mouth slide or roll
    toward it and out: the lying bottle, 5.7 cm in, rolled out in 0.8 s; everything 6.5 cm in or deeper stayed. Two fixes:
    push the last object of each lane a second time, 12 cm in (`gen_bag_motion.py --tuck`, the shipped one), or hold the bag by
    a corner or a handle, whose opposite loop point is the other corner, 11 cm above the bottom corner where the contents
    gather; that hold is 18 cm from where the mouth must gape for the lanes, so it would need a re-grasp after the packing.

44. **A flat bag's mouth is a taut loop once the rim is held up: model the gussets.** With the front rim held up
    at one point the mouth loop (72 cm on the 36 cm bag) has no slack: the corners lift (23 and 65 mm for a 9.5 cm hold,
    through the side seams, not only the straps) and the back rim hangs between them 4-16 mm off the table at the
    lanes, never resting on it (hold-height tests: 9 / 10-16 mm at lanes A / B for 9.5 cm, 5 / 5-10 for 8.5, 3 / 4-8 for
    8.0, while the front over lane B drops 50-36 -> 39-29 mm, below the objects). Every first object pushed into a lane
    rode onto that edge, which buckled into a fold hooked under the object's front; the object then dragged the film 5
    cm into the bag standing on it (a sliding sphere too: pushed objects slide, they do not roll), and when the hand let
    go the stretched film retracted and carried the object back out like a conveyor (the ball of v13 ended 16 cm
    outside; in v9 and v11 the lifting fingers' friction happened to flick it forward over the fold, which is luck, not
    a margin). Every later object met the edge flattened by the first and climbed it cleanly, which is what a first
    object needs too. A real T-shirt bag opens because its sides are gussets: folded in between the panels they give
    the mouth loop 4 g of slack, and the front rim can be held up while the back rim lies flat. So the bag mesh has
    side gussets (`gen_bag_pack.py --gusset`, four layers --gap0 apart at the sides, the bottom seam and the handle
    tops joining all four): 3 cm (the strap width) still left the lip 1-3 / 2-11 mm at lanes A / B, 4.5 cm 0.6-1.6 /
    0.6-5 before the objects and 0.4 / 0.4-1.3 while they go in (v15, the cycle ends of the can and the block), and
    all ten objects of v15 climbed it without dragging the film (10 of 10 inside, 10 of 10 hanging in the bag at the
    end). Measure the lip profile across the mouth after the lift (scratchpad lipfront.py) before pushing anything.

45. **A checkpoint restart continues a run, it does not reproduce it.** The checkpoint holds positions, velocities
    and the plastic state; the rest of the solver's state is rebuilt, and the restarted run differs from the one it
    continues from its first step on (v15: 2167 against 4404 contact pairs and 15 against 9 Newton iterations at step
    10,010, the first frame after a restart at 10,000). Both are valid runs, but a run spliced from a restart has to
    be shipped as the sequence of commands that made it (`bag_pack.json --frames N`, then the restart config), and a
    "stop at the first failure" rule that kills a viable run costs the single-command reproduction, not only the
    time: the v15 watcher's push-end rule (bag dragged more than 1 cm at the end of a push) stopped a run whose drag
    relaxed within 0.3 s, as it had in v9, and the shipped run is the restart from the checkpoint before it. Judge a
    phase at its end, when the transients have relaxed, never at the end of a push.

46. **Audible vibration cannot live in the 2 ms implicit step: give strings their own fine-stepped integrator.** The
    solver's backward Euler damps every mode above ~80 Hz within a few steps and 2 ms is above the Nyquist limit of any
    harp string (130-1050 Hz). The harp demo's strings (`src/strings`, doc/strings.md) are a separate module stepped
    explicitly (symplectic Euler) at the longitudinal Courant limit, 1-4 us, inside every solver step, one CUDA block
    per string, touching only the named keyframed colliders (the hands); the contact stage never sees them and a
    scene of colliders and strings has no linear system (`Stepper::step` shortcut for n_free = 0). Measured on a
    plectrum pluck of the A4 string: 440.09 Hz (+0.4 cents), partials 880.2 / 1320.7 / 1760.7 Hz (stretched by the
    bending stiffness as they should be), the first longitudinal mode at 2.87 kHz, T60 1.76 s against the loss
    model's 1.74 s. Cost: 15 ms per solver step for 22 strings alone, 40 ms with a plectrum near one string; 34 ms for
    the concert harp's 47 strings (8,800 nodes) alone.

47. **A penalty force held over several fine steps is a bigger time step for that spring.** With the contact
    evaluated every 4 fine steps and k_c = 2e5 N/m on a 1e-6 kg node, the effective step (4 x 0.9 us) exceeded the
    spring's stable 2 sqrt(m / k) = 4.5 us and the plucked string exploded to 10 m. The hold factor is in the stable-step
    rule now and k_c is 2e4 (a 4 N pluck sinks 0.2 mm, invisible). Any "evaluate every N" shortcut on a stiff term
    changes the stability condition by N.

48. **A broad phase that drops candidates silently drops the nearest ones at random.** The per-group candidate lists
    (cap 256) overflowed with a 1280-triangle sphere inside a 4 cm box: the atomically appended subset was random, the
    nearest triangle was often missing, the string passed through the plectrum, and nodes that ended inside were then
    pushed deeper. The lists now grow and the broad phase reruns on overflow (always complete), and each pair is first
    rejected by the candidate's bounding sphere, so the full closest-point evaluations are only the pairs within a
    millimetre. Also: the hand colliders are unions of overlapping link meshes; an inside/outside test by the nearest
    face's normal is wrong at their inner faces and pulled whole strings into the fingers (12 strings "in contact",
    47 mm displacement at the first note). The penalty is outward-only now, within the contact radius, no normals.

49. **A plectrum (or fingertip) crossing a string exactly perpendicular to its plane is degenerate.** The string sits
    on the pole of the sphere by symmetry, is dragged the sphere's whole travel (33 mm on A4, tension doubled) and
    only leaves on the far side; the same plectrum with a 0.6 component across the string (in the plane) released
    the string at 15 mm with a clean exponential decay. Every pluck motion needs a component across the string: the
    harp IK pulls the fingertip back toward the palm with the string under the pad, so the string slides along the
    pad toward the tip and leaves there.

50. **Measure the collider's footprint in the string plane from the bake before any simulation.** The sim-free check
    that decided the harp's pluck: for each note's frames, the baked hand vertices beyond the plane (x > 0 for the left
    hand), their extent along the strings' in-plane normal, and the nearest distance to the two neighbouring strings
    (scratchpad footprint script; a dozen lines of numpy on `hand_<side>_kf.npy`). It showed what the IK's fingertip
    point hides: a finger entering at 45 deg puts its BACK through the plane 11 mm deep a centimetre above the pad
    point (v3: the next string up moved 5-7 mm at every note); a finger pointing straight in crosses only 5.4 mm with
    the bulb's section, but that section sits 0.5-1 cm off the pad point toward the pad's far side (v4: 2.4 mm from the
    lower neighbour), and centring the strum on the measured section instead of on the pad point (v5: --pad-offset-w
    0.75) leaves 4.2 mm or more on both sides. Each simulation that taught the same thing cost ten minutes; the check
    costs seconds, and it is the test the gap between strings (12-14 mm) against a 14.7 mm fingertip demands.

51. **Stage a full-size instrument by where the player's hands go, not by the table; map the reach first.** The first
    harp was sized to stand on the table (53 cm tall, 22 strings) and the user rejected it against a real one. A concert
    harp (1.7 m, 47 strings) cannot stand on the table and be played: its playable strings are 0.8-1.2 m above the
    floor, the strings near the player are the short treble at the shoulder (1.3 m up) and the long bass is at the
    column, 0.8 m away. So the harp stands on the floor with the robot's table at a harpist's lap height (0.75 m), the
    shoulder between the bases, and the table slab cut short where the soundbox leans in (the real harpist's lap is
    exactly where the box passes). What made the decision cheap was a reach map before any geometry: the IK's fingertip
    (straight into the string plane, the shipped pluck orientation) on a 5 cm y-z grid, 4 min on the CPU, roomy poses
    over y 15-65 cm and z 10-55 cm, far more than assumed from the first harp's test; the playing height (28 cm above
    the table) and the harp's position fell out of it. Use measured instruments when they exist (Le Carrou's string
    table gave every length, gauge, angle and anchor position), but smooth columns given to the unit: a 1 deg step in
    neighbouring strings' angles converges them 7 mm half-way up.

52. **The wrist decides the fingering geometry; measure palm orientations before designing a multi-finger motion.** The
    user asked for several fingers under a fingering rule, plucking with finger and arm. A harpist's fingers line up
    across the strings with the palm toward the strings; for the Sharpa hand with the fingers pointing into the string
    plane, 16-start key poses at the played strings showed only the palm toward the harpist roomy (17-30 deg of margin
    for index, middle and ring), every tilt toward palm-down pinned a wrist joint at 1-5 deg at the 4th octave, with the
    harp where it is or 10 cm further out. In the roomy posture the fingers sit one above the other along the string
    (2 cm apart), so the fingering staggers each finger's pluck point 2 cm down its string (as a harpist's fingers
    stagger) and the hand walks across the strings 2 cm per note within a group of three. Every finger's joints follow an
    explicit schedule (rest 1.3 rad, ready 0.5, extended 0.35 at the string, closed 0.6 by the end of the strum, a 0.25 s
    relax) and only the six arm joints are IK variables carrying the fingertip path: the finger does the closing and the
    arm the rest (lesson 53 on why the finger must not also be a variable). The strum runs toward the pad so the closing
    helps it. A smooth, connected frame comes from Blender (tool/blender_harp.py,
    headless 4.5: lofted soundbox under a creased subdivision, a profile swept along the harmonic curve, boolean union);
    the IK keeps checking clearance against the generator's convex-part frame, which contains the rounded body.

53. **Orientation terms belong on the palm, not on a finger that moves; fingers on schedules, the arm on the path.** The
    first fingered recordings jittered at 10-55 rad/s and the cause was not what the numbers first suggested (an
    infeasible wrist clearance: the hinge violation was 0.01 cm). It was the tip-direction and pad-normal terms defined
    on the playing finger's distal link: once that finger flexed and relaxed on a schedule, the link's orientation
    changed and the arm chased it every frame (and jumped when a hold's strong anchor gave way to a move's weak one).
    Holding the palm's axes (measured at the key pose, the right hand given the left's so the hands are mirror images)
    removed it: holds 0.05 rad/s, plucks 1.9. Two more rules from the same session: make a finger's joints follow its
    schedule exactly rather than letting them be IK variables with a soft target (two targets on one tip is a
    compromise that shifts between frames), and start every move from the fingertip's actual position (FK), faded onto
    the path over the move, because the active finger or its curl differs from the previous note's. Measure the
    footprint from the recording's FK (no bake needed, seconds): a closing finger's bulb drifts toward the pad side as
    it crosses the plane, so the strum offset that centred the section for a rigid finger (7.5 mm) had to be re-measured
    (5.5 mm) and the closing kept to 0.25 rad per knuckle to keep the section 1.9 cm wide against 13.5 mm gaps.

54. **When the hand tilts off its finger direction, find the term that forces it before moving anything.** The arpeggio
    piece's 5th-octave notes (C5-E5) made the right arm race (9-15 rad/s) and the thumb cross the string plane. Moving
    the harp 10 cm out did nothing (the key poses still had 14-32 deg of axis error). Probing the key poses with one
    term switched off at a time found it in a minute: with the soundboard-gap term off the axis error was 0.0 deg; the
    short treble strings were plucked 8-12 cm from the soundboard and a 14-16 cm deep hand cannot fit there, so the
    term tilted the hand and the arm fought it. The fix was geometric: a pluck point is moved up its string until it is
    14 cm from the board (`--play-board-min`, the 5th octave at 0.77-0.8 of the length), and E5 left the piece. A thumb
    clearance term, added on the symptom, cost 14 deg of tilt everywhere and was removed (the thumb is 4-5 cm clear in
    a correctly oriented hand); a wrist-vs-board term likewise. Terms added on symptoms stack up; a one-at-a-time probe
    of key poses is cheaper than any recording.

55. **"Simulate the sound" means simulate the body; calibrate it to the instrument's measured modes, in closed form.** The
    first harp tracks were the bridge forces summed and filtered (a hand-set six-resonator "body"): honest, but not a
    simulation, and the user heard it. The replacement (tool/harp_sound.py) is a finite-element plate of the real board's
    outline (Morley triangles, scikit-fem) coupled to the measured cavity volume and sound-hole area, radiating by the
    Rayleigh integral to a microphone. What made it right was the data in the thesis the strings came from: the body's
    measured T1/A0 pair and the identified two-degree-of-freedom matrices. With those, the two unknowns (the plate's
    modulus scale, the cavity's effective compliance) follow algebraically from the pair's product and sum, no optimiser;
    a least-squares fit of a rib stiffness and a neck length first wandered off (the plate's first mode is set by the
    across-width stiffness, not the rib, and the pump-mode selection jumped between iterations). The spruce plate's modulus
    came out at 0.49 of the handbook value (5.3 GPa) against the 5.9 GPa Le Carrou fitted to his beam, and the cavity 12 x
    more compliant than a rigid 29-litre box: both say the board and box are a composite laminate and a flexible shell,
    which the thesis confirms. Report the absolute level (Pa, dB SPL at 1 m) as a check of the chain's physics.

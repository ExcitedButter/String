# Manipulation of deformable objects

Use `bash String_Agent/harness.sh cases KEYWORD` from the repository root to
find a diagnostic, its assumptions and a counterexample. The examples below
are synthetic. The harness reads only the input supplied to each query.

## Shoelace

```sh
bash String_Agent/harness.sh query lace_crossings String_Agent/harness/examples/shoelace.json
bash String_Agent/harness.sh query lace_threading String_Agent/harness/examples/lace_threading.json
bash String_Agent/harness.sh query lace_tail_lengths String_Agent/harness/examples/lace_tail_lengths.json
bash String_Agent/harness.sh query grasp_drift String_Agent/harness/examples/grasp.json
bash String_Agent/harness.sh query lace_release String_Agent/harness/examples/lace_release.json
```

Keep the two tails in material order. For a ribbon, use the centre of each
cross section, preserving the same indices across frames. Register both
tails in one frame and choose an orthonormal `world_from_view` with positive
view Z toward the camera. [lace_crossings](shoelace.py) reports fractional
sample indices and depth order at projected segment intersections.
Use a tolerance that reflects depth uncertainty. A crossing can change with
the camera. Check a second view, finite thickness and the settled state
after release before drawing a conclusion about a knot.

For a 3D check, give [lace_threading](aperture.py) the centreline of a
folded loop, the **entire** other strand ending at the tip, and several
inclusive material spans around the loop. Use metres throughout. A straight
chord closes each selected arc and an oriented triangle fan spans it. The
query lists each intersection, its sign, fractional material index and
remaining arc length to the tip. Reversing one strand reverses the signs.
A return through the loop can cancel an earlier crossing in the signed sum.

Before pulling, check whether the proposed grip reaches back into the loop.
Set `tip_grip_start` to the first zero-based sample of the grip on
`through_m`. The query measures `tip_grip_length_m` from that sample to the
tip along the current strand. Each cut reports `grip_margin_m`, the signed
arc length from the last intersection to the start of the grip. A positive
margin leaves that much free lace. Zero places the grip on the intersection.
A negative value places the intersection inside the grip. The margin is
null if there are no intersections or the cut cannot be resolved.

In the [example](../examples/lace_threading.json), both cuts count two
passages. Only 15 mm of lace remain after the last crossing. The proposed
30 mm grip overlaps it by 15 mm. Try moving the grip toward the tip or
feeding more lace through the loop, then repeat the check. This distance
follows the current centreline. Finger clearance and resistance to slipping
require separate tests.

Run this check in both directions across the loaded and unloaded frames.
Keep the original material spans for comparison. To track a moving loop,
add `"neck_searches": [[90, 15, 34], [90, 17, 29]]` to the arguments for
a sufficiently long strand. The first search compares samples 56–75 with
105–124 on opposite sides of sample 90. Each side can slide independently.
The shortest sampled chord selects a cut. Its zero-based `cut_index` points
to the result in `cuts`, including when several searches select the same
span. If two lengths differ by at most the tolerance, the search reports
`unresolved`. A small `margin_m` warns that the choice can change with
measurement noise. Search widths count samples, so use consistent spacing.

To check how much the choice matters, add `"neck_band_m": 0.00005` beside
`neck_searches`. For each search, `nearby_cut_indices` references every
sampled chord within 0.05 mm of the shortest length, allowing for the
geometric tolerance. `segment_cut_index` references a closest pair of
points on the segments in the same windows. Its span can have fractional
indices. Both fields index the shared `cuts` list. Leave out the band
to keep only the original sampled search.

The search's `agreement` compares the signed passages of those distinct
cuts. A false value flags a change. A null value indicates that fewer
than two cuts were available or a count was unresolved. The sampled
minimum can still be tied even if the counts agree. For parallel segments
there can be many shortest chords. The segment check gives one example.
Start with a narrow band because a wide band can select every sample pair.

Truncating the other strand can lose a crossing when material slides
through the loop. A narrow span can also miss a turn that remains visible
in a wider one. Compare the chords, hits and tip distances before calling
a change in count a slip. A boundary hit, tangent or ambiguous surface
can return `unresolved`. Open curves have no unique closure. Verify the
finite-width surfaces and the actual loads separately.

### How much lace remains past the last turn?

When the ends wind around each other, use [lace_tail_lengths](tail_length.py).
Give `first_m` and `second_m` as two open 3D polylines in metres. Start each
at the first material sample you want to search and finish at its tip.
Choose `threshold_m` for the distance between centrelines. For each tail the
query finds the last point within that distance of **any** segment of the
other tail. The last points can belong to different turns. The calculation
includes segment interiors, endpoints and tangencies. Without a near approach
the two sets of lengths are null.

- `material_index` is fractional and zero-based. `distance_to_tip_m` follows
  the curved tail from that point to the tip.
- Supply `tip_grip_starts` as two sample indices. A negative `grip_margin_m`
  means the measured region extends into the proposed grip.
- Supply `rest_lengths_m` as two lists of unstretched edge lengths in material
  order. Compare `rest_distance_to_tip_m` and `rest_grip_margin_m` across
  poses to separate changes in material position from elastic stretch.

In the [example](../examples/lace_tail_lengths.json), the ends are 3 mm apart
in depth. At a 5 mm threshold, the remaining lengths are 18 and 26 mm.
The first grip overlaps the near region by 2 mm. The second clears it by
6 mm. Repeat at nearby thresholds. When the last approach switches from
one turn to another the length may jump. Proximity alone cannot tell you
whether the ends are carrying a load or whether the knot will hold.

### What happens after release?

During pickup, crossing, threading and pull-through, track a marked section
against a finger anchor over each held interval. [grasp_drift](shoelace.py)
reports both marked and nearest distances. A stationary nearest point can
hide a changing material identity. For whole-body retargeting, keep the two
wrist targets and the lace in the same transform. Check foot support and
wrist residuals on the source clock. See the [shoelace task](../../../tasks/daily_life/shoelace/README.md).

After tying, remove all temporary grips and record the remaining supports.
Start the control and each load test from the same positions and velocities.
Include no load, one end at a time, simultaneous pulls and staggered pulls.
Use the released configuration to determine which way is outward. The ends
may have exchanged sides while threading.

Supply [lace_release](release.py) with timestamps in seconds, the knot centre,
two marked ends and two loop marks in metres, the resultant force on each
end in newtons, temporary grip counts and the support plane normal. Keep the
two sides in the same material order throughout. Use the first sample as the
release reference. The query flags inward and ambiguous pulls relative to
both the release pose and the current pose. It separates translation of the
whole knot from movement of marked sections within it. Review the final
unloaded interval and check the actual threading in 3D. A gap between two
marks alone cannot establish that either end still passes through its loop.

## Folding

Follow a marked hem patch from pickup through release. Keep the initial
material reference fixed. Compare the layer order in a section, the opposite
corner, and the resting outline. Compare the accepted prefix again after a
timing edit. The [cloth task](../../../tasks/daily_life/cloth/README.md) contains the
folding replay and recorded evidence.

## Dressing

```sh
bash String_Agent/harness.sh cases dressing
bash String_Agent/harness.sh query relax_garment String_Agent/harness/examples/garment.json
```

The dressing method edits an already posed mesh. It is separate from the
folding recording. For a short-sleeve shirt, preserve the neckline, sleeve
openings and hem. Keep the shirt's UVs and printed panel attached to their
original vertices.

1. Register the shirt in the torso frame. Locate the underarm seam on each
   side. Select the affected cloth with a weight field that fades toward the
   chest. Avoid selecting an unrelated layer just because it is close in space.
2. Mark cuffs, collar, held hem patches and contact points as `protected`.
   [relax_garment](garment.py) attenuates edits over connected rings.
   If paired inner and outer vertices exist, supply disjoint `pairs` so both
   layers receive the same displacement.
3. Give the edit a limit in metres and a fractional edge-length limit.
   With measured `clearance_m` and `margin_m`, the remaining clearance bounds
   each move. A vertex already within the margin stays fixed. Inspect the
   returned edge ratios, protected drift, pair error and local roughness.
4. Ramp the weights through the pull and release. Review temporal changes,
   side views, arm clearance and self-intersections on the final thickened
   mesh, including seams and trim. Allow gentle folds outside the selected
   region. A smaller roughness value alone cannot certify cloth quality.

These tools edit or measure supplied geometry. They do not simulate fabric
forces. Recheck any physical claim with a declared solver and its own evidence.

## Mechanics

[Sections](../../../String_World/harness/measurements/geometry.py), [material state](../../../String_World/harness/measurements/material.py), [contact loads](../../../String_World/harness/measurements/loads.py),
[energy](../../../String_World/harness/measurements/energy.py) and [response](../../../String_World/harness/measurements/response.py) use explicit units and
representations. See [simulator queries](../docs/SIMULATOR.md) and the
[offline adapter](../../../String_World/harness/adapters/README.md).

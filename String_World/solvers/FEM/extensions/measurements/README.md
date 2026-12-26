# FEM contact measurements

The [contact patch](contact_forces.diff) adds sampled forces to a separate
build of the pinned solver. The [builder](../../../../harness/fem/build.py)
applies the patch only to the copy in `$SW_OUT/build/fem/contact`. Select
`shuffle --variant contact` using the [task launcher](../../../../../tasks/daily_life/shuffle/README.md).

The optional `--contact-samples FIRST STRIDE` arguments to `cs_run` refer to
accepted steps, starting at one. For example, `11 10` samples steps 11, 21,
31 and so on. Read `observations/x_N.npy` for positions in metres and
`observations/fr_N.npy` for forces in newtons. Each row contains three
float32 components in solver vertex order.

For the card scene, the observer recovers the resultant contact reaction by
discrete momentum balance at the accepted position. In metres, seconds and
newtons the equation is `f = M (x - x_predicted) / dt² + ∇U_elastic + ∇U_bending`.
The predictor includes gravity. The observer evaluates the terms before the
velocity and plastic state updates. It writes zero for held or prescribed
nodes. A stopped iterative solve can contribute its residual to this estimate.
An additional force in another scene would need its own term in the balance.
Interpret
the vector norm at one node separately from the sum of all nodal norms.
The latter measures total load and can differ from the norm of the net force.

For regression, compare ordinary saved positions from independent stock and
contact runs with the same configuration, then check the sampled clock and
nodal loads against the task measurements. Contact sampling adds data
transfers and disk I/O. Keep the timing of each build separate.

# Bimanual FEM extensions

This contains reusable simulator-side implementation imported from VVeiCao's
bimanual branch. Task code is in [Objects/bimanual](../../../../Objects/bimanual/README.md).

- `compliant_hand.py`: construct force-capped compliant finger bodies and read
  their simulated forces/poses. See [COMPLIANT_HAND.md](COMPLIANT_HAND.md).
- `patches/springs.diff`: the spring-enabled solver variant.
- `patches/buckle_patched.diff`: buckle/battery variant layered on springs.
- `patches/ckpt.diff`: checkpoint variant layered on springs.

Apply the required patch set to a separate source/build tree named by
`SW_SPRING_SRC`; the task README names its exact required build. Stock FEM source
and provenance hashes remain unchanged. New simulator changes should be added
here or in an appropriate backend/module, not copied into each task directory.

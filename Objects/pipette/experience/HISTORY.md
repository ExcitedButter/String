# Original Harness history coverage

The full source history was indexed before selecting Events. All collected result/diagnostic summaries were screened; raw trajectories, contact histories and counterexamples were inspected for the retained episodes. This does not mean every raw scalar or video frame was manually interpreted. An empty/missing observation is not a successful execution.

| History segment | Evidence reviewed | Interpretation and exclusions |
|---|---|---|
| Pickup, mounting and pressing | Original rack/lying-tool studies, supplied-scene failed mounting/plunger/ejection diagnostics and finite-drive controller attempts. | Tip seating, body grip and thumb-button access remain separate; unsuccessful impedance variants preserved. |
| Source tube and rack return | Full controller histories of source_grip_v2,source_return_v1/v2; source_full_pose_alignment_recovery branch and source-pour claim reports. | One loaded digit is not opposing grip; first rack-return and source-return failures are not omitted. |
| Latest delivered version | bomex250_guided_release_v6,96.81s storednative timeline including true-size receiving beaker and revised pour/return. | Existing latest5Events retained byte-identically. Earlier90.539s model is historical only and is not substituted for latest geometry or action. |
| Numerical/recovery boundary | Inlet half-step dose comparison, MLS long-duration static checks, plunger/pour checkpoint repeats and macroscale inventory comparisons. | Volume conservation does not imply accurate dose, microscopic recovery or long-duration convergence. Failed checks remain explicit, not reclassified by a rendered video. |

The result index preserves every collected source path, hash and status, including unsuccessful and interrupted branches. Nonselected results remain available rather than becoming artificial Events.

- [Original file index](source-evidence/original-file-index.json)
- [Result and diagnostic index](source-evidence/history-result-index.json)
- [Decision-report index](source-evidence/decision-report-index.json)
- [Selected evidence source manifest](source-evidence/selected-source-manifest.json)
- [Review scope](review-scope.json)

Original full logs remain in the archived research directories and the audit capture identified by SHA. Reading/recomputing the bundled Event citations requires no Mac, GL or Maui connection. Large full raw trajectories are not embedded in this Git source tree.

# Original Harness history coverage

The full source history was indexed before selecting Events. All collected result/diagnostic summaries were screened; raw trajectories, contact histories and counterexamples were inspected for the retained episodes. This does not mean every raw scalar or video frame was manually interpreted. An empty/missing observation is not a successful execution.

| History segment | Evidence reviewed | Interpretation and exclusions |
|---|---|---|
| Acquisition and unfolding | Early robot_v1 and revision5–28 attempts; bunched entry, self-contact, empty closure, material coverage and force/readback. | Retained failed early grip and empty closure; acquired material motion is checked independently of wrist motion. |
| Spread, sleeves, body fold | Native material transport reports, prefix/suffix revisions, failed cuff transport and latest14948vertex trajectory. | Retained failed58.7s lift versus later spread, and cuff-return counterexample; no short-lift-to-full-fold generalization. |
| Release and source boundary | Full38640sample300Hz force record,183command ledger, all-vertex final geometry and60.6s reference reset. | Final release checked through unloading and material motion; reset is not silently treated as continuous native physics. |

The result index preserves every collected source path, hash and status, including unsuccessful and interrupted branches. Nonselected results remain available rather than becoming artificial Events.

- [Original file index](source-evidence/original-file-index.json)
- [Result and diagnostic index](source-evidence/history-result-index.json)
- [Decision-report index](source-evidence/decision-report-index.json)
- [Selected evidence source manifest](source-evidence/selected-source-manifest.json)
- [Review scope](review-scope.json)

Original full logs remain in the archived research directories and the audit capture identified by SHA. Reading/recomputing the bundled Event citations requires no Mac, GL or Maui connection. Large full raw trajectories are not embedded in this Git source tree.

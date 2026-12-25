---
name: aero-commit-branch-rules
description: The user's standing rules for commits, branches and code boundaries in aero_solver (trailer, ignored dirs, dev/master flow, C++17/C++20 header separation)
metadata:
  type: feedback
---

Commits end with `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>`; never commit anything under output/, build/ or .superpowers/ (add files by name, never `git add -A`). `dev` is the working branch; `master` receives tested milestones only after the user has reviewed the measurements; there is no `origin` remote, only `upstream` (never push). No translation unit may include both a contact_solver (C++20) header and a Cirrus (C++17) header; every change under src/cirrus/ gets a row in src/cirrus/IMPORT.md.

**Why:** the user set these as standing constraints when S1 started (2026-10-03/04) and reaffirmed them for S2/S3; the header rule is the design spec's §7 isolation of the two code bases.

**How to apply:** check the trailer and the staged file list before every commit; merge to master only when the user says so; keep the air facade (src/air/air_facade.h, air_types.h) Cirrus-free. See [[aero-sdd-streams]].

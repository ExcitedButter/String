# From object images to physical priors

Investigate the sample's materials, construction, dimensions and mass before modeling and fitting. This work can run alongside visual reconstruction. Use available web, catalog and PDF tools. Simulator APIs explain an implementation. Product evidence must come from the object and relevant sources.

## Identify candidates

Inspect clear multiview images from permitted inputs. Save representative frames or crops with video, camera and timestamp. Note shape, surface and weave, tips, coverings, labels, brands, seams, visible cores and dimensions supported by calibration. Color and task name are weak clues. Distinguish observed features from inferred structure.

Search for combinations of visible features, dimensions, use and plausible names. Try synonyms or additional languages where useful. Compare images, specifications and construction on manufacturer pages, retail listings, catalogs, manuals and technical sheets. Record whether an image search used keywords or the source image. Research can proceed without buying, signing in or identifying an exact model.

Open promising sources and check specifications. Prefer sample measurements, then matching manufacturer specifications, credible product listings, primary material studies and corroborating information. Trace copied specifications to their common source. When an exact match is uncertain, keep credible candidates and explicit matches and differences. Extract ranges for the product family or material class where supported.

## What to extract

Collect the applicable information and leave unsupported quantities unknown.

- Dimensions, cross-section, thickness, net weight, mass per length or area and density. Distinguish models, lengths, single items, sets, packaging and shipping weights.
- Material composition, weave or layers, solid or hollow construction, cores, filling, ballast, ends, seams and rigid parts. Similar surfaces can hide different interiors.
- Sourced elongation, tensile, bending and torsional response, viscoelasticity and hysteresis. If a product lacks mechanical data, look for literature on the supported material and structure.
- Relevant contact pairs and friction evidence. Surface friction, internal fiber friction, macroscopic hysteresis and solver joint `frictionloss` describe different phenomena.

Preserve formulas, units and applicability. For example, estimate mass from matching linear density times measured length and account separately for tips or filling. A fiber modulus cannot be used directly as the effective bending modulus of a braid. Product hardness requires a separate model before any conversion to Young's modulus. Investigate discrepancies with measured mass or calibrated dimensions and preserve the original measurements.

## Preserve useful evidence

Keep a concise record under `research/object_research/`, such as `evidence.md` and `priors.json` or the existing equivalent.

- Record image provenance, features, queries, dates, visited links, candidate identities and comparisons. State which tools, pages or specifications were unavailable.
- For each property, record value or class, units, range, source, conversions, conflicts and scope of the match. Distinguish a verified match, product family, material class and engineering assumption.
- State whether the property is fixed, fitted or used only in sensitivity analysis. Record remaining uncertainty and the most useful next check.

Keep relevant excerpts, screenshots and links. Avoid downloading entire sites. After a reasonable search, continue supported work under stated assumptions even if the exact model is unknown. Stop when independent checks add no information. Record what new evidence would change the conclusion.

## Connect research to fitting

Complete and version this review before the first material search. Add evidence before introducing a new mechanism or expanding a range. Determine which mechanisms the object supports, then check implementation, excitation and identifiability. Bound uncertain quantities explicitly.

For work already underway, preserve earlier experiments, assumptions and provenance dates. Fill research gaps before the next material decision. Label later research with its actual date and use. It cannot retroactively serve as a prior or an independent check. New information alone changes no parameter, frozen state or acceptance threshold. For a material conflict with a frozen model, reopen it under the [fit gate](FIT_GATE.md), revalidate affected claims and reuse unaffected results.

Restrict searches to public product information and general material knowledge. Reconstructions, fit answers and control trajectories from previous tasks and private conversations remain outside the input scope.

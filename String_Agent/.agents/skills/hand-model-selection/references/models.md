# Hand model candidates and integration limits

The source review on 2026-10-02 recorded the commits in [sources.json](sources.json). The table describes candidate methods. Performance on a particular object needs a separate comparison.

| Method | Documented capability | How to compare |
| --- | --- | --- |
| [WiLoR](https://github.com/rolpotamias/WiLoR) | Image hand localization and 3D reconstruction, with detector and MANO estimation weights | Initialize local poses per view, then fit across calibrated views |
| [HaMeR](https://github.com/geopavlakos/hamer) | Transformer-based single-image MANO reconstruction | Compare with WiLoR using both common crops and the native pipelines. Preserve the definitions of the source variables. |
| [Dyn-HaMR](https://github.com/ZhengdiYu/Dyn-HaMR) | World hand trajectories and temporal optimization for moving monocular cameras, initialized with HaMeR or other estimates | Test temporal fitting over a short window. Supply the validated cameras and chosen initialization to keep one world frame. |

The [WiLoR documentation](https://github.com/rolpotamias/WiLoR#readme) describes `--fast` as a half-precision and depth-pruning path. Record precision and compare on identical input before adopting it. Keep this effect separate from architecture comparisons. Identify WiLoR-mini explicitly as the simplified demo implementation.

The [HaMeR documentation](https://github.com/geopavlakos/hamer#readme) provides code, pretrained data links and separate MANO asset requirements. Fetch only the inference dependencies for a small comparison. Skip training and benchmark datasets such as FreiHAND and HO-3D.

The reviewed [Dyn-HaMR documentation](https://github.com/ZhengdiYu/Dyn-HaMR#readme) supports known cameras and externally supplied 2D and 3D initial estimates. Keep independently verified multiview calibration in place when considering its camera estimation or optional VIPE and SLAM paths. The HMP prior requires 128-frame chunks in the reviewed configuration. Label a shorter run without HMP as a separate variant. Identify the tracking and hand-identity updates from the November 2025 version separately from the paper configuration. Integration still requires implementing and validating shared MANO optimization across calibrated cameras.

Check MANO assets and left/right conversions for all candidates. Keypoints from tools such as MediaPipe are observations with uncertainty. They provide neither independent 3D truth nor a complete MANO surface. Repeated trials of one checkpoint measure repeatability.

Consider other upstream methods only when they address a specific failure such as occlusion, depth, identity or finger contact, and can be tested within budget. Record changes to models, detectors, weights and temporal priors individually. Follow upstream licenses and the user's authorization. Report missing dependencies and unperformed comparisons.

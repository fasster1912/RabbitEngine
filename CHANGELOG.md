# Changelog

## Unreleased — local surface interaction

- Add an original, bounded material-space surface-grab solver for animated indexed meshes: metric support, relaxation, UV seam continuity and guarded strain/triangle area. Optional per-vertex permission fields keep protected positions and normals unchanged.
- Include synthetic regression tests and an executable synthetic example; no model-specific bindings, captures, assets, or editor integration are distributed with this change.

## Unreleased — articulated motion, materials and viewport

- Generic articulated joint drive, pose-driven corrective channels and procedural barbell squat IK with independent body tests and a CC0 bar prop.
- Original regional skin detail and optional skin-scattering/fabric optical profiles; synthetic tests validate engineering behavior, not medical realism.
- Mounted garment contact, strain and moisture transport, a rig/cloth inspector and experimental source-rig retargeting. The fitted local assets and adapter sidecars are not distributed; the public CC0 scene exposes only supported controls.
- Time-based zoom, orthographic orbit/level/top modes, aspect-matched framebuffers and stationary world stage infrastructure. Roam/Track and fitted garment interaction require a compatible local actor; independent route and solver tests remain public.
- Retain the CC0 public default and disabled private import guard. No new private model, texture, license-restricted data, or binary is included.

## Audit and correctness fixes

- Make native screenshot and bounded frame reports reliable: successful exit requires the requested capture to be written; capture errors fail explicitly.
- Keep unsupported body-shape navigation on the selected model, add transactional multilevel edit history, and make fixed-step clock/drop accounting observable.
- Add bounded frame profiling and cache unchanged paused primary views while preserving live comparison; benchmark in actual workloads rather than claiming a universal speedup.
- Expose per-substep tissue projection and energy correction diagnostics without changing the existing solver equations. Add deterministic tests and [projection semantics](crates/rabbit-body/docs/projection-diagnostics-s3a.md).
- Correct orthographic view consistency and render diagnostics; validate independent public fixtures. Improve local cloth reset/disable lifecycle and instrumentation without distributing the fitted packets.
- Public CC0 default, disabled local model adapters, and existing asset/data licensing are unchanged.

## First community source snapshot

- Modular Rust/wgpu engine: independent body mechanics, surface contracts, cloth, render, integration and editor crates.
- Original calibrated HDR studio fixtures; explicit exposure and lighting diagnostics; key visibility and skin/fibre material experiments.
- XPBD shell core with independent strain/shear, hinge and soft attachment constraints.
- Local-model adapter preparation is excluded from distribution; imported-asset paths are disabled. The public default is the neutral CC0 technical-suit fixture.
- Windows source build, fixed-step tests, shader validation, native CC0 editor smoke and headless capture verified.
- MIT source license and separate third-party data notices. No binary installer or private character package is distributed.

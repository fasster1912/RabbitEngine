# Local material-space surface grab

`rabbit_body::surface_grab` implements a local, bounded surface displacement layered over an existing animated indexed triangle mesh. It does not depend on rendering, a particular character, or a new dependency. All lengths are SI metres; supported brush radii are 12–150 mm.

## Host contract

1. Ray-pick the nearest visible eligible triangle in the fully posed scene, including occluders. `SurfaceGrab::bind` receives the original triangle indices and barycentric coordinates, posed vertex positions and eligible triangle index buffer. Reject invalid or occluded hits. Never use a stale hit from a replaced mesh.
2. Optional `bind_masked` additionally takes one finite weight in [0,1] per vertex. A zero weight strictly protects that vertex position and authored normal; tapered positive weights reduce support near boundaries. The solver rejects a picked triangle with a zero-weight corner, and includes incident triangles for strain checks. Author any host-specific mask independently. The mask is a spatial support multiplier, not a medical model.
3. Each frame, take fresh positions without the previous grab output. Get the material point with `anchor`, then call `advance(dt, Some(offset), positions)` with an offset in packet coordinates. To release pass `None`, until `metrics().settled`. Frame intervals are 0–250 ms; handle longer interruptions separately. Call `deform` once on fresh positions and normals. Do not accumulate output as input. Rebind on topology or LOD replacement.
4. Observe `GrabMetrics` and `displacements()` after a successful `deform`. `max_site_weight()` provides the normalized maximum support when the host needs a stricter per-vertex travel bound. The restoring-force estimate is a proxy, not a measured force.

## Mechanics and limitations

- Compact metric support follows edge-connected triangles, including compatible exact split UV seams, not disconnected nearby sheets. The support measure is Euclidean, not geodesic.
- Two relaxation modes transport stored displacement in the current material basis. Below 1 μm on release, the modes reset exactly. Normals follow the local rotation of authored geometry.
- Directional limits and a second current-pose limiter bound extra absolute engineering edge strain to 0.60 and preserve at least 20% signed projected area on nondegenerate triangles. The model is not volumetric FEM, tissue self-contact, or a clinical skin simulation.
- Picking, eligibility, occluders, pose and renderer integration belong to the host. This release intentionally does not distribute character-specific masks, model bindings or a new public editor tool.

## Reproducible asset-free checks

```powershell
cargo run --locked --release -p rabbit-body --example surface_grab
cargo test --locked --release -p rabbit-body --test surface_grab
```

The synthetic sheet example reports moved vertices, anchor travel, edge strain, exact preservation of protected vertices and exact reset. The tests cover metric scaling, transport, frame-rate parity, strain and foldover limits, UV seams, disconnected sheets, transactional errors, protected positions and normals, and exact recovery. An optional ignored synthetic timer is not an avatar-frame performance benchmark.

//! A local material-space grab on a live, indexed skin surface. SI metres.
//! Use fresh (skinned but not grabbed) arrays each frame. See docs/surface-grab.md.
use crate::math::{add, cross, dot, mul, norm, sub, unit, V};
use crate::TISSUE_FIXED_STEP_S;
use std::collections::{HashMap, VecDeque};

const ZERO: V = [0.; 3];
const EDGE_BOUND: f64 = 0.60;
const FLOOR_AREA_RATIO: f64 = 0.20;
const QUIET_M: f64 = 0.000001;
type F3 = [f32; 3];
type E = &'static str;
fn wide(p: F3) -> V {
    p.map(f64::from)
}
fn narrow(p: V) -> F3 {
    p.map(|x| x as f32)
}
fn valid(p: F3) -> bool {
    p.iter().all(|v| v.is_finite() && v.abs() < 1e5)
}
fn key(p: F3) -> [u32; 3] {
    p.map(|x| if x == 0. { 0 } else { x.to_bits() })
}
fn ordered_edge(a: [u32; 3], b: [u32; 3]) -> ([[u32; 3]; 2], bool) {
    if a < b {
        ([a, b], true)
    } else {
        ([b, a], false)
    }
}
fn material_basis(a: V, b: V, c: V) -> Option<[V; 3]> {
    let edge = sub(b, a);
    let n = cross(edge, sub(c, a));
    if norm(n) < 1e-14 || norm(edge) < 1e-8 {
        return None;
    }
    let t = unit(edge);
    let n = unit(n);
    Some([t, cross(n, t), n])
}
fn local(v: V, b: [V; 3]) -> V {
    b.map(|ax| dot(ax, v))
}
fn world(v: V, b: [V; 3]) -> V {
    add(add(mul(b[0], v[0]), mul(b[1], v[1])), mul(b[2], v[2]))
}

#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct GrabMetrics {
    /// Actual displacement of the picked material point (barycentric), metres.
    pub displacement_m: f32,
    /// Elastic restoring force estimate, newtons. Not a calibrated measurement.
    pub reaction_n: f32,
    /// Bound on absolute engineering strain added to any affected edge in this pose.
    pub strain_bound: f32,
    /// Largest measured absolute edge strain after deform() relative to its pre-grab pose.
    pub peak_edge_strain: f32,
    pub speed_m_s: f32,
    pub affected_vertices: usize,
    /// Requested target and/or output had to be projected into the admissible region.
    pub clamped: bool,
    /// Released and fully returned to the posed shape (no residual).
    pub settled: bool,
}
#[derive(Clone, Debug)]
struct Site {
    vid: usize,
    w: f64,
    normal_slot: usize,
}
#[derive(Clone, Debug)]
struct Face {
    ids: [usize; 3],
    base_n: V,
}
// Positions of sites are read from the current animator pose, never from last frame's output.
#[derive(Clone, Debug)]
pub struct SurfaceGrab {
    anchor_ids: [usize; 3],
    bary: V,
    vertex_count: usize,
    radius: f64,
    sites: Vec<Site>,
    faces: Vec<Face>,
    scratch: Vec<[V; 2]>,
    max_weight: f64,
    fast: V,
    slow: V,
    carry: f64,
    local_d: V,
    speed: f64,
    input_clamped: bool,
    metrics: GrabMetrics,
}
impl SurfaceGrab {
    /// `skin_indices` must describe only the permitted skin surface, never clothing/eyes.
    /// `tri` is the actual picked index triplet (not a triangle number). Positions and
    /// radius are in metres. Only the edge-connected sheet around that triangle moves.
    pub fn bind(
        pos: &[F3],
        skin_indices: &[u32],
        tri: [u32; 3],
        bary: F3,
        radius_m: f32,
    ) -> Result<Self, E> {
        Self::bind_impl(pos, skin_indices, tri, bary, radius_m, None)
    }

    /// Same edge-connected solver, with an explicit rest-space permission
    /// field. Zero-weight protected vertices are fixed even on incident faces;
    /// the allowed weights taper into the boundary, rather than cutting away
    /// the adjacent triangles from the solver's strain checks.
    pub fn bind_masked(
        pos: &[F3],
        skin_indices: &[u32],
        tri: [u32; 3],
        bary: F3,
        radius_m: f32,
        mask: &[f32],
    ) -> Result<Self, E> {
        if mask.len() != pos.len() || !mask.iter().all(|w| (0.0..=1.0).contains(w)) {
            return Err("invalid surface permission field");
        }
        if tri
            .iter()
            .any(|&i| mask.get(i as usize).is_none_or(|&w| w <= 0.))
        {
            return Err("picked face includes protected material");
        }
        Self::bind_impl(pos, skin_indices, tri, bary, radius_m, Some(mask))
    }
    fn bind_impl(
        pos: &[F3],
        skin_indices: &[u32],
        tri: [u32; 3],
        bary: F3,
        radius_m: f32,
        mask: Option<&[f32]>,
    ) -> Result<Self, E> {
        if !(0.012..=0.15).contains(&radius_m)
            || skin_indices.is_empty()
            || !skin_indices.chunks_exact(3).remainder().is_empty()
            || !bary.iter().all(|x| (-0.0001..=1.0001).contains(x))
        {
            return Err("invalid grab radius, barycentrics, or skin index stream");
        }
        let b = wide(bary).map(|v| v.clamp(0., 1.));
        let sum = b.iter().sum::<f64>();
        if (sum - 1.).abs() > 0.001 {
            return Err("invalid barycentric sum");
        }
        let b = mul(b, 1. / sum);
        let hit = tri.map(|i| i as usize);
        if hit.iter().any(|&i| i >= pos.len() || !valid(pos[i])) {
            return Err("invalid picked vertex");
        }
        let [a, e, f] = hit.map(|i| wide(pos[i]));
        material_basis(a, e, f).ok_or("degenerate picked triangle")?;
        let center = add(add(mul(a, b[0]), mul(e, b[1])), mul(f, b[2]));
        let radius = f64::from(radius_m);
        // Compact C1 kernel is evaluated in metres, not graph hops.
        let mut weights = Vec::with_capacity(pos.len());
        for (i, &p) in pos.iter().enumerate() {
            if !valid(p) {
                return Err("invalid posed coordinates");
            }
            let dp = sub(wide(p), center);
            let allowed = mask.map_or(1., |m| f64::from(m[i]));
            weights.push((1. - dot(dp, dp) / (radius * radius)).max(0.).powi(2) * allowed);
        }
        let normalization = (0..3).map(|i| b[i] * weights[hit[i]]).sum::<f64>();
        if normalization < 0.15 {
            return Err("triangle too coarse for this brush radius");
        }
        let mut selected = hit;
        selected.sort_unstable();
        let mut tris = Vec::new();
        let mut picked = None;
        let mut edges = HashMap::<[[u32; 3]; 2], Vec<(usize, bool)>>::new();
        for t in skin_indices.chunks_exact(3) {
            let ids = [t[0] as usize, t[1] as usize, t[2] as usize];
            if ids.iter().any(|&i| i >= pos.len()) {
                return Err("skin index out of bounds");
            }
            if ids.iter().all(|&i| weights[i] == 0.) {
                continue;
            }
            let [p, q, r] = ids.map(|i| wide(pos[i]));
            let area = cross(sub(q, p), sub(r, p));
            if norm(area) < 1e-14 {
                continue;
            }
            let id = tris.len();
            tris.push((ids, unit(area)));
            let mut s = ids;
            s.sort_unstable();
            if s == selected {
                picked = Some(id)
            }
            // Exact shared edges close split UV seams, not merely nearby positions. Do not
            // bridge a folded limb, disconnected sleeve, non-manifold edge, or isolated point.
            for j in 0..3 {
                let i0 = ids[j];
                let i1 = ids[(j + 1) % 3];
                if weights[i0].max(weights[i1]) == 0. {
                    continue;
                }
                let (k, dir) = ordered_edge(key(pos[i0]), key(pos[i1]));
                edges.entry(k).or_default().push((id, dir));
            }
        }
        let seed = picked.ok_or("selected face is not on supplied skin")?;
        let mut near = vec![Vec::<usize>::new(); tris.len()];
        let mut seam_pairs = Vec::new();
        for e in edges.values() {
            if let [(a, d0), (b, d1)] = e.as_slice() {
                if d0 != d1 && dot(tris[*a].1, tris[*b].1) > -0.8 {
                    near[*a].push(*b);
                    near[*b].push(*a);
                    // Split UV vertices on a real sewn edge share the change of
                    // geometric normal, while their authored normals remain distinct.
                    for u in tris[*a].0 {
                        for v in tris[*b].0 {
                            if u != v && key(pos[u]) == key(pos[v]) {
                                seam_pairs.push((u, v));
                            }
                        }
                    }
                }
            }
        }
        let mut queue = VecDeque::from([seed]);
        let mut seen = vec![false; tris.len()];
        seen[seed] = true;
        let mut map = HashMap::new();
        let mut sites = Vec::new();
        let mut faces = Vec::new();
        while let Some(t) = queue.pop_front() {
            let ids = tris[t].0.map(|vid| {
                *map.entry(vid).or_insert_with(|| {
                    let idx = sites.len();
                    sites.push(Site {
                        vid,
                        w: weights[vid] / normalization,
                        normal_slot: idx,
                    });
                    idx
                })
            });
            faces.push(Face { ids, base_n: ZERO });
            for &j in &near[t] {
                if !seen[j] {
                    seen[j] = true;
                    queue.push_back(j)
                }
            }
        }
        // A non-manifold connection can cut the component at a vertex shared with a
        // rejected face. Pin such boundary vertices; don't deform unaccounted faces.
        let mut pin = vec![false; sites.len()];
        for (t, (ids, _)) in tris.iter().enumerate() {
            if !seen[t] {
                for i in ids {
                    if let Some(&j) = map.get(i) {
                        pin[j] = true
                    }
                }
            }
        }
        for (s, p) in sites.iter_mut().zip(pin) {
            if p {
                s.w = 0.
            }
        }
        let renorm = (0..3)
            .map(|j| b[j] * sites[*map.get(&hit[j]).expect("seed vertex")].w)
            .sum::<f64>();
        if renorm < 0.15 {
            return Err("no supported material at boundary");
        }
        for s in &mut sites {
            s.w /= renorm;
        }
        // Weld normals only along matched manifold edges on the actual selected sheet;
        // never blend two incident sheets merely because a single vertex is coincident.
        let mut parent = (0..sites.len()).collect::<Vec<_>>();
        fn find(parent: &mut [usize], mut i: usize) -> usize {
            while parent[i] != i {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            i
        }
        for (u, v) in seam_pairs {
            if let (Some(&i), Some(&j)) = (map.get(&u), map.get(&v)) {
                let a = find(&mut parent, i);
                let b = find(&mut parent, j);
                parent[b] = a;
            }
        }
        for (i, s) in sites.iter_mut().enumerate() {
            s.normal_slot = find(&mut parent, i);
        }
        let active = sites.iter().filter(|s| s.w > 0.).count();
        let max_weight = sites.iter().map(|s| s.w).fold(0., f64::max);
        let scratch = vec![[ZERO; 2]; sites.len()];
        Ok(Self {
            anchor_ids: hit,
            bary: b,
            vertex_count: pos.len(),
            radius,
            sites,
            faces,
            scratch,
            max_weight,
            fast: ZERO,
            slow: ZERO,
            carry: 0.,
            local_d: ZERO,
            speed: 0.,
            input_clamped: false,
            metrics: GrabMetrics {
                affected_vertices: active,
                settled: true,
                ..GrabMetrics::default()
            },
        })
    }
    pub fn anchor(&self, pos: &[F3]) -> Option<F3> {
        if pos.len() != self.vertex_count || self.anchor_ids.iter().any(|&i| !valid(pos[i])) {
            return None;
        }
        let [a, b, c] = self.anchor_ids.map(|i| wide(pos[i]));
        material_basis(a, b, c)?;
        Some(narrow(add(
            add(mul(a, self.bary[0]), mul(b, self.bary[1])),
            mul(c, self.bary[2]),
        )))
    }
    pub fn metrics(&self) -> GrabMetrics {
        self.metrics
    }
    /// Per-vertex offset magnitudes (metres) from the last successful deform.
    /// Iterate only the compact positive-weight sites, without copying a full packet.
    pub fn displacements(&self) -> impl Iterator<Item = (usize, f32)> + '_ {
        let d = self.metrics.displacement_m as f64;
        self.sites
            .iter()
            .filter(|s| s.w > 0.)
            .map(move |s| (s.vid, (s.w * d) as f32))
    }
    /// Compact edge-connected patch weights, independent of the current
    /// displacement. A local appearance response can follow the same material
    /// sites as the grab even during recovery after geometry settles.
    /// Largest normalized patch weight; callers can cap every target site
    /// rather than only the picked barycentric point.
    pub fn max_site_weight(&self) -> f32 {
        self.max_weight as f32
    }
    pub fn site_weights(&self) -> impl Iterator<Item = (usize, f32)> + '_ {
        self.sites
            .iter()
            .filter(|s| s.w > 0.)
            .map(|s| (s.vid, s.w as f32))
    }
    fn basis(&self, pos: &[F3]) -> Result<[V; 3], E> {
        if pos.len() != self.vertex_count {
            return Err("grab mesh size changed");
        }
        let [a, b, c] = self.anchor_ids.map(|i| pos[i]);
        if !valid(a) || !valid(b) || !valid(c) {
            return Err("nonfinite anchor");
        }
        material_basis(wide(a), wide(b), wide(c)).ok_or("collapsed anchor")
    }
    /// Anisotropic compliant target projection in the triangle's material frame.
    fn admit(&self, x: V) -> (V, bool) {
        let t = (self.radius * 0.52).min(0.030) / self.max_weight;
        let n = if x[2] >= 0. {
            (self.radius * 0.42).min(0.024)
        } else {
            (self.radius * 0.21).min(0.010)
        } / self.max_weight;
        let ell = (x[0] / t).powi(2) + (x[1] / t).powi(2) + (x[2] / n).powi(2);
        if ell > 1. {
            (mul(x, 1. / ell.sqrt()), true)
        } else {
            (x, false)
        }
    }
    /// A target is a world/mesh-space offset in metres relative to the *ungrabbed*
    /// barycentric point; None means release. Rigid motion of the body transports
    /// the material basis and local history instead of adding artificial stretch.
    pub fn advance(&mut self, dt_s: f64, requested: Option<F3>, pos: &[F3]) -> Result<(), E> {
        if !(0.0..=0.25).contains(&dt_s) {
            return Err("invalid grab timestep");
        }
        if requested.is_some_and(|x| x.iter().any(|v| !v.is_finite())) {
            return Err("invalid grab target");
        }
        let basis = self.basis(pos)?;
        let released = requested.is_none();
        let (goal, limited) = self.admit(local(wide(requested.unwrap_or([0.; 3])), basis));
        let h = TISSUE_FIXED_STEP_S;
        let count = ((self.carry + dt_s) / h + 1e-9).floor() as usize;
        self.carry = (self.carry + dt_s - count as f64 * h).max(0.);
        // Parallel fast elastic and slow retarded modes, anisotropic loading/recovery;
        // the analytic update of each linear mode is unconditionally stable.
        let taus = if released {
            [0.075, 0.050, 0.17, 0.13]
        } else {
            [0.034, 0.026, 0.11, 0.085]
        };
        let rate = taus.map(|tau: f64| 1. - (-h / tau).exp());
        for _ in 0..count {
            let old = self.local_d;
            for (i, &g) in goal.iter().enumerate() {
                let n = usize::from(i == 2);
                self.fast[i] += (g - self.fast[i]) * rate[n];
                self.slow[i] += (g - self.slow[i]) * rate[n + 2];
            }
            if released && norm(self.fast).max(norm(self.slow)) < QUIET_M {
                self.fast = ZERO;
                self.slow = ZERO;
            }
            self.local_d = add(mul(self.fast, 0.82), mul(self.slow, 0.18));
            self.speed = norm(sub(self.local_d, old)) / h;
        }
        self.input_clamped = limited;
        self.metrics.settled = released && self.local_d == ZERO;
        // No mesh writes/copies in the integrator. Geometry diagnostics are measured
        // on deform, in the same actual pose to which the renderer applies offsets.
        Ok(())
    }
    /// Deform fresh arrays in place, keep topology and authored shading normals, no
    /// per-frame allocations. Caller must discard/rebind on topology or model changes.
    pub fn deform(&mut self, pos: &mut [F3], normals: &mut [F3]) -> Result<GrabMetrics, E> {
        let basis = self.basis(pos)?;
        if normals.len() != self.vertex_count {
            return Err("grab normal count mismatch");
        }
        let d = world(self.local_d, basis);
        let mut factor: f64 = 1.;
        let mut max_gradient: f64 = 0.;
        let mut measured: f64 = 0.;
        // Validate first, then write, so malformed input cannot partially modify a mesh.
        for s in &self.sites {
            if !valid(pos[s.vid]) || !valid(normals[s.vid]) {
                return Err("invalid patch vertices/normals");
            }
        }
        if d != ZERO {
            // Differential of F(p)=p+w(p)d. Bound every affected edge length change
            // and keep signed projected area >=20% on all nondegenerate triangles.
            for face in &mut self.faces {
                let [a, b, c] = face.ids.map(|i| wide(pos[self.sites[i].vid]));
                let [wa, wb, wc] = face.ids.map(|i| self.sites[i].w);
                let u = sub(b, a);
                let v = sub(c, a);
                let nn = cross(u, v);
                face.base_n = nn;
                let n2 = dot(nn, nn);
                for (e, dw) in [(u, wb - wa), (v, wc - wa), (sub(c, b), wc - wb)] {
                    let len = norm(e);
                    if len > 1e-10 {
                        max_gradient = max_gradient.max(dw.abs() / len)
                    } else if dw.abs() > 1e-9 {
                        factor = 0.;
                    }
                }
                if n2 > 1e-28 {
                    let slope = dot(
                        add(mul(cross(v, nn), wb - wa), mul(cross(nn, u), wc - wa)),
                        d,
                    ) / n2;
                    if slope < -(1. - FLOOR_AREA_RATIO) {
                        factor = factor.min((1. - FLOOR_AREA_RATIO) / -slope)
                    }
                }
            }
            let bound = max_gradient * norm(d);
            if bound > EDGE_BOUND {
                factor = factor.min(EDGE_BOUND / bound)
            }
        }
        let d = mul(d, factor);
        if d != ZERO {
            self.scratch.fill([ZERO; 2]);
            for face in &self.faces {
                let [a, b, c] = face.ids.map(|i| wide(pos[self.sites[i].vid]));
                let [wa, wb, wc] = face.ids.map(|i| self.sites[i].w);
                let u = sub(b, a);
                let v = sub(c, a);
                let um = add(u, mul(d, wb - wa));
                let vm = add(v, mul(d, wc - wa));
                let new_n = cross(um, vm);
                for (old, new) in [(u, um), (v, vm), (sub(v, u), sub(vm, um))] {
                    let len = norm(old);
                    if len > 1e-10 {
                        measured = measured.max((norm(new) / len - 1.).abs())
                    }
                }
                for i in face.ids {
                    let n = &mut self.scratch[self.sites[i].normal_slot];
                    n[0] = add(n[0], face.base_n);
                    n[1] = add(n[1], new_n)
                }
            }
            for s in &self.sites {
                let [n0, n1] = &self.scratch[s.normal_slot];
                if s.w > 0. {
                    let p = &mut pos[s.vid];
                    *p = narrow(add(wide(*p), mul(d, s.w)));
                    // Shortest-arc rotation transports the *authored* smooth normal, not
                    // a flat-shaded replacement. Preserve UV/hard-normal splits.
                    if norm(*n0) > 1e-12 && norm(*n1) > 1e-12 {
                        let prev = unit(*n0);
                        let next = unit(*n1);
                        let ax = cross(prev, next);
                        let co = dot(prev, next).clamp(-1., 1.);
                        if co > -0.99999 {
                            let n = wide(normals[s.vid]);
                            let t = cross(ax, n);
                            normals[s.vid] =
                                narrow(unit(add(add(n, t), mul(cross(ax, t), 1. / (1. + co)))));
                        }
                    }
                }
            }
        }
        let q = mul(self.local_d, factor);
        self.metrics.displacement_m = norm(d) as f32;
        self.metrics.strain_bound = (max_gradient * norm(d)) as f32;
        self.metrics.peak_edge_strain = measured as f32;
        self.metrics.speed_m_s = (self.speed * factor) as f32;
        self.metrics.reaction_n = norm([
            q[0] * 220.,
            q[1] * 220.,
            q[2] * if q[2] > 0. { 300. } else { 480. },
        ]) as f32;
        self.metrics.clamped = self.input_clamped || factor < 0.999999;
        Ok(self.metrics)
    }
}

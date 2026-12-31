use rabbit_body::surface_grab::{GrabMetrics, SurfaceGrab};
use std::time::Instant;
type F = [f32; 3];
#[derive(Clone)]
struct Mesh {
    p: Vec<F>,
    n: Vec<F>,
    idx: Vec<u32>,
    side: usize,
}
impl Mesh {
    fn grid(side: usize, h: f32) -> Self {
        let mut p = Vec::new();
        let mut idx = Vec::new();
        let pitch = side + 1;
        for j in 0..=side {
            for i in 0..=side {
                p.push([
                    (i as f32 - side as f32 * 0.5) * h,
                    (j as f32 - side as f32 * 0.5) * h,
                    0.,
                ]);
            }
        }
        for j in 0..side {
            for i in 0..side {
                let k = (j * pitch + i) as u32;
                let s = pitch as u32;
                idx.extend_from_slice(&[k, k + 1, k + s + 1, k, k + s + 1, k + s]);
            }
        }
        Mesh {
            n: vec![[0., 0., 1.]; p.len()],
            p,
            idx,
            side,
        }
    }
    fn hit(&self) -> [u32; 3] {
        let k = (self.side / 2 * (self.side + 1) + self.side / 2) as u32;
        [k, k + 1, k + self.side as u32 + 2]
    }
    fn grab(&self, b: F) -> SurfaceGrab {
        SurfaceGrab::bind(&self.p, &self.idx, self.hit(), b, 0.055).unwrap()
    }
    fn with(&self, g: &mut SurfaceGrab) -> (Vec<F>, Vec<F>, GrabMetrics) {
        let mut p = self.p.clone();
        let mut n = self.n.clone();
        let m = g.deform(&mut p, &mut n).unwrap();
        (p, n, m)
    }
}
fn dist(a: F, b: F) -> f32 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f32>()
        .sqrt()
}
fn close(a: f32, b: f32, eps: f32) {
    assert!((a - b).abs() <= eps, "expected {a} ~ {b}, tolerance {eps}")
}
fn advance(g: &mut SurfaceGrab, p: &[F], hz: usize, count: usize, q: Option<F>) {
    for _ in 0..count {
        g.advance(1. / hz as f64, q, p).unwrap();
    }
}
#[test]
fn surface_grab_tracks_barycentric_anchor_local_support_and_releases_without_drift() {
    let m = Mesh::grid(40, 0.005);
    let mut g = m.grab([0.25, 0.45, 0.30]);
    let base = g.anchor(&m.p).unwrap();
    let (p0, n0, metrics0) = m.with(&mut g);
    assert_eq!((p0, n0), (m.p.clone(), m.n.clone()));
    assert!(metrics0.settled);
    let weights: Vec<_> = g.site_weights().collect();
    assert_eq!(weights.len(), metrics0.affected_vertices);
    assert!(weights
        .iter()
        .all(|&(i, w)| i < m.p.len() && w.is_finite() && w > 0.));
    advance(&mut g, &m.p, 60, 45, Some([0.004, 0.003, 0.012]));
    let (p, n, metrics) = m.with(&mut g);
    let deformed = g.anchor(&p).unwrap();
    close(dist(deformed, base), metrics.displacement_m, 1e-7);
    assert!((0.0125..0.0131).contains(&metrics.displacement_m));
    assert!(!metrics.clamped && !metrics.settled);
    assert!(metrics.reaction_n > 3.5 && metrics.reaction_n < 4.2);
    assert!(
        metrics.peak_edge_strain > 0.01 && metrics.peak_edge_strain <= metrics.strain_bound + 1e-6
    );
    let center = m.hit()[0] as usize;
    let nearby = center + 6;
    assert!(dist(p[nearby], m.p[nearby]) < dist(p[center], m.p[center]) * 0.7);
    assert_ne!(n[nearby], m.n[nearby]);
    for &x in &n {
        close(dist(x, [0.; 3]), 1., 1e-5)
    }
    for (i, &v) in p.iter().enumerate() {
        if dist(m.p[i], base) >= 0.055 {
            assert_eq!(v, m.p[i]);
            assert_eq!(n[i], m.n[i]);
        }
    }
    assert_eq!(g.displacements().count(), metrics.affected_vertices);
    for (i, d) in g.displacements() {
        close(d, dist(p[i], m.p[i]), 1e-7)
    }
    advance(&mut g, &m.p, 60, 3, None);
    let (_, _, recover) = m.with(&mut g);
    assert!(recover.displacement_m < metrics.displacement_m && recover.displacement_m > 0.0);
    advance(&mut g, &m.p, 60, 150, None);
    let (p2, n2, rest) = m.with(&mut g);
    assert!(rest.settled);
    assert_eq!(rest.displacement_m, 0.);
    assert_eq!((p2, n2), (m.p.clone(), m.n.clone()));
    assert!(g.displacements().all(|(_, d)| d == 0.));
    assert_eq!(g.site_weights().collect::<Vec<_>>(), weights);
}
#[test]
fn masked_grab_never_changes_protected_positions_or_normals_even_inside_radius() {
    let m = Mesh::grid(40, 0.005);
    let mask: Vec<_> =
        m.p.iter()
            .map(|p| ((0.022 - p[0]) / 0.014).clamp(0., 1.))
            .collect();
    let mut g =
        SurfaceGrab::bind_masked(&m.p, &m.idx, m.hit(), [0.3, 0.3, 0.4], 0.040, &mask).unwrap();
    assert!(g.max_site_weight() >= 0.9);
    advance(&mut g, &m.p, 60, 45, Some([0.004, 0.001, 0.002]));
    let (p, n, metrics) = m.with(&mut g);
    assert!(metrics.displacement_m > 0.001);
    let mut protected_near = 0usize;
    for (i, &w) in mask.iter().enumerate() {
        if w == 0. {
            assert_eq!(p[i], m.p[i]);
            assert_eq!(n[i], m.n[i]);
            if dist(m.p[i], m.p[m.hit()[0] as usize]) < 0.040 {
                protected_near += 1;
            }
        }
    }
    assert!(protected_near > 0);
    assert!(g.site_weights().all(|(i, _)| mask[i] > 0.));
    advance(&mut g, &m.p, 60, 150, None);
    let (p, n, released) = m.with(&mut g);
    assert!(released.settled);
    assert_eq!(p, m.p);
    assert_eq!(n, m.n);
    let blocked = vec![0.; mask.len()];
    assert!(
        SurfaceGrab::bind_masked(&m.p, &m.idx, m.hit(), [0.3, 0.3, 0.4], 0.04, &blocked).is_err()
    );
    assert!(
        SurfaceGrab::bind_masked(&m.p, &m.idx, m.hit(), [0.3, 0.3, 0.4], 0.04, &mask[..9]).is_err()
    );
}
#[test]
fn surface_grab_fixed_tick_is_render_rate_independent_with_pauses() {
    let m = Mesh::grid(40, 0.005);
    let run = |hz: usize| {
        let mut g = m.grab([1., 0., 0.]);
        advance(&mut g, &m.p, hz, hz / 2, Some([0.01, 0.005, 0.002]));
        let (held, _, _) = m.with(&mut g);
        g.advance(0., None, &m.p).unwrap();
        let (paused, _, _) = m.with(&mut g);
        assert_eq!(held, paused);
        advance(&mut g, &m.p, hz, hz / 6, None);
        let (p, _, t) = m.with(&mut g);
        (p, t)
    };
    let (base, t0) = run(30);
    for hz in [60, 120, 144] {
        let (p, t) = run(hz);
        assert_eq!(base, p);
        close(t.speed_m_s, t0.speed_m_s, 1e-7);
    }
}
#[test]
fn surface_grab_extreme_pull_never_inverts_or_overstretches_patch_edges() {
    let m = Mesh::grid(40, 0.005);
    for q in [
        [f32::MAX, -f32::MAX, f32::MAX],
        [-1e29, 0., 0.],
        [0., 0., -1e30],
        [0., 0., 1e30],
    ] {
        let mut g = m.grab([1., 0., 0.]);
        advance(&mut g, &m.p, 30, 30, Some(q));
        let (p, n, k) = m.with(&mut g);
        assert!(
            k.clamped
                && k.displacement_m <= 0.0301
                && k.reaction_n.is_finite()
                && k.reaction_n < 10.
                && k.speed_m_s.is_finite()
        );
        if q[2] < 0. {
            assert!(k.displacement_m <= 0.01001)
        }
        if q[2] > 0. && q[0] == 0. {
            assert!(k.displacement_m <= 0.02401)
        }
        let mut max: f32 = 0.;
        for tr in m.idx.chunks_exact(3) {
            let i = [tr[0] as usize, tr[1] as usize, tr[2] as usize];
            let [a, b, c] = i.map(|j| p[j]);
            let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
            assert!(area >= 0.005 * 0.005 * 0.199, "folded face");
            for (k, l) in [(i[0], i[1]), (i[1], i[2]), (i[2], i[0])] {
                max = max.max((dist(p[k], p[l]) / dist(m.p[k], m.p[l]) - 1.).abs())
            }
        }
        close(max, k.peak_edge_strain, 1e-5);
        assert!(k.peak_edge_strain <= k.strain_bound + 1e-6 && k.strain_bound <= 0.60001);
        assert!(n.iter().flatten().all(|v| v.is_finite()));
    }
}
#[test]
fn surface_grab_uv_seams_stay_together_nearby_disconnected_sheets_do_not_move() {
    let mut m = Mesh::grid(20, 0.0075);
    let base_count = m.p.len();
    let c = m.side / 2;
    let pitch = m.side + 1;
    let mut dup = Vec::new();
    for j in 0..=m.side {
        let old = j * pitch + c;
        let new = m.p.len() as u32;
        dup.push((old, new));
        m.p.push(m.p[old]);
        m.n.push(m.n[old]);
    }
    for j in 0..m.side {
        for i in c..m.side {
            for k in &mut m.idx[(j * m.side + i) * 6..(j * m.side + i) * 6 + 6] {
                let old = *k as usize;
                if old % pitch == c {
                    *k = dup[old / pitch].1
                }
            }
        }
    }
    let second = m.p.len();
    let skin_count = m.idx.len();
    for i in 0..second {
        let p = m.p[i];
        m.p.push([p[0], p[1], p[2] + 0.0007]);
        m.n.push(m.n[i])
    }
    for k in 0..skin_count {
        m.idx.push(m.idx[k] + second as u32)
    }
    let click = (c * m.side + c - 1) * 6;
    let tri = m.idx[click..click + 3].try_into().unwrap();
    let mut g = SurfaceGrab::bind(&m.p, &m.idx, tri, [0.25, 0.40, 0.35], 0.055).unwrap();
    advance(&mut g, &m.p, 60, 20, Some([0., 0., 0.012]));
    let (p, n, _) = m.with(&mut g);
    assert!(p[dup[c].0][2] > 0.007);
    for (old, new) in dup {
        assert_eq!(p[old], p[new as usize]);
        assert_eq!(n[old], n[new as usize]);
        assert!(new as usize >= base_count);
    }
    assert_eq!(&p[second..], &m.p[second..]);
    assert_eq!(&n[second..], &m.n[second..]);
}
#[test]
fn surface_grab_material_motion_transports_with_animation() {
    let m = Mesh::grid(30, 0.007);
    let mut g = m.grab([0.4, 0.3, 0.3]);
    advance(&mut g, &m.p, 60, 15, Some([0.006, 0.005, 0.012]));
    let (base, n0, _) = m.with(&mut g);
    let rot = |x: F| [x[2], x[0], x[1]];
    let pose = |x: F| {
        let r = rot(x);
        [r[0] + 1.0, r[1] - 0.7, r[2] + 0.4]
    };
    let mut transformed = m.clone();
    transformed.p = m.p.iter().copied().map(pose).collect();
    transformed.n = m.n.iter().copied().map(rot).collect();
    g.advance(0., None, &transformed.p).unwrap();
    let (p, n, _) = transformed.with(&mut g);
    for k in 0..p.len() {
        assert!(dist(p[k], pose(base[k])) < 0.000002);
        assert!(dist(n[k], rot(n0[k])) < 0.00005);
    }
}
#[test]
fn surface_grab_resolution_is_metric_not_vertex_count() {
    let mut results = Vec::new();
    for (s, h) in [(20, 0.010), (40, 0.005), (80, 0.0025)] {
        let m = Mesh::grid(s, h);
        let mut g = m.grab([1., 0., 0.]);
        advance(&mut g, &m.p, 60, 18, Some([0.001, 0.005, 0.008]));
        let (p, _, k) = m.with(&mut g);
        let center = m.hit()[0] as usize;
        let shoulder = center + (0.020 / h).round() as usize;
        results.push((
            k.displacement_m,
            dist(m.p[shoulder], p[shoulder]),
            k.affected_vertices,
        ))
    }
    assert!(results[2].2 > 11 * results[0].2);
    for (a, b, _) in &results {
        close(*a, results[0].0, 1e-7);
        close(*b, results[0].1, 1e-7)
    }
}
#[test]
fn surface_grab_errors_are_explicit_and_never_partially_write() {
    let m = Mesh::grid(20, 0.010);
    let tri = m.hit();
    assert!(SurfaceGrab::bind(
        &m.p,
        &m.idx,
        [tri[0], tri[0] + 2, tri[2]],
        [1., 0., 0.],
        0.045
    )
    .is_err());
    assert!(SurfaceGrab::bind(&m.p, &m.idx, tri, [f32::NAN, 0., 1.], 0.045).is_err());
    assert!(SurfaceGrab::bind(&m.p, &m.idx, tri, [1., 0., 0.], f32::INFINITY).is_err());
    let mut g = m.grab([1., 0., 0.]);
    advance(&mut g, &m.p, 30, 8, Some([0.005, 0., 0.006]));
    let (_, _, snapshot) = m.with(&mut g);
    assert!(g.advance(0.251, None, &m.p).is_err());
    assert!(g.advance(0.01, Some([f32::NAN, 0., 0.]), &m.p).is_err());
    let mut p = m.p.clone();
    let mut n = m.n.clone();
    n[tri[0] as usize][0] = f32::NAN;
    assert!(g.deform(&mut p, &mut n).is_err());
    assert_eq!(p, m.p);
    assert_eq!(g.metrics(), snapshot);
    assert!(g.anchor(&m.p[..21]).is_none());
    let mut too_short = m.n[..20].to_vec();
    assert!(g.deform(&mut p, &mut too_short).is_err());
    assert_eq!(p, m.p);
}
#[test]
#[ignore = "release-only synthetic timing; run with --ignored --nocapture"]
fn surface_grab_timing_full_packet_sparse_local_patch() {
    // 128,881 vertices; 256,320 faces; sample density of a fine avatar patch, not a GPU draw.
    let m = Mesh::grid(358, 0.0035);
    let t = Instant::now();
    let mut g = m.grab([1., 0., 0.]);
    let bind = t.elapsed();
    let mut times = Vec::new();
    let mut p = m.p.clone();
    let mut n = m.n.clone();
    let mut metrics = GrabMetrics::default();
    for j in 0..160 {
        p.copy_from_slice(&m.p);
        n.copy_from_slice(&m.n);
        let t = Instant::now();
        g.advance(1. / 60., Some([0.004, 0.003, 0.01]), &p).unwrap();
        metrics = g.deform(&mut p, &mut n).unwrap();
        std::hint::black_box(&p);
        if j >= 20 {
            times.push(t.elapsed().as_secs_f64() * 1000.)
        }
    }
    times.sort_by(f64::total_cmp);
    println!("surface grab: packet {} verts, {} faces; active {} verts; bind {:.3}ms; solve/deform median {:.4}ms, p95 {:.4}ms ({} warmed frames; excludes restaging + rendering)",m.p.len(),m.idx.len()/3,metrics.affected_vertices,bind.as_secs_f64()*1000.,times[times.len()/2],times[(times.len()-1)*95/100],times.len());
    assert!(metrics.peak_edge_strain > 0. && metrics.strain_bound <= 0.60001)
}

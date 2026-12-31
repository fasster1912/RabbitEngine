//! A deterministic asset-free example of masked local surface motion.
use rabbit_body::surface_grab::SurfaceGrab;

fn main() -> Result<(), &'static str> {
    // Flat indexed sheet, 5 mm spacing and a soft permission boundary.
    let side = 40usize;
    let pitch = side + 1;
    let mut positions = Vec::new();
    let mut indices = Vec::new();
    for y in 0..=side {
        for x in 0..=side {
            positions.push([(x as f32 - 20.) * 0.005, (y as f32 - 20.) * 0.005, 0.]);
        }
    }
    for y in 0..side {
        for x in 0..side {
            let k = (y * pitch + x) as u32;
            let s = pitch as u32;
            indices.extend_from_slice(&[k, k + 1, k + s + 1, k, k + s + 1, k + s]);
        }
    }
    let normals = vec![[0., 0., 1.]; positions.len()];
    let mask: Vec<_> = positions
        .iter()
        .map(|p| ((0.022 - p[0]) / 0.014).clamp(0., 1.))
        .collect();
    let k = (20 * pitch + 20) as u32;
    let mut grab = SurfaceGrab::bind_masked(
        &positions,
        &indices,
        [k, k + 1, k + pitch as u32 + 1],
        [0.3, 0.3, 0.4],
        0.040,
        &mask,
    )?;
    for _ in 0..45 {
        grab.advance(1. / 60., Some([0.004, 0.001, 0.002]), &positions)?;
    }
    let (mut posed, mut shading) = (positions.clone(), normals.clone());
    let metrics = grab.deform(&mut posed, &mut shading)?;
    let protected_exact = mask
        .iter()
        .enumerate()
        .all(|(i, &weight)| weight != 0. || (positions[i] == posed[i] && normals[i] == shading[i]));
    let moved = posed.iter().zip(&positions).filter(|(a, b)| a != b).count();
    println!("hold: moved={moved}, anchor_mm={:.3}, peak_edge_strain={:.4}, protected_exact={protected_exact}", metrics.displacement_m * 1000., metrics.peak_edge_strain);
    assert!(moved > 0 && protected_exact);
    for _ in 0..150 {
        grab.advance(1. / 60., None, &positions)?;
    }
    posed.clone_from(&positions);
    shading.clone_from(&normals);
    let released = grab.deform(&mut posed, &mut shading)?;
    let reset_exact = posed == positions && shading == normals;
    println!(
        "release: settled={}, reset_exact={reset_exact}",
        released.settled
    );
    assert!(released.settled && reset_exact);
    Ok(())
}

use lab::Params;
use rabbit_lab::{full, lab, mcp, view};
use rabbit_render::RenderResult;
use serde_json::{json, Value};
use std::path::PathBuf;

const HELP:&str="Usage: rabbit-lab <command> [options]\nRabbitEngine arm lab: bench | compare | view | mcp\n  bench: --frames 1..600 (default 120)\n  compare: --out DIR (default artifacts/arm); identical pose, 0 kg vs --load-kg\n  view: interactive window, optional --frames N [--hidden] for bounded smoke\n  shared: --width N --height N --detail close|far --angle-deg N --load-kg N --pressure-pa N [--no-sss]\n  mcp: local stdio JSON-RPC; no options; stdout reserved for MCP\n  full-bench | full-capture | full-view | full-mcp: CC0 neutral full-body stand/walk/jump/squat\n  anatomy-capture | anatomy-compare | anatomy-bench | anatomy-mcp: technical CC0 envelope, material grid/transfer diagnostic\n  local_asset-full-capture | local_asset-full-bench | local_asset-full-mcp: local clothed source asset\n  local_sample-full-capture | local_sample-full-bench | local_sample-full-mcp: pinned local clothed character; --pose squat requires prepared 52-joint source sidecar\n  local_asset-neutral-capture | local_asset-neutral-bench: fitted neutral proxy (safe source head/hands)\n  model-profiles [--include-local]: validated canonical model/solver profiles\n  Surface water: local_asset-full-capture / bench --wetness 0..1 --wet-time SEC [--wet-half-life SEC] [--wet-absorbency 0..1] [--film-roughness 0.04..0.6] [--head|--garment] [--wet-spot x,y,z,r] [--channel wet-field]\n  mounted-contact-check [--out DIR]: full visible model contact verification\n  probe-compare | probe-capture | probe-bench | probe-mcp: local two-pad tissue contact\n  band-compare | band-capture | band-bench | band-mcp: local elastic cuff contact preset (see docs/elastic-band.md)\n  material-shadow-check [--out DIR]: actual GPU occlusion and alpha-mask probe\n  local_asset-full-hair-check [--detail close|far] [--out DIR]: actual groom toggle and rigid-head motion verification\n  local_asset-full-hair-motion-check [--detail close|far] [--out DIR]: fixed-head guide pulse/recovery and actual GPU images\n  local_asset-full-capture / local_asset-full-bench: optional --hair (rigid) or --hair-dynamics (120Hz guides); --channel hair-tangent diagnostic\n  Optional limb pose correction: --pose-correctives (full/anatomy/local capture/bench)\n  Optional regional skin microdetail: --regional-skin-detail (validated local clothed LocalAsset/LocalSample capture/bench)\n  Optional local optics: --skin-scattering-profile (generic Body, existing SSS master) --directional-fabric-strength 0..1 (artistic UV direction)\n  local_asset-full-retarget-check | local_asset-neutral-retarget-check: same-snapshot CPU reference/cached skinning parity and timing\n  material-capture / full-bench / full-capture / local_asset-full-bench / local_asset-full-capture: --no-shadows for key-shadow off\n";
fn run() -> RenderResult<()> {
    let mut args = std::env::args().skip(1);
    let mode = args.next().unwrap_or_else(|| "help".into());
    if matches!(mode.as_str(), "help" | "-h" | "--help") {
        print!("{HELP}");
        return Ok(());
    }
    if mode == "mounted-contact-check" {
        return rabbit_lab::model_contact::cli(&mode, args);
    }
    if mode.starts_with("probe-") {
        return rabbit_lab::probe_protocol::cli(&mode, args);
    }
    if mode.starts_with("band-") {
        return rabbit_lab::band_protocol::cli(&mode, args);
    }
    if mode == "model-profiles" {
        return rabbit_lab::model_binding::cli(args);
    }
    if mode.starts_with("anatomy-") {
        return rabbit_lab::anatomy::cli(&mode, args);
    }
    if mode.starts_with("material-") {
        return rabbit_lab::material_lab::cli(&mode, args);
    }
    if mode.starts_with("local_asset-neutral-") {
        return rabbit_lab::local_asset_full::cli(&mode, args);
    }
    if mode.starts_with("local_asset-full-") || mode.starts_with("local_sample-full-") {
        return rabbit_lab::local_asset_full::cli(&mode, args);
    }
    if mode.starts_with("local_asset-") {
        return rabbit_lab::local_asset::cli(&mode, args);
    }
    if mode.starts_with("full-") {
        return full::cli(&mode, args);
    }
    if mode == "mcp" {
        if args.next().is_some() {
            return Err("mcp takes no flags".into());
        }
        return mcp::serve(std::io::stdin().lock(), std::io::stdout().lock());
    }
    if !matches!(mode.as_str(), "bench" | "compare" | "view") {
        return Err(format!("unknown mode: {mode}; try rabbit-lab --help").into());
    }
    let mut map = serde_json::Map::new();
    let mut frames = None;
    let mut hidden = false;
    let mut out = PathBuf::from("artifacts/arm");
    while let Some(k) = args.next() {
        if k == "--no-sss" {
            map.insert("skin_diffusion".to_string(), json!(false));
            continue;
        }
        if k == "--hidden" && mode == "view" {
            hidden = true;
            continue;
        }
        let mut value = || args.next().ok_or_else(|| format!("{k} requires a value"));
        match k.as_str() {
            "--width" | "--height" => {
                map.insert(k[2..].to_string(), json!(value()?.parse::<u32>()?));
            }
            "--detail" => {
                map.insert("detail".into(), json!(value()?));
            }
            "--angle-deg" | "--load-kg" | "--pressure-pa" => {
                let n = value()?.parse::<f64>()?;
                if !n.is_finite() {
                    return Err("expected finite number".into());
                }
                map.insert(k[2..].replace('-', "_"), json!(n));
            }
            "--frames" if mode != "compare" => {
                let n = value()?.parse::<u32>()?;
                if !(1..=600).contains(&n) {
                    return Err("frames: integer 1..600".into());
                }
                frames = Some(n);
            }
            "--out" if mode == "compare" => out = PathBuf::from(value()?),
            _ => {
                return Err(
                    format!("unexpected argument {k} for {mode}; try rabbit-lab --help").into(),
                )
            }
        }
    }
    let p = Params::default().updated(&Value::Object(map))?;
    let report = match mode.as_str() {
        "bench" => lab::benchmark(p, frames.unwrap_or(120))?,
        "view" => view::run(p, frames, hidden)?,
        "compare" => lab::compare(p, &out)?,
        _ => unreachable!(),
    };
    println!("{}", serde_json::to_string_pretty(&report)?);
    Ok(())
}
fn main() {
    if let Err(e) = run() {
        eprintln!("rabbit-lab: {e}");
        std::process::exit(1)
    }
}

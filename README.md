# ![RabbitEngine](docs/media/rabbitengine-banner.png)

**Experimental real-time character engine in Rust + wgpu.**

I started RabbitEngine because I wanted to create my own character, inspired by Sakura Rabbit's work. I wanted realistic skin, hair, lighting and body physics that would run in real time. That idea grew into a small Rust engine with separate rendering and simulation modules.

[![CI](https://github.com/fasster1912/RabbitEngine/actions/workflows/ci.yml/badge.svg)](https://github.com/fasster1912/RabbitEngine/actions/workflows/ci.yml) · [MIT License](LICENSE) · [Issues](https://github.com/fasster1912/RabbitEngine/issues) · [Contributing](CONTRIBUTING.md) · [Roadmap](ROADMAP.md)

**Pre-alpha.** The current build is a research prototype, not a production game engine. The public demo uses a neutral CC0 character and synthetic fixtures. A general character importer and model-independent garment and groom integration are still work in progress.

<p align="center">
  <img src="docs/media/character-showcase.png" width="60%" alt="RabbitEngine studio portrait of a separately licensed character" />
  <img src="docs/media/character-scene.png" width="32%" alt="The same dressed character standing on the engine floor" />
</p>

*Actual RabbitEngine look-development captures, using a separately licensed character made in Humanoit. The model and its source maps are not bundled; the public build below uses the CC0 fixture.*

## Get started

Windows x64, Rust/MSVC (tested with Rust 1.97.1), and a compatible GPU/driver. From the repository root:

```powershell
cargo build --locked --release -p rabbit-editor -p rabbit-lab
.\target\release\rabbit-editor.exe --asset cc0 --retarget
```

The character and test fixtures are included; no proprietary model is required. Explore the headless tools with `cargo run --locked --release -p rabbit-lab -- --help`, or run `cargo test --workspace --locked --release` to verify the build.

To try the new generic surface-grab solver without any character asset or GPU, run `cargo run --locked --release -p rabbit-body --example surface_grab`. See [the solver contract](crates/rabbit-body/docs/surface-grab.md). This example is independent of the public editor; character-specific bindings are not included.

## What's here

- [`rabbit-render`](crates/rabbit-render): physically based wgpu renderer, calibrated HDR lighting, material and visibility diagnostics.
- [`rabbit-body`](crates/rabbit-body): fixed-step, reduced-order body mechanics, motion and contact experiments.
- [`rabbit-cloth`](crates/rabbit-cloth): independent XPBD fabric solver with stretch, shear, bend, seams and contact constraints.
- [`rabbit-editor`](crates/rabbit-editor): native egui editor, camera, inspector and simulation controls.
- [`rabbit-lab`](crates/rabbit-lab): headless captures, benchmarks, CLI and local stdio MCP/JSON-RPC.
- [`rabbit-contracts`](crates/rabbit-contracts): shared validated surface topology and frame contracts.



## Character experiments

Actual synchronized GPU captures on the separately licensed character shown above. The public CC0 fixture remains available for running the included examples.

**Body mechanics and muscle activation**

![Walking character with simulated muscle actuator activation, force and tissue transfer](docs/media/body-dynamics.gif)

*Walking, with reduced-order muscle actuator activation and modeled force, driving limb tissue dynamics. The color map measures the visible mesh transfer in millimetres, not anatomical muscle fibers or EMG.*

**Soft-body motion**

![Character jumping and landing with synchronized tissue transfer visualization](docs/media/softbody-demo.gif)

*Jump and landing: actual tissue transfer, motion and modeled support/contact. Experimental mechanics; not clinical validation.*

**Surface water**

![Procedural surface water showing sleeve and hand lit views and wetness field](docs/media/wetness-demo.gif)

*Animated wetness supply on the sleeve and hand: material darkening, surface beads and the underlying GPU field. It is a procedural surface shader, not a fluid simulation or physical cloth-to-skin transfer.*

## Contribute

I'm developing RabbitEngine on my own, and I would love some help. **Any part of the engine is open to improvement.** You don't need an assigned issue or to stick to the roadmap. Fix something that bothers you, try a better algorithm, add a regression test, improve rendering quality, or help make the editor easier to use. Larger redesigns are welcome as proposals.

Start with the [open issues](https://github.com/fasster1912/RabbitEngine/issues), [open a new issue](https://github.com/fasster1912/RabbitEngine/issues/new/choose), or send a [pull request](https://github.com/fasster1912/RabbitEngine/pulls). See the [contribution guide](CONTRIBUTING.md) for tests, performance evidence and asset licensing. Both first-time and experienced contributors are welcome.

<details>
<summary>Public CC0 examples and more experiments</summary>

![RabbitEngine editor showing a neutral character and a synchronized diagnostic viewport](docs/media/engine-ui.png)

*The native editor, running the public neutral character.*

![Public neutral character walking, rendered by RabbitEngine](docs/media/character-motion.gif)

*Headless GPU capture of the neutral character's motion.*

![Calibrated material pipeline with roughness and normal diagnostics](docs/media/material-pipeline.png)

*Actual material-validation renders from the GPU pipeline.*

![Synthetic elbow solver experiment](docs/media/solver-demo.gif)

*Independently solved static elbow poses, comparing 0 kg and 3 kg loads. The animation illustrates an angle sweep, not transient medical simulation.*

[Studio portrait and render channels](docs/media/studio-portrait.png) · [Gait diagnostics](docs/media/simulation-diagnostics.png) · [Silent MP4 showcase](docs/media/showcase.mp4) · [Capture provenance](docs/media/PROVENANCE.md)

</details>

## Technical notes

[Latest engine update](docs/engine-update.md) · [Rendering](docs/rendering.md) · [Cloth](docs/cloth.md) · [Anatomical diagnostics](docs/anatomical-diagnostics.md) · [Elastic-band experiments](docs/elastic-band.md) · [Surface water](docs/surface-water.md) · [Roadmap](ROADMAP.md) · [Change log](CHANGELOG.md)

## License

Original source and documentation are [MIT](LICENSE). The included CC0 graphics, CC BY 4.0 aggregate gait data and third-party material have separate licenses and attributions. See [Third-party notices](THIRD_PARTY_NOTICES.md) and [media provenance](docs/media/PROVENANCE.md). Private and proprietary character assets are not included.

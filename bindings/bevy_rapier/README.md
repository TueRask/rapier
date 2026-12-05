<p align="center">
  <img src="https://www.rapier.rs/img/rapier_logo_color_textpath_dark.svg" alt="crates.io">
</p>
<p align="center">
    <a href="https://discord.gg/vt9DJSW">
        <img src="https://img.shields.io/discord/507548572338880513.svg?logo=discord&colorB=7289DA">
    </a>
    <a href="https://github.com/dimforge/rapier/actions/workflows/bevy-rapier.yml">
        <img src="https://github.com/dimforge/rapier/actions/workflows/bevy-rapier.yml/badge.svg" alt="Build status">
    </a>
    <a href="https://crates.io/crates/bevy_rapier2d">
         <img src="https://img.shields.io/crates/v/bevy_rapier2d.svg?style=flat-square" alt="crates.io">
    </a>
    <a href="https://crates.io/crates/bevy_rapier3d">
         <img src="https://img.shields.io/crates/v/bevy_rapier3d.svg?style=flat-square" alt="crates.io">
    </a>
    <a href="https://opensource.org/licenses/Apache-2.0">
        <img src="https://img.shields.io/badge/License-Apache%202.0-blue.svg">
    </a>
</p>
<p align = "center">
    <strong>
        <a href="https://rapier.rs">Website</a> | <a href="https://rapier.rs/docs/">Documentation</a>
</p>

-----

<p align = "center">
<b>2D and 3D physics engines</b>
<i>for the Bevy game engine.</i>
</p>

-----

## Double precision on Bevy 0.20

This fork adds `bevy_rapier2d_f64` and `bevy_rapier3d_f64` to the upstream 0.37 binding. The packages use the matching in-tree Rapier 0.36.1 engine. Use `PhysicsTransform` for the authoritative body pose. The optional `PhysicsTransformRenderBridgePlugin` subtracts `RenderOrigin` in double precision before writing the display transform.

The binding port starts from [Dimforge's 0.37 release](https://github.com/dimforge/rapier/commit/475caa3ff4646fd9a796b67d14116256f4962bc7) and carries the [f64 revival changes](https://github.com/svaterlaus/bevy_rapier/commit/57a91c302c55caf44326f6cf018183225f2b3caa). The native engine carries HYPOBARIC's moving-target CCD and fixed-terrain contact recycling. The native regression tests live under `crates/rapier3d-f64/tests`. The binding's `precision_contexts` test exercises a moving deck and passenger through transfers between independent physics worlds.

Bevy 0.20.1 allocates the mesh preprocessing output buffer using the shader stride, so HYPOBARIC's Bevy 0.19 vector-alignment workaround can be dropped. Applications serializing `BVec4A` still need the fourth-lane fix for glam 0.33.12. HYPOBARIC's local companion commit `754b1f1e` backports the fix and tests all four lanes. Apply the glam override in the consuming workspace's `[patch.crates-io]` table. [Upstream fix](https://github.com/bitshifter/glam-rs/pull/901)

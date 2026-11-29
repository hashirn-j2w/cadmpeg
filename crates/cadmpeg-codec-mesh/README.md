# cadmpeg-codec-mesh

`cadmpeg-codec-mesh` writes a `CadIr` document as triangle meshes: glTF 2.0
(a GLB container or a JSON document with an embedded buffer), Wavefront OBJ,
and binary or ASCII STL. The formats are written only.

`cadmpeg-tessellate` meshes the faces of each body. The scene options of the
write set the chord (millimetres) and angle (radians) limits. Stored meshes
are written by role, and occurrences place the meshes: a glTF node tree, or
world coordinates in OBJ and STL. Each left-out record is reported as a loss.
[`docs/format-support.md`](https://github.com/cadmpeg/cadmpeg/blob/main/docs/format-support.md#mesh-exports-gltf-20-wavefront-obj-and-stl)
gives the write profile.

## Install

```sh
cargo add cadmpeg-codec-mesh cadmpeg-ir
```

## Encode

```rust,no_run
use cadmpeg_codec_mesh::GltfCodec;
use cadmpeg_ir::codec::write::{EncodeInput, Encoder};

fn write(ir: &cadmpeg_ir::CadIr) -> Result<Vec<u8>, Box<dyn std::error::Error>> {
    let plan = GltfCodec.plan(EncodeInput::new(ir, None))?;
    let mut bytes = Vec::new();
    let report = plan.write_to(&mut bytes)?;
    for loss in &report.losses {
        eprintln!("{}: {}", loss.code, loss.message);
    }
    Ok(bytes)
}
```

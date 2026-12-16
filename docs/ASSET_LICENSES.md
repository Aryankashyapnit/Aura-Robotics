# Asset Licenses & Provenance

All 3D assets and runtime decoders used by AURA Robotics are self-contained and openly licensed. No proprietary third-party robot geometries or unlicensed textures are used.

## AURA MK-01 Humanoid Model
- **File:** `public/models/aura-mk01.glb`
- **Manifest:** `public/models/asset-manifest.json`
- **Generator Script:** `scripts/generate_aura_mk01.py` (executed headlessly in Blender 5.3.1)
- **Author:** AURA Robotics Platform (Original Procedural CAD Asset)
- **License:** MIT (Original Project Asset)
- **Scale:** `1 unit = 1 meter` (Y-up glTF 2.0, target height `1.75 m`, nominal conceptual mass `65.0 kg`)
- **Compression:** Draco Mesh Compression (level 6)

## Draco Decoders
- **Path:** `public/draco/` (`draco_decoder.js`, `draco_decoder.wasm`, `draco_wasm_wrapper.js`)
- **Origin:** Bundled from `three/examples/jsm/libs/draco/gltf/`
- **License:** Apache License 2.0 (Google Draco)

## Lighting & Environments
- Studio HDRI reflections are generated procedurally via `@react-three/drei` `<Environment>` + `<Lightformer>` meshes at runtime—zero external `.hdr` downloads required.

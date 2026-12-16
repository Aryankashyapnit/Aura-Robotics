# Asset Licenses & Provenance

All 3D assets, procedural PBR maps, and runtime decoders used by AURA Robotics are self-contained and openly licensed. No proprietary third-party robot geometries or unlicensed textures are used.

## AURA MK-02 Humanoid Model (Primary)
- **File:** `public/models/aura-mk02.glb` (`~933 KB`)
- **Manifest:** `public/models/asset-manifest.json`
- **Generator Script:** `scripts/generate_aura_mk02.py` (executed headlessly in Blender 5.3.1)
- **Author:** AURA Robotics Platform (Original Procedural Sculpted CAD Asset)
- **License:** MIT (Original Project Asset)
- **Structure:** 35 single-axis kinematic joints (`j_*`), 73 named sub-assemblies (`part_*`) including curved composite panels, harmonic actuators, ball bearings, M6 fasteners, translucent visor glass, dual optical lenses, and braided harnesses, plus 15 separated simplified collision proxies (`col_link_*`).
- **Scale:** `1 unit = 1 meter` (Y-up glTF 2.0, target height `1.75 m`, nominal conceptual mass `65.0 kg`)
- **Compression:** Draco Mesh Compression (level 6)

## AURA MK-01 Humanoid Model (Archival Baseline)
- **File:** `public/models/aura-mk01.glb`
- **Generator Script:** `scripts/generate_aura_mk01.py`
- **License:** MIT (Original Project Asset)

## Draco Decoders
- **Path:** `public/draco/` (`draco_decoder.js`, `draco_decoder.wasm`, `draco_wasm_wrapper.js`)
- **Origin:** Bundled from `three/examples/jsm/libs/draco/gltf/`
- **License:** Apache License 2.0 (Google Draco)

## Lighting & Procedural PBR Textures
- Studio HDRI reflections are generated procedurally via `@react-three/drei` `<Environment>` + `<Lightformer>` meshes at runtime, paired with procedural roughness/normal maps generated via offscreen canvas in `src/robotics/model/pbrTextures.ts` — zero external downloads required.

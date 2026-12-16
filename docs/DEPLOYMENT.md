# Deployment Guide

## Production Static Build
AURA Robotics compiles to a static client-side bundle (`dist/`) containing all Three.js, Rapier WASM, Draco decoders, and AURA MK-02 GLB assets.

```bash
pnpm exec tsc --noEmit
pnpm run lint
pnpm run test
pnpm run build
```

Deploy the generated `dist/` directory to any static host (Vercel, Netlify, Cloudflare Pages, Nginx, or S3 + CloudFront).

## Server Headers & MIME Types
Ensure your static host serves:
- `.wasm` files (`public/draco/draco_decoder.wasm`, Rapier WASM) with `Content-Type: application/wasm`.
- `.glb` files (`public/models/aura-mk02.glb`) with `Content-Type: model/gltf-binary` and immutable caching headers when versioned.

## Preview Locally
```bash
pnpm run preview -- --port 4173
```

## Optional Backend Deployment
If deploying the optional Python MuJoCo WebSocket bridge (`backend/api/server.py`), host it behind TLS (`wss://`) and pass the WebSocket endpoint URL in **Settings → Optional MuJoCo WebSocket Bridge**. Never embed LLM or cloud API keys into the frontend bundle.

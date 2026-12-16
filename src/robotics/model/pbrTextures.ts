import * as THREE from 'three';

export interface ProceduralPbrSet {
  ceramicRoughness: THREE.CanvasTexture;
  ceramicBump: THREE.CanvasTexture;
  brushedMetalRoughness: THREE.CanvasTexture;
  brushedMetalBump: THREE.CanvasTexture;
  carbonTwillRoughness: THREE.CanvasTexture;
  carbonTwillBump: THREE.CanvasTexture;
  labFloorRoughness: THREE.CanvasTexture;
}

let cachedMaps: ProceduralPbrSet | null = null;

function createTextureCanvas(size: number): [HTMLCanvasElement, CanvasRenderingContext2D | null] {
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  return [canvas, canvas.getContext('2d')];
}

function finalizeRepeatTexture(canvas: HTMLCanvasElement, repeatX: number, repeatY: number): THREE.CanvasTexture {
  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(repeatX, repeatY);
  tex.needsUpdate = true;
  return tex;
}

function buildFallbackTexture(gray: number): THREE.DataTexture {
  const data = new Uint8Array([gray, gray, gray, 255]);
  const tex = new THREE.DataTexture(data, 1, 1, THREE.RGBAFormat);
  tex.needsUpdate = true;
  return tex;
}

/**
 * Generates deterministic micro-roughness & bump CanvasTextures once per runtime
 * so metallic/titanium CAD surfaces catch studio specular highlights without network fetches.
 */
export function getAuraProceduralPbrMaps(): ProceduralPbrSet | null {
  if (typeof document === 'undefined') return null;
  if (cachedMaps) return cachedMaps;

  // 1. Bead-blasted ceramic titanium shell micro-grain
  const [cCanvas, cCtx] = createTextureCanvas(128);
  if (!cCtx) return null;
  const cImg = cCtx.createImageData(128, 128);
  for (let i = 0; i < 128 * 128; i++) {
    const hash = Math.sin(i * 12.9898) * 43758.5453;
    const n = hash - Math.floor(hash);
    const v = Math.round(215 + n * 35);
    const o = i * 4;
    cImg.data[o] = v;
    cImg.data[o + 1] = v;
    cImg.data[o + 2] = v;
    cImg.data[o + 3] = 255;
  }
  cCtx.putImageData(cImg, 0, 0);

  // 2. Anisotropic CNC brushed aluminum grain
  const [mCanvas, mCtx] = createTextureCanvas(128);
  if (!mCtx) return null;
  mCtx.fillStyle = '#d4d4d4';
  mCtx.fillRect(0, 0, 128, 128);
  for (let y = 0; y < 128; y++) {
    const h = Math.sin(y * 78.233) * 43758.5453;
    const n = h - Math.floor(h);
    const tone = Math.round(175 + n * 68);
    mCtx.fillStyle = `rgb(${tone},${tone},${tone})`;
    mCtx.fillRect(0, y, 128, 1);
  }

  // 3. 2x2 Twill carbon-fiber elastomer grip
  const [twCanvas, twCtx] = createTextureCanvas(64);
  if (!twCtx) return null;
  const cell = 8;
  for (let y = 0; y < 64; y += cell) {
    for (let x = 0; x < 64; x += cell) {
      const diag = ((x + y) / cell) % 2 === 0;
      const tone = diag ? 225 : 155;
      twCtx.fillStyle = `rgb(${tone},${tone},${tone})`;
      twCtx.fillRect(x, y, cell, cell);
    }
  }

  // 4. Industrial epoxy/concrete tile roughness map
  const [flCanvas, flCtx] = createTextureCanvas(256);
  if (!flCtx) return null;
  flCtx.fillStyle = '#cfcfcf';
  flCtx.fillRect(0, 0, 256, 256);
  for (let i = 0; i < 650; i++) {
    const x = ((i * 73) % 256);
    const y = ((i * 139) % 256);
    const tone = i % 2 === 0 ? 185 : 230;
    flCtx.fillStyle = `rgba(${tone},${tone},${tone},0.22)`;
    flCtx.fillRect(x, y, 6, 6);
  }
  flCtx.strokeStyle = '#909090';
  flCtx.lineWidth = 2;
  flCtx.strokeRect(1, 1, 254, 254);

  const ceramicRoughness = finalizeRepeatTexture(cCanvas, 4, 4);
  const brushedMetalRoughness = finalizeRepeatTexture(mCanvas, 4, 4);
  const carbonTwillRoughness = finalizeRepeatTexture(twCanvas, 8, 8);
  const labFloorRoughness = finalizeRepeatTexture(flCanvas, 12, 12);

  cachedMaps = {
    ceramicRoughness,
    ceramicBump: ceramicRoughness,
    brushedMetalRoughness,
    brushedMetalBump: brushedMetalRoughness,
    carbonTwillRoughness,
    carbonTwillBump: carbonTwillRoughness,
    labFloorRoughness,
  };
  return cachedMaps;
}

export { buildFallbackTexture };

/**
 * Real pixel-based Image Computer Vision Detector operating strictly on rendered
 * head-camera RGBA pixel buffers (no 3D scene metadata or fabricated confidence scores).
 * Performs downsampled RGB chromatic region segmentation and 4-connected component clustering.
 */

export interface ImagePixelDetection {
  id: string;
  label: string;
  colorClass: 'red' | 'amber' | 'green';
  bbox2d: [number, number, number, number]; // normalized [x, y, w, h]
  pixelArea: number;
  centroidNorm: [number, number];
  source: 'image_pixel_cv';
}

function classifyPixel(r: number, g: number, b: number): 'red' | 'amber' | 'green' | null {
  if (r > 135 && r > g * 1.45 && r > b * 1.45) return 'red';
  if (g > 130 && g > r * 1.25 && g > b * 1.35) return 'green';
  if (r > 145 && g > 110 && b < 105 && r - b > 65 && g < r * 1.05) return 'amber';
  return null;
}

const CLASS_LABELS: Record<'red' | 'amber' | 'green', string> = {
  red: 'Red Target Blob',
  amber: 'Amber Block Blob',
  green: 'Green Sphere Blob',
};

/**
 * Segments connected chromatic targets directly from RGBA pixel data.
 */
export function detectObjectsFromRgbPixels(
  rgba: Uint8ClampedArray | Uint8Array,
  width: number,
  height: number,
  stride = 3,
): ImagePixelDetection[] {
  if (width <= 0 || height <= 0 || rgba.length < width * height * 4) return [];

  const gw = Math.max(1, Math.floor(width / stride));
  const gh = Math.max(1, Math.floor(height / stride));
  const grid = new Uint8Array(gw * gh); // 0=bg, 1=red, 2=amber, 3=green
  const codeMap = { red: 1, amber: 2, green: 3 } as const;
  const invCode = ['', 'red', 'amber', 'green'] as const;

  for (let gy = 0; gy < gh; gy++) {
    const py = gy * stride;
    for (let gx = 0; gx < gw; gx++) {
      const px = gx * stride;
      const off = (py * width + px) * 4;
      const cls = classifyPixel(rgba[off] ?? 0, rgba[off + 1] ?? 0, rgba[off + 2] ?? 0);
      if (cls) {
        grid[gy * gw + gx] = codeMap[cls];
      }
    }
  }

  const visited = new Uint8Array(gw * gh);
  const queue = new Int32Array(gw * gh);
  const detections: ImagePixelDetection[] = [];

  for (let idx = 0; idx < gw * gh; idx++) {
    const code = grid[idx]!;
    if (code === 0 || visited[idx]) continue;

    let head = 0;
    let tail = 0;
    queue[tail++] = idx;
    visited[idx] = 1;

    let minX = gw;
    let maxX = 0;
    let minY = gh;
    let maxY = 0;
    let sumX = 0;
    let sumY = 0;
    let count = 0;

    while (head < tail) {
      const cur = queue[head++]!;
      const cx = cur % gw;
      const cy = Math.floor(cur / gw);
      if (cx < minX) minX = cx;
      if (cx > maxX) maxX = cx;
      if (cy < minY) minY = cy;
      if (cy > maxY) maxY = cy;
      sumX += cx;
      sumY += cy;
      count += 1;

      const neighbors = [
        cx > 0 ? cur - 1 : -1,
        cx + 1 < gw ? cur + 1 : -1,
        cy > 0 ? cur - gw : -1,
        cy + 1 < gh ? cur + gw : -1,
      ];
      for (const n of neighbors) {
        if (n >= 0 && !visited[n] && grid[n] === code) {
          visited[n] = 1;
          queue[tail++] = n;
        }
      }
    }

    if (count < 4) continue; // filter single-pixel noise

    const colorClass = invCode[code] as 'red' | 'amber' | 'green';
    const x = minX / gw;
    const y = minY / gh;
    const w = Math.max(1 / gw, (maxX - minX + 1) / gw);
    const h = Math.max(1 / gh, (maxY - minY + 1) / gh);

    detections.push({
      id: `cv_${colorClass}_${detections.length}`,
      label: CLASS_LABELS[colorClass],
      colorClass,
      bbox2d: [x, y, Math.min(1 - x, w), Math.min(1 - y, h)],
      pixelArea: count * stride * stride,
      centroidNorm: [sumX / count / gw, sumY / count / gh],
      source: 'image_pixel_cv',
    });
  }

  return detections.sort((a, b) => b.pixelArea - a.pixelArea).slice(0, 8);
}

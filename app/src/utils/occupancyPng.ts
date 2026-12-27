import type { OccupancyGridMsg } from '../types/ros';

/**
 * Pure TypeScript RGBA PNG encoder (stored-block zlib + CRC32 + Adler32 + pure-TS base64).
 * Zero Node.js or external dependencies — safe for React Native Hermes, Expo Go, Web, and Node.
 */

const PNG_SIGNATURE = new Uint8Array([137, 80, 78, 71, 13, 10, 26, 10]);
const BASE64_CHARS = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/';
const MAX_STORED_BLOCK = 65535;
const MOD_ADLER = 65521;

// Precompute IEEE 802.3 CRC-32 lookup table.
const CRC32_TABLE = new Uint32Array(256);
for (let n = 0; n < 256; n++) {
  let c = n;
  for (let k = 0; k < 8; k++) {
    c = (c & 1) !== 0 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
  }
  CRC32_TABLE[n] = c >>> 0;
}

export function crc32(bytes: Uint8Array, offset = 0, length = bytes.length - offset): number {
  let crc = 0xffffffff;
  const end = offset + length;
  for (let i = offset; i < end; i++) {
    crc = CRC32_TABLE[(crc ^ bytes[i]) & 0xff] ^ (crc >>> 8);
  }
  return (crc ^ 0xffffffff) >>> 0;
}

export function adler32(bytes: Uint8Array): number {
  let s1 = 1;
  let s2 = 0;
  let i = 0;
  const len = bytes.length;
  // Process in chunks of 5552 bytes to avoid integer overflow before modulo.
  while (i < len) {
    const end = Math.min(i + 5552, len);
    while (i < end) {
      s1 += bytes[i++];
      s2 += s1;
    }
    s1 %= MOD_ADLER;
    s2 %= MOD_ADLER;
  }
  return ((s2 << 16) | s1) >>> 0;
}

function writeUint32BE(buf: Uint8Array, offset: number, value: number): void {
  buf[offset] = (value >>> 24) & 0xff;
  buf[offset + 1] = (value >>> 16) & 0xff;
  buf[offset + 2] = (value >>> 8) & 0xff;
  buf[offset + 3] = value & 0xff;
}

function makeChunk(type: string, data: Uint8Array): Uint8Array {
  const chunk = new Uint8Array(12 + data.length);
  writeUint32BE(chunk, 0, data.length);
  chunk[4] = type.charCodeAt(0);
  chunk[5] = type.charCodeAt(1);
  chunk[6] = type.charCodeAt(2);
  chunk[7] = type.charCodeAt(3);
  chunk.set(data, 8);
  const checksum = crc32(chunk, 4, 4 + data.length);
  writeUint32BE(chunk, 8 + data.length, checksum);
  return chunk;
}

function zlibStore(raw: Uint8Array): Uint8Array {
  const blockCount = Math.max(1, Math.ceil(raw.length / MAX_STORED_BLOCK));
  // 2B zlib header + 5B header per stored block + raw payload + 4B Adler-32
  const out = new Uint8Array(2 + blockCount * 5 + raw.length + 4);

  // Zlib header: CMF=0x78 (deflate, 32K window), FLG=0x01 (check bits: (0x78*256+0x01) % 31 === 0)
  out[0] = 0x78;
  out[1] = 0x01;

  let outPos = 2;
  let rawPos = 0;

  for (let b = 0; b < blockCount; b++) {
    const remaining = raw.length - rawPos;
    const len = Math.min(remaining, MAX_STORED_BLOCK);
    const isFinal = b === blockCount - 1;
    const nlen = (~len) & 0xffff;

    out[outPos++] = isFinal ? 0x01 : 0x00; // BFINAL + BTYPE=00 (stored)
    out[outPos++] = len & 0xff;
    out[outPos++] = (len >>> 8) & 0xff;
    out[outPos++] = nlen & 0xff;
    out[outPos++] = (nlen >>> 8) & 0xff;

    if (len > 0) {
      out.set(raw.subarray(rawPos, rawPos + len), outPos);
      outPos += len;
      rawPos += len;
    }
  }

  writeUint32BE(out, outPos, adler32(raw));
  return out;
}

/**
 * Encode raw top-to-bottom RGBA pixel data into a valid PNG byte array.
 */
export function encodeRgbaPng(width: number, height: number, rgba: Uint8Array): Uint8Array {
  if (!Number.isInteger(width) || !Number.isInteger(height) || width <= 0 || height <= 0) {
    throw new Error(`Invalid PNG dimensions: ${width}x${height}`);
  }
  const expectedBytes = width * height * 4;
  if (rgba.length !== expectedBytes) {
    throw new Error(`RGBA buffer length ${rgba.length} does not match ${expectedBytes}`);
  }

  // Build scanlines with filter byte 0 (None) before each row.
  const rowBytes = width * 4;
  const rawScanlines = new Uint8Array(height * (1 + rowBytes));
  for (let y = 0; y < height; y++) {
    const dstOffset = y * (1 + rowBytes);
    rawScanlines[dstOffset] = 0; // filter type None
    rawScanlines.set(rgba.subarray(y * rowBytes, (y + 1) * rowBytes), dstOffset + 1);
  }

  // IHDR chunk
  const ihdrData = new Uint8Array(13);
  writeUint32BE(ihdrData, 0, width);
  writeUint32BE(ihdrData, 4, height);
  ihdrData[8] = 8; // bit depth
  ihdrData[9] = 6; // color type: RGBA
  ihdrData[10] = 0; // compression: deflate
  ihdrData[11] = 0; // filter: adaptive
  ihdrData[12] = 0; // interlace: none

  const ihdrChunk = makeChunk('IHDR', ihdrData);
  const idatChunk = makeChunk('IDAT', zlibStore(rawScanlines));
  const iendChunk = makeChunk('IEND', new Uint8Array(0));

  const png = new Uint8Array(
    PNG_SIGNATURE.length + ihdrChunk.length + idatChunk.length + iendChunk.length,
  );
  let pos = 0;
  png.set(PNG_SIGNATURE, pos);
  pos += PNG_SIGNATURE.length;
  png.set(ihdrChunk, pos);
  pos += ihdrChunk.length;
  png.set(idatChunk, pos);
  pos += idatChunk.length;
  png.set(iendChunk, pos);

  return png;
}

/** Pure TypeScript Uint8Array -> standard Base64 encoder (no Buffer/btoa). */
export function bytesToBase64(bytes: Uint8Array): string {
  const len = bytes.length;
  if (len === 0) {
    return '';
  }

  const parts: string[] = [];
  const chunkTriples = 4096; // 12288 input bytes per string slice
  let i = 0;

  while (i < len) {
    const limit = Math.min(len, i + chunkTriples * 3);
    let chunk = '';
    for (; i + 2 < limit; i += 3) {
      const n = (bytes[i] << 16) | (bytes[i + 1] << 8) | bytes[i + 2];
      chunk +=
        BASE64_CHARS[(n >>> 18) & 63] +
        BASE64_CHARS[(n >>> 12) & 63] +
        BASE64_CHARS[(n >>> 6) & 63] +
        BASE64_CHARS[n & 63];
    }
    parts.push(chunk);
    if (limit === len) {
      break;
    }
  }

  const rem = len - i;
  if (rem === 1) {
    const n = bytes[i] << 16;
    parts.push(BASE64_CHARS[(n >>> 18) & 63] + BASE64_CHARS[(n >>> 12) & 63] + '==');
  } else if (rem === 2) {
    const n = (bytes[i] << 16) | (bytes[i + 1] << 8);
    parts.push(
      BASE64_CHARS[(n >>> 18) & 63] +
        BASE64_CHARS[(n >>> 12) & 63] +
        BASE64_CHARS[(n >>> 6) & 63] +
        '=',
    );
  }

  return parts.join('');
}

/** Map a ROS OccupancyGrid cell (-1 unknown, 0..100 occupancy) to tactical dark-theme RGBA. */
export function occupancyCellToRgba(value: number): readonly [number, number, number, number] {
  if (value < 0) {
    // Unknown space: deep slate
    return [17, 24, 39, 255];
  }
  const occ = value > 100 ? 100 : value;
  if (occ === 0) {
    // Free floor: cool tactical slate-blue
    return [46, 62, 86, 255];
  }
  if (occ >= 65) {
    // Occupied wall/obstacle: crisp bright light-slate
    return [241, 245, 249, 255];
  }
  // Intermediate probability 1..64: smooth interpolation from free to bright wall
  const t = occ / 65;
  const r = Math.round(46 + t * (241 - 46));
  const g = Math.round(62 + t * (245 - 62));
  const b = Math.round(86 + t * (249 - 86));
  return [r, g, b, 255];
}

/**
 * Convert a ROS nav_msgs/OccupancyGrid into PNG bytes, flipping Y so ROS +y points UP.
 * Returns null if the grid has invalid dimensions.
 */
export function occupancyGridToPngBytes(msg: OccupancyGridMsg): Uint8Array | null {
  const width = msg.info?.width ?? 0;
  const height = msg.info?.height ?? 0;
  if (!Number.isInteger(width) || !Number.isInteger(height) || width <= 0 || height <= 0) {
    return null;
  }

  const data = msg.data ?? [];
  const rgba = new Uint8Array(width * height * 4);

  for (let imgY = 0; imgY < height; imgY++) {
    // Flip Y: PNG row 0 (top) corresponds to ROS y = height - 1 (+y up)
    const rosY = height - 1 - imgY;
    const srcRowOffset = rosY * width;
    const dstRowOffset = imgY * width * 4;

    for (let x = 0; x < width; x++) {
      const idx = srcRowOffset + x;
      const cell = idx < data.length ? data[idx] : -1;
      const [r, g, b, a] = occupancyCellToRgba(cell);
      const p = dstRowOffset + x * 4;
      rgba[p] = r;
      rgba[p + 1] = g;
      rgba[p + 2] = b;
      rgba[p + 3] = a;
    }
  }

  return encodeRgbaPng(width, height, rgba);
}

/**
 * Convert a ROS OccupancyGrid to a React Native / Web compatible PNG data URI.
 */
export function occupancyGridToDataUri(msg: OccupancyGridMsg): string | null {
  const pngBytes = occupancyGridToPngBytes(msg);
  if (!pngBytes) {
    return null;
  }
  return `data:image/png;base64,${bytesToBase64(pngBytes)}`;
}

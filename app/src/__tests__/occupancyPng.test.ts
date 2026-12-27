import { inflateSync } from 'node:zlib';
import { describe, expect, it } from 'vitest';

import type { OccupancyGridMsg } from '../types/ros';
import {
  adler32,
  bytesToBase64,
  crc32,
  occupancyCellToRgba,
  occupancyGridToDataUri,
  occupancyGridToPngBytes,
} from '../utils/occupancyPng';

interface ParsedPngChunk {
  type: string;
  data: Uint8Array;
  crc: number;
  computedCrc: number;
}

function readUint32BE(buf: Uint8Array, offset: number): number {
  return (
    ((buf[offset] << 24) |
      (buf[offset + 1] << 16) |
      (buf[offset + 2] << 8) |
      buf[offset + 3]) >>>
    0
  );
}

function parsePngChunks(png: Uint8Array): ParsedPngChunk[] {
  const chunks: ParsedPngChunk[] = [];
  let pos = 8; // skip 8-byte signature
  while (pos < png.length) {
    const length = readUint32BE(png, pos);
    const type = String.fromCharCode(
      png[pos + 4],
      png[pos + 5],
      png[pos + 6],
      png[pos + 7],
    );
    const data = png.subarray(pos + 8, pos + 8 + length);
    const crc = readUint32BE(png, pos + 8 + length);
    const computedCrc = crc32(png, pos + 4, 4 + length);
    chunks.push({ type, data, crc, computedCrc });
    pos += 12 + length;
  }
  return chunks;
}

function makeGrid(width: number, height: number, data: number[]): OccupancyGridMsg {
  return {
    info: {
      resolution: 0.05,
      width,
      height,
      origin: {
        position: { x: 0, y: 0, z: 0 },
        orientation: { x: 0, y: 0, z: 0, w: 1 },
      },
    },
    data,
  };
}

describe('occupancyPng pure-TS PNG encoder', () => {
  it('computes standard CRC-32 and Adler-32 test vectors', () => {
    const checkBytes = new TextEncoder().encode('123456789');
    expect(crc32(checkBytes)).toBe(0xcbf43926);
    expect(adler32(new TextEncoder().encode('Wikipedia'))).toBe(0x11e60398);
  });

  it('encodes Base64 identically to Node Buffer across remainder lengths', () => {
    for (const len of [0, 1, 2, 3, 4, 5, 17, 255, 15000]) {
      const buf = new Uint8Array(len);
      for (let i = 0; i < len; i++) {
        buf[i] = (i * 37 + 13) & 0xff;
      }
      expect(bytesToBase64(buf)).toBe(Buffer.from(buf).toString('base64'));
    }
  });

  it('writes valid PNG signature, IHDR, zlib IDAT, IEND, valid CRCs, and flips Y so ROS +y is image-up', () => {
    // 2x2 grid:
    //   ROS row y=0 (bottom): [ -1 (unknown),   0 (free)     ]
    //   ROS row y=1 (top):    [ 100 (occupied), 32 (partial) ]
    const grid = makeGrid(2, 2, [-1, 0, 100, 32]);
    const png = occupancyGridToPngBytes(grid);
    expect(png).not.toBeNull();

    // Verify 8-byte PNG signature
    expect(Array.from(png!.subarray(0, 8))).toEqual([137, 80, 78, 71, 13, 10, 26, 10]);

    const chunks = parsePngChunks(png!);
    expect(chunks.map((c) => c.type)).toEqual(['IHDR', 'IDAT', 'IEND']);
    for (const chunk of chunks) {
      expect(chunk.crc).toBe(chunk.computedCrc);
    }

    // Verify IHDR fields
    const ihdr = chunks[0].data;
    expect(ihdr.length).toBe(13);
    expect(readUint32BE(ihdr, 0)).toBe(2); // width
    expect(readUint32BE(ihdr, 4)).toBe(2); // height
    expect(ihdr[8]).toBe(8); // bit depth
    expect(ihdr[9]).toBe(6); // RGBA
    expect(ihdr[10]).toBe(0); // deflate
    expect(ihdr[11]).toBe(0); // adaptive filter
    expect(ihdr[12]).toBe(0); // non-interlaced

    // Decompress IDAT using real zlib to prove RFC 1950/1951 compliance
    const inflated = inflateSync(chunks[1].data);
    const rowStride = 1 + 2 * 4;
    expect(inflated.length).toBe(2 * rowStride);

    // Filter bytes are 0
    expect(inflated[0]).toBe(0);
    expect(inflated[rowStride]).toBe(0);

    // PNG top row (imgY=0) MUST be ROS row y=1: [100, 32]
    expect(Array.from(inflated.subarray(1, 5))).toEqual([...occupancyCellToRgba(100)]);
    expect(Array.from(inflated.subarray(5, 9))).toEqual([...occupancyCellToRgba(32)]);

    // PNG bottom row (imgY=1) MUST be ROS row y=0: [-1, 0]
    expect(Array.from(inflated.subarray(rowStride + 1, rowStride + 5))).toEqual([
      ...occupancyCellToRgba(-1),
    ]);
    expect(Array.from(inflated.subarray(rowStride + 5, rowStride + 9))).toEqual([
      ...occupancyCellToRgba(0),
    ]);

    // Data URI round-trips to identical bytes
    const uri = occupancyGridToDataUri(grid);
    expect(uri).not.toBeNull();
    expect(uri!.startsWith('data:image/png;base64,')).toBe(true);
    const decoded = new Uint8Array(Buffer.from(uri!.slice('data:image/png;base64,'.length), 'base64'));
    expect(decoded).toEqual(png);
  });

  it('handles multi-block zlib streams larger than 65535 raw bytes cleanly', () => {
    // 150x150 RGBA scanlines = 150 * (1 + 600) = 90,150 bytes (> 65535)
    const width = 150;
    const height = 150;
    const data = new Array<number>(width * height).fill(0);
    data[(height - 1) * width + 0] = 100; // top-left in PNG after Y-flip
    data[0 * width + (width - 1)] = -1; // bottom-right in PNG after Y-flip

    const png = occupancyGridToPngBytes(makeGrid(width, height, data));
    expect(png).not.toBeNull();

    const chunks = parsePngChunks(png!);
    expect(chunks.map((c) => c.type)).toEqual(['IHDR', 'IDAT', 'IEND']);
    for (const chunk of chunks) {
      expect(chunk.crc).toBe(chunk.computedCrc);
    }

    const inflated = inflateSync(chunks[1].data);
    const rowStride = 1 + width * 4;
    expect(inflated.length).toBe(height * rowStride);

    // Top-left pixel (imgY=0, x=0) -> occupied (100)
    expect(Array.from(inflated.subarray(1, 5))).toEqual([...occupancyCellToRgba(100)]);
    // Bottom-right pixel (imgY=height-1, x=width-1) -> unknown (-1)
    const brOffset = (height - 1) * rowStride + 1 + (width - 1) * 4;
    expect(Array.from(inflated.subarray(brOffset, brOffset + 4))).toEqual([
      ...occupancyCellToRgba(-1),
    ]);
  });

  it('returns null for empty or invalid grid dimensions', () => {
    expect(occupancyGridToPngBytes(makeGrid(0, 10, []))).toBeNull();
    expect(occupancyGridToPngBytes(makeGrid(10, 0, []))).toBeNull();
    expect(occupancyGridToDataUri(makeGrid(-5, 5, []))).toBeNull();
  });
});

// npm run protocol: reads protocol/protocol.yaml and writes the link codecs and test vectors.
//   src/core/link.gen.ts        TypeScript codec (sim and app side)
//   protocol/gen/aegis_link.h   C++17 header for the Brains (no heap, no exceptions)
//   protocol/gen/aegis_link.py  Python codec for the Pi
//   protocol/gen/test_link.cpp  C++ vector test (also checks wire compatibility with V1 firmware/vex_common/link.h)
//   protocol/vectors.json       vectors made by the independent reference codec below, shared by all three tests
// --check writes nothing and exits 1 if any output differs from what is on disk.
import { readFileSync, writeFileSync, mkdirSync, existsSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const ROOT = resolve(dirname(fileURLToPath(import.meta.url)), '..');

// ---------- minimal YAML subset: block maps and lists by indent, flow {..} / [..], scalars, # comments ----------
type Y = string | number | boolean | null | Y[] | { [k: string]: Y };

function scalar(s: string): Y {
  const t = s.trim();
  if (/^".*"$/.test(t) || /^'.*'$/.test(t)) return t.slice(1, -1);
  if (/^0x[0-9a-f]+$/i.test(t)) return parseInt(t, 16);
  if (/^-?\d+(\.\d+)?([eE][-+]?\d+)?$/.test(t)) return Number(t);
  if (t === 'true' || t === 'false') return t === 'true';
  if (t === '' || t === 'null' || t === '~') return null;
  return t;
}

function flow(src: string): Y {
  let i = 0;
  const ws = (): void => { while (i < src.length && src[i] === ' ') i++; };
  const value = (stop: string): Y => {
    ws();
    if (src[i] === '{') {
      i++; const o: Record<string, Y> = {};
      for (;;) {
        ws(); if (src[i] === '}') { i++; return o; }
        let k = ''; while (i < src.length && !(src[i] === ':' && (src[i + 1] === ' ' || src[i + 1] === undefined))) k += src[i++];
        i++; o[k.trim()] = value(',}'); ws();
        if (src[i] === ',') i++;
      }
    }
    if (src[i] === '[') {
      i++; const a: Y[] = [];
      for (;;) { ws(); if (src[i] === ']') { i++; return a; } a.push(value(',]')); ws(); if (src[i] === ',') i++; }
    }
    if (src[i] === '"') { const e = src.indexOf('"', i + 1); const s = src.slice(i + 1, e); i = e + 1; return s; }
    let s = ''; while (i < src.length && !stop.includes(src[i]!)) s += src[i++];
    return scalar(s);
  };
  return value('');
}

function stripComment(l: string): string {
  let q = '';
  for (let i = 0; i < l.length; i++) {
    const c = l[i]!;
    if (q) { if (c === q) q = ''; continue; }
    if (c === '"' || c === "'") q = c;
    else if (c === '#' && (i === 0 || l[i - 1] === ' ')) return l.slice(0, i).trimEnd();
  }
  return l.trimEnd();
}

export function parseYaml(text: string): Y {
  const lines = text.split('\n').map(stripComment).filter((l) => l.trim() !== '').map((l) => ({ ind: l.length - l.trimStart().length, s: l.trim() }));
  let p = 0;
  const block = (ind: number): Y => {
    if (lines[p]!.s.startsWith('- ')) {
      const a: Y[] = [];
      while (p < lines.length && lines[p]!.ind === ind && lines[p]!.s.startsWith('- ')) { a.push(flow(lines[p]!.s.slice(2))); p++; }
      return a;
    }
    const o: Record<string, Y> = {};
    while (p < lines.length && lines[p]!.ind === ind) {
      const { s } = lines[p]!; const c = s.indexOf(':');
      const k = s.slice(0, c).trim(), rest = s.slice(c + 1).trim();
      p++;
      if (rest) o[k] = flow(rest);
      else o[k] = p < lines.length && lines[p]!.ind > ind ? block(lines[p]!.ind) : null;
    }
    return o;
  };
  return block(0);
}

// ---------- spec ----------
type FT = 'u8' | 'u16' | 'f32';
interface Field { name: string; type: FT; off: number }
interface Msg { id: number; name: string; dir: string; note: string; fields: Field[]; len: number }
const SIZE: Record<FT, number> = { u8: 1, u16: 2, f32: 4 };

export function loadSpec(text = readFileSync(join(ROOT, 'protocol/protocol.yaml'), 'utf8')) {
  const y = parseYaml(text) as Record<string, any>;
  const fr = y.frame;
  const frame = { h0: fr.header[0] as number, h1: fr.header[1] as number, term: fr.terminator as number, maxLen: fr.max_len as number, poly: fr.crc.poly as number, init: fr.crc.init as number, xorout: fr.crc.xorout as number, check: fr.crc.check as number, watchdogMs: fr.watchdog_ms as number };
  const seen = new Set<number>();
  const msgs: Msg[] = (y.messages as any[]).map((m) => {
    let off = 0;
    const fields = (m.fields as string[]).map((f) => {
      const [name, type] = f.split(':') as [string, FT];
      if (!(type in SIZE) || !/^[a-z][a-z0-9_]*$/.test(name)) throw new Error(`bad field ${f} in ${m.name}`);
      const fd = { name, type, off }; off += SIZE[type]; return fd;
    });
    if (seen.has(m.id)) throw new Error(`duplicate id ${m.id}`);
    seen.add(m.id);
    if (off > frame.maxLen) throw new Error(`${m.name} payload ${off} > max_len`);
    return { id: m.id, name: m.name, dir: m.dir, note: String(m.note ?? ''), fields, len: off };
  });
  return { frame, msgs };
}
type Spec = ReturnType<typeof loadSpec>;

// ---------- reference codec (independent of the generated ones; makes the vectors) ----------
function refCrc(spec: Spec, d: number[]): number {
  let c = spec.frame.init;
  for (const b of d) { c ^= b << 8; for (let k = 0; k < 8; k++) c = c & 0x8000 ? ((c << 1) ^ spec.frame.poly) & 0xffff : (c << 1) & 0xffff; }
  return c ^ spec.frame.xorout;
}
function refFrame(spec: Spec, id: number, payload: number[]): number[] {
  const body = [id, payload.length, ...payload], c = refCrc(spec, body);
  return [spec.frame.h0, spec.frame.h1, ...body, c >> 8, c & 0xff, spec.frame.term];
}
function refPayload(m: Msg, v: Record<string, number>): number[] {
  const b = new DataView(new ArrayBuffer(m.len));
  for (const f of m.fields) {
    if (f.type === 'u8') b.setUint8(f.off, v[f.name]!); else if (f.type === 'u16') b.setUint16(f.off, v[f.name]!); else b.setFloat32(f.off, v[f.name]!);
  }
  return [...new Uint8Array(b.buffer)];
}
/** Same rule as the firmware parser: find header, bad LEN/CRC/terminator skips 2 bytes and rescans. */
function refStream(spec: Spec, bytes: number[]): { frames: { id: number; payload: number[] }[]; errors: number } {
  const F = spec.frame, out: { id: number; payload: number[] }[] = [];
  let buf: number[] = [], errors = 0;
  const cap = 2 * (spec.frame.maxLen + 7);
  for (const b of bytes) {
    if (buf.length === cap) { buf.shift(); errors++; }
    buf.push(b);
    for (;;) {
      let i = 0;
      while (i + 1 < buf.length && !(buf[i] === F.h0 && buf[i + 1] === F.h1)) i++;
      if (i + 1 >= buf.length) { buf = buf.length && buf[buf.length - 1] === F.h0 ? [F.h0] : []; break; }
      buf = buf.slice(i);
      if (buf.length < 4) break;
      const L = buf[3]!;
      if (L > F.maxLen) { errors++; buf = buf.slice(2); continue; }
      const total = L + 7;
      if (buf.length < total) break;
      if (((buf[4 + L]! << 8) | buf[5 + L]!) === refCrc(spec, buf.slice(2, 4 + L)) && buf[total - 1] === F.term) {
        out.push({ id: buf[2]!, payload: buf.slice(4, 4 + L) }); buf = buf.slice(total); break;
      }
      errors++; buf = buf.slice(2);
    }
  }
  return { frames: out, errors };
}

export function makeVectors(spec: Spec) {
  const valid: { name: string; id: number; values: Record<string, number>; frame: number[] }[] = [];
  spec.msgs.forEach((m, mi) => {
    const sample: Record<string, number> = {}, max: Record<string, number> = {};
    m.fields.forEach((f, fi) => {
      sample[f.name] = f.type === 'f32' ? (((mi * 7 + fi * 3) % 17) - 8) * 0.25 : f.type === 'u16' ? (mi * 911 + fi * 257 + 1) % 65536 : (mi * 37 + fi * 11 + 1) % 256;
      max[f.name] = f.type === 'f32' ? -3.4028234663852886e38 : f.type === 'u16' ? 0xffff : 0xff;
    });
    valid.push({ name: m.name, id: m.id, values: sample, frame: refFrame(spec, m.id, refPayload(m, sample)) });
    if (m.fields.length) valid.push({ name: m.name, id: m.id, values: max, frame: refFrame(spec, m.id, refPayload(m, max)) });
  });
  const a = valid[0]!.frame, b = valid[2]!.frame;
  const badCrc = a.slice(); badCrc[badCrc.length - 2] ^= 0x01;
  const badTerm = a.slice(); badTerm[badTerm.length - 1] = 0x0b;
  const badLen = [spec.frame.h0, spec.frame.h1, a[2]!, spec.frame.maxLen + 1, ...a.slice(4)];
  const stream = [0x00, spec.frame.h0, 0x13, ...a, ...badCrc, spec.frame.h0, ...badTerm, ...badLen, ...b, spec.frame.h0];
  const asciiCheck = [...'123456789'].map((c) => c.charCodeAt(0));
  return {
    crc_check: { data: asciiCheck, crc: refCrc(spec, asciiCheck) },
    valid,
    invalid: [{ why: 'crc', frame: badCrc }, { why: 'terminator', frame: badTerm }, { why: 'len', frame: badLen }],
    stream: { bytes: stream, ...refStream(spec, stream) },
  };
}

// ---------- emitters ----------
const hex = (n: number, w = 2): string => `0x${n.toString(16).toUpperCase().padStart(w, '0')}`;
const camel = (s: string): string => s.replace(/_([a-z0-9])/g, (_, c: string) => c.toUpperCase());
const pascal = (s: string): string => camel(s).replace(/^./, (c) => c.toUpperCase());
const BANNER = '// GENERATED by scripts/gen-protocol.ts from protocol/protocol.yaml. Do not edit; run `npm run protocol`.';

function emitTs(spec: Spec): string {
  const F = spec.frame, o: string[] = [BANNER,
    '// Frame: [AA][55][ID][LEN][PAYLOAD][CRC_H][CRC_L][0A]; CRC-16/CCITT-FALSE over ID, LEN, PAYLOAD; big-endian fields.',
    `export const HEADER0 = ${hex(F.h0)}, HEADER1 = ${hex(F.h1)}, TERMINATOR = ${hex(F.term)}, MAX_LEN = ${F.maxLen}, MAX_FRAME = ${F.maxLen + 7}, WATCHDOG_MS = ${F.watchdogMs};`,
    `export const MSG = { ${spec.msgs.map((m) => `${m.name}: ${hex(m.id)}`).join(', ')} } as const;`,
    'export type MsgName = keyof typeof MSG;',
    'export type FieldType = \'u8\' | \'u16\' | \'f32\';',
    'export interface MsgDef { readonly id: number; readonly name: MsgName; readonly len: number; readonly fields: readonly (readonly [string, FieldType, number])[] }',
    `export const DEFS: readonly MsgDef[] = [\n${spec.msgs.map((m) => `  { id: ${hex(m.id)}, name: '${m.name}', len: ${m.len}, fields: [${m.fields.map((f) => `['${f.name}', '${f.type}', ${f.off}]`).join(', ')}] },`).join('\n')}\n];`,
    'const BY_ID = new Map(DEFS.map((d) => [d.id, d]));',
    'const BY_NAME = new Map(DEFS.map((d) => [d.name, d]));',
    '',
    `export function crc16(d: Uint8Array, off = 0, n = d.length - off): number {`,
    `  let c = ${hex(F.init, 4)};`,
    `  for (let i = off; i < off + n; i++) { c ^= d[i]! << 8; for (let k = 0; k < 8; k++) c = c & 0x8000 ? ((c << 1) ^ ${hex(F.poly, 4)}) & 0xffff : (c << 1) & 0xffff; }`,
    `  return c ^ ${hex(F.xorout, 4)};`,
    '}',
    '',
    '/** Whole frame for a payload; throws if the payload is longer than MAX_LEN. */',
    'export function encodeFrame(id: number, payload: Uint8Array = new Uint8Array(0)): Uint8Array {',
    '  if (payload.length > MAX_LEN) throw new RangeError(`payload ${payload.length} > ${MAX_LEN}`);',
    '  const L = payload.length, f = new Uint8Array(L + 7);',
    '  f[0] = HEADER0; f[1] = HEADER1; f[2] = id & 0xff; f[3] = L; f.set(payload, 4);',
    '  const c = crc16(f, 2, L + 2);',
    '  f[4 + L] = c >> 8; f[5 + L] = c & 0xff; f[6 + L] = TERMINATOR;',
    '  return f;',
    '}',
    '',
    '/** Encodes a message by name; missing fields are 0. u8/u16 wrap, f32 rounds to single precision. */',
    'export function encode(name: MsgName, v: Readonly<Record<string, number>> = {}): Uint8Array {',
    '  const d = BY_NAME.get(name)!, p = new Uint8Array(d.len), dv = new DataView(p.buffer);',
    '  for (const [k, t, off] of d.fields) { const x = v[k] ?? 0; if (t === \'u8\') dv.setUint8(off, x); else if (t === \'u16\') dv.setUint16(off, x); else dv.setFloat32(off, x); }',
    '  return encodeFrame(d.id, p);',
    '}',
    '',
    '/** Decodes a payload by message id; null for an unknown id or a wrong length. */',
    'export function decode(id: number, p: Uint8Array): { name: MsgName; values: Record<string, number> } | null {',
    '  const d = BY_ID.get(id);',
    '  if (!d || p.length !== d.len) return null;',
    '  const dv = new DataView(p.buffer, p.byteOffset, p.byteLength), values: Record<string, number> = {};',
    '  for (const [k, t, off] of d.fields) values[k] = t === \'u8\' ? dv.getUint8(off) : t === \'u16\' ? dv.getUint16(off) : dv.getFloat32(off);',
    '  return { name: d.name, values };',
    '}',
    '',
  ];
  for (const m of spec.msgs) {
    const T = pascal(m.name);
    o.push(`/** ${hex(m.id)} ${m.name} (${m.dir})${m.note ? `: ${m.note}` : ''} */`);
    o.push(`export interface ${T} { ${m.fields.map((f) => `${camel(f.name)}: number;`).join(' ')} }`);
    o.push(`export const encode${T} = (${m.fields.length ? 'm' : '_m'}: ${T}${m.fields.length ? '' : ' = {}'}): Uint8Array => encode('${m.name}', { ${m.fields.map((f) => `${f.name}: m.${camel(f.name)}`).join(', ')} });`);
  }
  o.push('',
    '/** Byte-stream parser with the firmware resync rule. Fixed buffer: no allocation except the returned payload. */',
    'export class StreamParser {',
    '  errors = 0;',
    '  private readonly buf = new Uint8Array(2 * MAX_FRAME);',
    '  private n = 0;',
    '  push(b: number): { id: number; payload: Uint8Array } | null {',
    '    if (this.n === this.buf.length) { this.drop(1); this.errors++; }',
    '    this.buf[this.n++] = b;',
    '    return this.scan();',
    '  }',
    '  feed(bytes: ArrayLike<number>): { id: number; payload: Uint8Array }[] {',
    '    const out: { id: number; payload: Uint8Array }[] = [];',
    '    for (let i = 0; i < bytes.length; i++) { const f = this.push(bytes[i]!); if (f) out.push(f); }',
    '    return out;',
    '  }',
    '  private drop(k: number): void { if (k > this.n) k = this.n; this.buf.copyWithin(0, k, this.n); this.n -= k; }',
    '  private scan(): { id: number; payload: Uint8Array } | null {',
    '    const b = this.buf;',
    '    for (;;) {',
    '      let i = 0;',
    '      while (i + 1 < this.n && !(b[i] === HEADER0 && b[i + 1] === HEADER1)) i++;',
    '      if (i + 1 >= this.n) { this.drop(this.n && b[this.n - 1] === HEADER0 ? this.n - 1 : this.n); return null; }',
    '      this.drop(i);',
    '      if (this.n < 4) return null;',
    '      const L = b[3]!;',
    '      if (L > MAX_LEN) { this.errors++; this.drop(2); continue; }',
    '      const total = L + 7;',
    '      if (this.n < total) return null;',
    '      if (((b[4 + L]! << 8) | b[5 + L]!) === crc16(b, 2, L + 2) && b[total - 1] === TERMINATOR) {',
    '        const f = { id: b[2]!, payload: b.slice(4, 4 + L) };',
    '        this.drop(total); return f;',
    '      }',
    '      this.errors++; this.drop(2);',
    '    }',
    '  }',
    '}',
    '');
  return o.join('\n');
}

function emitCpp(spec: Spec): string {
  const F = spec.frame, o: string[] = [BANNER,
    '// C++17, header only, no heap, no exceptions. Frame: [AA][55][ID][LEN][PAYLOAD][CRC_H][CRC_L][0A], big-endian fields.',
    '#pragma once', '#include <cstddef>', '#include <cstdint>', '#include <cstring>', '', 'namespace aegis_link {', '',
    `constexpr uint8_t HEADER0 = ${hex(F.h0)}, HEADER1 = ${hex(F.h1)}, TERMINATOR = ${hex(F.term)};`,
    `constexpr size_t MAX_LEN = ${F.maxLen}, MAX_FRAME = MAX_LEN + 7;`,
    `constexpr uint32_t WATCHDOG_MS = ${F.watchdogMs};`,
    `enum MsgId : uint8_t { ${spec.msgs.map((m) => `MSG_${m.name.toUpperCase()} = ${hex(m.id)}`).join(', ')} };`,
    '',
    'inline uint16_t crc16(const uint8_t* d, size_t n) {',
    `  uint16_t c = ${hex(F.init, 4)};`,
    `  for (size_t i = 0; i < n; i++) { c ^= (uint16_t)(d[i] << 8); for (int k = 0; k < 8; k++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ ${hex(F.poly, 4)}) : (uint16_t)(c << 1); }`,
    `  return (uint16_t)(c ^ ${hex(F.xorout, 4)});`,
    '}',
    '',
    '// Writes a frame into out (>= MAX_FRAME bytes); returns its length, or 0 if len > MAX_LEN.',
    'inline size_t encodeFrame(uint8_t* out, uint8_t id, const uint8_t* payload, size_t len) {',
    '  if (len > MAX_LEN) return 0;',
    '  out[0] = HEADER0; out[1] = HEADER1; out[2] = id; out[3] = (uint8_t)len;',
    '  if (len) memcpy(out + 4, payload, len);',
    '  uint16_t c = crc16(out + 2, 2 + len);',
    '  out[4 + len] = (uint8_t)(c >> 8); out[5 + len] = (uint8_t)c; out[6 + len] = TERMINATOR;',
    '  return 7 + len;',
    '}',
    '',
    'inline void putU16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }',
    'inline uint16_t getU16(const uint8_t* p) { return (uint16_t)((p[0] << 8) | p[1]); }',
    'inline void putF32(uint8_t* p, float f) { uint32_t u; memcpy(&u, &f, 4); p[0] = (uint8_t)(u >> 24); p[1] = (uint8_t)(u >> 16); p[2] = (uint8_t)(u >> 8); p[3] = (uint8_t)u; }',
    'inline float getF32(const uint8_t* p) { uint32_t u = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3]; float f; memcpy(&f, &u, 4); return f; }',
    '',
  ];
  const ct: Record<FT, string> = { u8: 'uint8_t', u16: 'uint16_t', f32: 'float' };
  for (const m of spec.msgs) {
    const T = pascal(m.name);
    o.push(`// ${hex(m.id)} ${m.name} (${m.dir})${m.note ? `: ${m.note}` : ''}`);
    o.push(`struct ${T} {${m.fields.map((f) => ` ${ct[f.type]} ${f.name} = 0;`).join('')} static constexpr uint8_t ID = ${hex(m.id)}; static constexpr size_t LEN = ${m.len}; };`);
    o.push(`inline size_t encode(const ${T}& ${m.fields.length ? 'm' : ''}, uint8_t* out) {`);
    o.push(`  uint8_t p[${Math.max(1, m.len)}] = {0};`);
    for (const f of m.fields) o.push(f.type === 'u8' ? `  p[${f.off}] = m.${f.name};` : `  put${f.type === 'u16' ? 'U16' : 'F32'}(p + ${f.off}, m.${f.name});`);
    o.push(`  return encodeFrame(out, ${T}::ID, p, ${T}::LEN);`, '}');
    o.push(`inline bool decode(const uint8_t* ${m.fields.length ? 'p' : ''}, size_t len, ${T}& ${m.fields.length ? 'm' : ''}) {`);
    o.push(`  if (len != ${T}::LEN) return false;`);
    for (const f of m.fields) o.push(f.type === 'u8' ? `  m.${f.name} = p[${f.off}];` : `  m.${f.name} = get${f.type === 'u16' ? 'U16' : 'F32'}(p + ${f.off});`);
    o.push('  return true;', '}', '');
  }
  o.push(
    '// Stream parser. On a bad LEN, CRC or terminator skip 2 bytes and rescan (same rule in the TS and Python codecs).',
    'class FrameParser {',
    ' public:',
    '  uint32_t errors = 0;',
    '  // Appends one byte; returns true and fills id/payload/len when a complete valid frame is ready.',
    '  bool push(uint8_t b, uint8_t& id, uint8_t* payload, uint8_t& len) {',
    '    if (n_ == sizeof(buf_)) { drop(1); errors++; }',
    '    buf_[n_++] = b;',
    '    return scan(id, payload, len);',
    '  }',
    ' private:',
    '  uint8_t buf_[2 * MAX_FRAME];',
    '  size_t n_ = 0;',
    '  void drop(size_t k) { if (k > n_) k = n_; memmove(buf_, buf_ + k, n_ - k); n_ -= k; }',
    '  bool scan(uint8_t& id, uint8_t* payload, uint8_t& len) {',
    '    for (;;) {',
    '      size_t i = 0;',
    '      while (i + 1 < n_ && !(buf_[i] == HEADER0 && buf_[i + 1] == HEADER1)) i++;',
    '      if (i + 1 >= n_) { drop(n_ && buf_[n_ - 1] == HEADER0 ? n_ - 1 : n_); return false; }',
    '      drop(i);',
    '      if (n_ < 4) return false;',
    '      size_t L = buf_[3];',
    '      if (L > MAX_LEN) { errors++; drop(2); continue; }',
    '      size_t total = L + 7;',
    '      if (n_ < total) return false;',
    '      uint16_t got = (uint16_t)((buf_[4 + L] << 8) | buf_[5 + L]);',
    '      if (got == crc16(buf_ + 2, 2 + L) && buf_[total - 1] == TERMINATOR) {',
    '        id = buf_[2]; len = (uint8_t)L; memcpy(payload, buf_ + 4, L);',
    '        drop(total); return true;',
    '      }',
    '      errors++; drop(2);',
    '    }',
    '  }',
    '};',
    '',
    '}  // namespace aegis_link',
    '');
  return o.join('\n');
}

function emitPy(spec: Spec): string {
  const F = spec.frame, fmt: Record<FT, string> = { u8: 'B', u16: 'H', f32: 'f' };
  return [
    '# GENERATED by scripts/gen-protocol.ts from protocol/protocol.yaml. Do not edit; run `npm run protocol`.',
    '"""AEGIS link codec. Frame: [AA][55][ID][LEN][PAYLOAD][CRC_H][CRC_L][0A], CRC-16/CCITT-FALSE, big-endian."""',
    'import struct',
    'from typing import Dict, List, Optional, Tuple',
    '',
    `HEADER = bytes([${hex(F.h0)}, ${hex(F.h1)}])`,
    `TERMINATOR = ${hex(F.term)}`,
    `MAX_LEN = ${F.maxLen}`,
    'MAX_FRAME = MAX_LEN + 7',
    `WATCHDOG_MS = ${F.watchdogMs}`,
    '',
    ...spec.msgs.map((m) => `MSG_${m.name.toUpperCase()} = ${hex(m.id)}  # ${m.dir}${m.note ? `: ${m.note}` : ''}`),
    '',
    '# id -> (name, struct format, field names)',
    'MESSAGES: Dict[int, Tuple[str, str, Tuple[str, ...]]] = {',
    ...spec.msgs.map((m) => `    ${hex(m.id)}: ("${m.name}", ">${m.fields.map((f) => fmt[f.type]).join('')}", (${m.fields.map((f) => `"${f.name}"`).join(', ')}${m.fields.length === 1 ? ',' : ''})),`),
    '}',
    'BY_NAME = {v[0]: k for k, v in MESSAGES.items()}',
    '',
    '',
    'def crc16(data: bytes) -> int:',
    `    c = ${hex(F.init, 4)}`,
    '    for b in data:',
    '        c ^= b << 8',
    '        for _ in range(8):',
    `            c = ((c << 1) ^ ${hex(F.poly, 4)}) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF`,
    `    return c ^ ${hex(F.xorout, 4)}`,
    '',
    '',
    'def encode_frame(msg_id: int, payload: bytes = b"") -> bytes:',
    '    if len(payload) > MAX_LEN:',
    '        raise ValueError(f"payload {len(payload)} > {MAX_LEN}")',
    '    body = bytes([msg_id & 0xFF, len(payload)]) + payload',
    '    return HEADER + body + struct.pack(">H", crc16(body)) + bytes([TERMINATOR])',
    '',
    '',
    'def encode(name: str, **values: float) -> bytes:',
    '    """Encodes a message by name; missing fields are 0. u8/u16 wrap, f32 rounds to single precision."""',
    '    mid = BY_NAME[name]',
    '    _, fmt, fields = MESSAGES[mid]',
    '    vals = []',
    '    for f, t in zip(fields, fmt[1:]):',
    '        v = values.get(f, 0)',
    '        vals.append(int(v) & (0xFF if t == "B" else 0xFFFF) if t in "BH" else float(v))',
    '    return encode_frame(mid, struct.pack(fmt, *vals))',
    '',
    '',
    'def decode(msg_id: int, payload: bytes) -> Optional[Tuple[str, Dict[str, float]]]:',
    '    """(name, values) for a known id and the right length, else None."""',
    '    m = MESSAGES.get(msg_id)',
    '    if m is None or len(payload) != struct.calcsize(m[1]):',
    '        return None',
    '    return m[0], dict(zip(m[2], struct.unpack(m[1], payload)))',
    '',
    '',
    'class StreamParser:',
    '    """Byte-stream parser. On a bad LEN, CRC or terminator skip 2 bytes and rescan (same rule as the firmware)."""',
    '',
    '    def __init__(self) -> None:',
    '        self.errors = 0',
    '        self._buf = bytearray()',
    '',
    '    def push(self, b: int) -> Optional[Tuple[int, bytes]]:',
    '        if len(self._buf) == 2 * MAX_FRAME:',
    '            del self._buf[0]',
    '            self.errors += 1',
    '        self._buf.append(b)',
    '        buf = self._buf',
    '        while True:',
    '            i = 0',
    '            while i + 1 < len(buf) and not (buf[i] == HEADER[0] and buf[i + 1] == HEADER[1]):',
    '                i += 1',
    '            if i + 1 >= len(buf):',
    '                keep = 1 if buf and buf[-1] == HEADER[0] else 0',
    '                del buf[: len(buf) - keep]',
    '                return None',
    '            del buf[:i]',
    '            if len(buf) < 4:',
    '                return None',
    '            n = buf[3]',
    '            if n > MAX_LEN:',
    '                self.errors += 1',
    '                del buf[:2]',
    '                continue',
    '            total = n + 7',
    '            if len(buf) < total:',
    '                return None',
    '            got = (buf[4 + n] << 8) | buf[5 + n]',
    '            if got == crc16(bytes(buf[2 : 4 + n])) and buf[total - 1] == TERMINATOR:',
    '                frame = (buf[2], bytes(buf[4 : 4 + n]))',
    '                del buf[:total]',
    '                return frame',
    '            self.errors += 1',
    '            del buf[:2]',
    '',
    '    def feed(self, data: bytes) -> List[Tuple[int, bytes]]:',
    '        out = []',
    '        for b in data:',
    '            f = self.push(b)',
    '            if f is not None:',
    '                out.append(f)',
    '        return out',
    '',
  ].join('\n');
}

function emitCppTest(spec: Spec, vec: ReturnType<typeof makeVectors>): string {
  const arr = (b: number[]): string => `{${b.map((x) => hex(x)).join(',')}}`;
  const lit = (t: FT, v: number): string => (t === 'f32' ? (Object.is(v, -3.4028234663852886e38) ? '-3.4028234663852886e+38f' : `${v.toFixed(2)}f`) : String(v));
  const o: string[] = [BANNER,
    '// Build and run: c++ -std=c++17 -Wall -Wextra -Werror protocol/gen/test_link.cpp -o /tmp/t && /tmp/t',
    '#include <cstdio>', '#include "aegis_link.h"', '#include "../../../firmware/vex_common/link.h"', '',
    'using namespace aegis_link;', 'static int fails = 0;',
    '#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d %s\\n", __FILE__, __LINE__, #c); fails++; } } while (0)', '',
    'static bool parseAll(const uint8_t* d, size_t n, FrameParser& p, uint8_t& id, uint8_t* pl, uint8_t& len, int& got) {',
    '  bool any = false; got = 0;',
    '  for (size_t i = 0; i < n; i++) if (p.push(d[i], id, pl, len)) { any = true; got++; }',
    '  return any;',
    '}', '',
    'int main() {',
    `  { const uint8_t d[] = ${arr(vec.crc_check.data)}; CHECK(crc16(d, sizeof d) == ${hex(vec.crc_check.crc, 4)}); }`,
  ];
  vec.valid.forEach((v) => {
    const m = spec.msgs.find((x) => x.name === v.name)!, T = pascal(m.name);
    o.push(`  { // ${v.name}`,
      `    static const uint8_t f[] = ${arr(v.frame)};`,
      '    FrameParser p; uint8_t id = 0, pl[MAX_LEN], len = 0; int got = 0;',
      '    CHECK(parseAll(f, sizeof f, p, id, pl, len, got) && got == 1 && p.errors == 0);',
      `    ${T} m; CHECK(id == ${T}::ID && decode(pl, len, m));`,
      ...m.fields.map((f) => `    CHECK(m.${f.name} == ${lit(f.type, v.values[f.name]!)});`),
      `    uint8_t out[MAX_FRAME]; CHECK(encode(m, out) == sizeof f && memcmp(out, f, sizeof f) == 0);`,
      '    uint8_t v1[vex_link::MAX_FRAME]; CHECK(vex_link::encodeFrame(v1, id, pl, len) == sizeof f && memcmp(v1, f, sizeof f) == 0);',
      '  }');
  });
  vec.invalid.forEach((v) => o.push(`  { // invalid: ${v.why}`, `    static const uint8_t f[] = ${arr(v.frame)};`, '    FrameParser p; uint8_t id, pl[MAX_LEN], len; int got = 0;', '    CHECK(!parseAll(f, sizeof f, p, id, pl, len, got) && p.errors > 0);', '  }'));
  o.push('  { // stream with garbage, bad frames and two good ones',
    `    static const uint8_t s[] = ${arr(vec.stream.bytes)};`,
    '    FrameParser p; vex_link::FrameParser q; uint8_t id, pl[MAX_LEN], len; int got = 0, ids[8] = {0};',
    '    for (size_t i = 0; i < sizeof s; i++) if (p.push(s[i], id, pl, len) && got < 8) ids[got++] = id;',
    `    CHECK(got == ${vec.stream.frames.length} && p.errors == ${vec.stream.errors});`,
    ...vec.stream.frames.map((f, i) => `    CHECK(ids[${i}] == ${hex(f.id)});`),
    '    int got1 = 0; for (size_t i = 0; i < sizeof s; i++) if (q.push(s[i], id, pl, len)) got1++;',
    `    CHECK(got1 == ${vec.stream.frames.length} && q.errors == p.errors); // same frames and error count as V1 firmware`,
    '  }',
    '  { uint8_t big[MAX_LEN + 1] = {0}, out[MAX_FRAME + 1]; CHECK(encodeFrame(out, 1, big, sizeof big) == 0); }',
    `  std::printf("%s: %d failures\\n", fails ? "FAIL" : "ok", fails);`,
    '  return fails ? 1 : 0;', '}', '');
  return o.join('\n');
}

export function outputs(spec = loadSpec()): Record<string, string> {
  const vec = makeVectors(spec);
  return {
    'src/core/link.gen.ts': emitTs(spec),
    'protocol/gen/aegis_link.h': emitCpp(spec),
    'protocol/gen/aegis_link.py': emitPy(spec),
    'protocol/gen/test_link.cpp': emitCppTest(spec, vec),
    'protocol/vectors.json': `${JSON.stringify(vec, null, 1)}\n`,
  };
}

if (process.argv[1] && resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  const check = process.argv.includes('--check');
  let stale = 0;
  for (const [rel, text] of Object.entries(outputs())) {
    const p = join(ROOT, rel);
    const cur = existsSync(p) ? readFileSync(p, 'utf8') : null;
    if (cur === text) continue;
    if (check) { console.error(`stale: ${rel}`); stale++; continue; }
    mkdirSync(dirname(p), { recursive: true });
    writeFileSync(p, text);
    console.log(`wrote ${rel}`);
  }
  if (check) { console.log(stale ? `${stale} generated protocol file(s) out of date: run npm run protocol` : 'protocol: generated files up to date'); process.exit(stale ? 1 : 0); }
}

// Rubik's Cube solver for make.fun rubiks-cube-solver-01-run-20261206.
//
// Ported to TypeScript (Node 22) from the Python solver written from scratch
// in this session from the kit spec (generator/subject/cube.mjs for the cubie
// model and move definitions, scorer/checker/check.mjs for scoring).
// This run's competition accepts node22 only (main.ts at the root), so the
// entry ships as main.ts; the algorithm is identical to the Python version.
//
// Method: Herbert Kociemba's two-phase algorithm, implemented from first
// principles. Phase 1 (IDA*) reaches the subgroup G1 (all edges oriented,
// all corners oriented, E-slice edges inside the E slice). Pruning uses the
// twist depth table plus a COMBINED (flip, slice) depth table (2048 x 495
// states, built by BFS once per run), which is far stronger than the three
// separate tables. Phase 2 (IDA*) solves inside G1 using only the 10 G1
// moves, with pruning tables for corner permutation (8!), U/D edge
// permutation (8!) and E-slice permutation (4!). Several phase-1 solutions
// are enumerated (at the minimal depth and one and two deeper) and each is
// finished in phase 2; the shortest total solution wins.
//
// Deterministic: every search is budgeted by node count, never by the wall
// clock. Reads /input/<id>/cube.txt (or $MAKEFUN_INPUT_DIR), writes
// /output/<id>/solution.txt (or $MAKEFUN_OUTPUT_DIR).
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- cube model
// Corners URF UFL ULB UBR DFR DLF DBL DRB; edges UR UF UL UB DR DF DL DB FR FL BL BR.
// BASIC[face] = quarter turn of that face, as (cp, co, ep, eo), transcribed from
// the kit's cube.mjs (cubejs move tables). Applying a move m to a state:
//   cp'[to] = cp[m.cp[to]];  co'[to] = (co[m.cp[to]] + m.co[to]) % 3
//   ep'[to] = ep[m.ep[to]];  eo'[to] = (eo[m.ep[to]] + m.eo[to]) % 2
const BASIC = [
  // U
  [[3, 0, 1, 2, 4, 5, 6, 7], [0, 0, 0, 0, 0, 0, 0, 0],
   [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]],
  // R
  [[4, 1, 2, 0, 7, 5, 6, 3], [2, 0, 0, 1, 1, 0, 0, 2],
   [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]],
  // F
  [[1, 5, 2, 3, 0, 4, 6, 7], [1, 2, 0, 0, 2, 1, 0, 0],
   [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0]],
  // D
  [[0, 1, 2, 3, 5, 6, 7, 4], [0, 0, 0, 0, 0, 0, 0, 0],
   [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]],
  // L
  [[0, 2, 6, 3, 4, 1, 5, 7], [0, 1, 2, 0, 0, 2, 1, 0],
   [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]],
  // B
  [[0, 1, 3, 7, 4, 5, 2, 6], [0, 0, 1, 2, 0, 0, 2, 1],
   [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1]],
];

const FACES = 'URFDLB';
const MOVE_NAMES = [];
for (let f = 0; f < 6; f++) for (const s of ['', '2', "'"]) MOVE_NAMES.push(FACES[f] + s);
// move number = face*3 + power (0 quarter, 1 half, 2 counter-quarter)
const OPP = [3, 4, 5, 0, 1, 2]; // opposite face of each face
// The 10 moves that stay inside G1: U U2 U' D D2 D' R2 L2 F2 B2
const G1_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// Facelet indices (Kociemba order U,R,F,D,L,B) of each corner / edge position.
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

function applyBasic(cp, co, ep, eo, face) {
  const b = BASIC[face];
  const bcp = b[0], bco = b[1], bep = b[2], beo = b[3];
  const ncp = new Array(8), nco = new Array(8), nep = new Array(12), neo = new Array(12);
  for (let i = 0; i < 8; i++) { ncp[i] = cp[bcp[i]]; nco[i] = (co[bcp[i]] + bco[i]) % 3; }
  for (let i = 0; i < 12; i++) { nep[i] = ep[bep[i]]; neo[i] = (eo[bep[i]] + beo[i]) % 2; }
  return [ncp, nco, nep, neo];
}

function applyMove(cp, co, ep, eo, m) {
  const face = Math.floor(m / 3);
  let cur = [cp, co, ep, eo];
  for (let k = 0; k < (m % 3) + 1; k++) cur = applyBasic(cur[0], cur[1], cur[2], cur[3], face);
  return cur;
}

// Composed single-step maps for each of the 18 moves: applying move m is
//   cp'[i] = cp[MCP[m][i]];  co'[i] = (co[MCP[m][i]] + MCO[m][i]) % 3
//   ep'[i] = ep[MEP[m][i]];  eo'[i] = (eo[MEP[m][i]] + MEO[m][i]) % 2
const MCP = [], MCO = [], MEP = [], MEO = [];
{
  const idCp = [0, 1, 2, 3, 4, 5, 6, 7];
  const idEp = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
  const zCo = [0, 0, 0, 0, 0, 0, 0, 0];
  const zEo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  for (let m = 0; m < 18; m++) {
    const r = applyMove(idCp, zCo, idEp, zEo, m);
    MCP.push(r[0]); MCO.push(r[1]); MEP.push(r[2]); MEO.push(r[3]);
  }
}
// Inverse edge-position map per move: MEP_INV[m][p] = i with MEP[m][i] == p.
const MEP_INV = [];
for (let m = 0; m < 18; m++) {
  const inv = new Array(12);
  for (let i = 0; i < 12; i++) inv[MEP[m][i]] = i;
  MEP_INV.push(inv);
}

function fromFacelets(s) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.indexOf(s[CORNER_FACELET[i][ori]] + col1 + col2);
    cp[i] = j;
    co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    const pair = a + b;
    let j = EDGE_COLOR.indexOf(pair);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.indexOf(b + a); o = 1; }
    ep[i] = j;
    eo[i] = o;
  }
  return [cp, co, ep, eo];
}

// ---------------------------------------------------------------- coordinates
function encodeTwist(co) {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
}

function decodeTwist(t) {
  const co = new Array(8).fill(0);
  let s = 0;
  for (let i = 0; i < 7; i++) { co[i] = t % 3; s += co[i]; t = Math.floor(t / 3); }
  co[7] = ((-s) % 3 + 3) % 3;
  return co;
}

function encodeFlip(eo) {
  let f = 0;
  for (let i = 10; i >= 0; i--) f = f * 2 + eo[i];
  return f;
}

function decodeFlip(f) {
  const eo = new Array(12).fill(0);
  let s = 0;
  for (let i = 0; i < 11; i++) { eo[i] = f % 2; s += eo[i]; f = Math.floor(f / 2); }
  eo[11] = s % 2;
  return eo;
}

function choose(n, k) {
  if (k < 0 || k > n) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = Math.floor(r * (n - i) / (i + 1));
  return r;
}

function encodeSlice(ep) {
  // Combination index of the positions of edges 8..11 (0..494). Colex ranking
  // would give 494 for the solved positions (8,9,10,11), so the index is
  // flipped: the solved state is 0, as the search expects.
  const pos = [];
  for (let e = 8; e <= 11; e++) pos.push(ep.indexOf(e));
  pos.sort((a, b) => a - b);
  return 494 - (choose(pos[0], 1) + choose(pos[1], 2) + choose(pos[2], 3) + choose(pos[3], 4));
}

function decodeSlice(idx) {
  const pos = [];
  let rem = 494 - idx;
  for (const k of [4, 3, 2, 1]) {
    // largest p with C(p, k) <= rem
    let p = k - 1;
    while (choose(p + 1, k) <= rem) p++;
    pos.push(p);
    rem -= choose(p, k);
  }
  pos.reverse();
  const ep = new Array(12);
  const sliceSet = new Set(pos);
  let si = 0, ri = 0;
  for (let i = 0; i < 12; i++) {
    if (sliceSet.has(i)) { ep[i] = 8 + si; si++; }
    else { ep[i] = ri; ri++; }
  }
  return ep;
}

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

function encodePerm(p) {
  // Lehmer code of a permutation of 0..n-1.
  const n = p.length;
  let idx = 0;
  for (let i = 0; i < n - 1; i++) {
    let c = 0;
    const pi = p[i];
    for (let j = i + 1; j < n; j++) if (p[j] < pi) c++;
    idx += c * FACT[n - 1 - i];
  }
  return idx;
}

function decodePerm(idx, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const p = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const q = Math.floor(idx / f);
    idx = idx % f;
    p[i] = avail.splice(q, 1)[0];
  }
  return p;
}

function encodeSlicePerm(ep) {
  // Lehmer code of the order of edges 8..11 (0..23).
  const vals = ep.slice(8, 12).sort((a, b) => a - b);
  const rank = new Map();
  vals.forEach((v, i) => rank.set(v, i));
  return encodePerm(ep.slice(8, 12).map((v) => rank.get(v)));
}

// ---------------------------------------------------------------- move tables
function buildMoveTables() {
  const twistMove = new Int32Array(2187 * 18);
  for (let t = 0; t < 2187; t++) {
    const co = decodeTwist(t);
    for (let m = 0; m < 18; m++) {
      const cpM = MCP[m], coM = MCO[m];
      const nc = new Array(8);
      for (let i = 0; i < 8; i++) nc[i] = (co[cpM[i]] + coM[i]) % 3;
      twistMove[t * 18 + m] = encodeTwist(nc);
    }
  }

  const flipMove = new Int32Array(2048 * 18);
  for (let f = 0; f < 2048; f++) {
    const eo = decodeFlip(f);
    for (let m = 0; m < 18; m++) {
      const epM = MEP[m], eoM = MEO[m];
      const ne = new Array(12);
      for (let i = 0; i < 12; i++) ne[i] = (eo[epM[i]] + eoM[i]) % 2;
      flipMove[f * 18 + m] = encodeFlip(ne);
    }
  }

  const sliceMove = new Int32Array(495 * 18);
  for (let s = 0; s < 495; s++) {
    const ep = decodeSlice(s);
    const pos = [8, 9, 10, 11].map((e) => ep.indexOf(e));
    for (let m = 0; m < 18; m++) {
      const inv = MEP_INV[m];
      const npos = pos.map((p) => inv[p]).sort((a, b) => a - b);
      sliceMove[s * 18 + m] = 494 - (choose(npos[0], 1) + choose(npos[1], 2) + choose(npos[2], 3) + choose(npos[3], 4));
    }
  }

  const cpMove = new Int32Array(40320 * 10);
  for (let c = 0; c < 40320; c++) {
    const cp = decodePerm(c, 8);
    for (let k = 0; k < 10; k++) {
      const cpM = MCP[G1_MOVES[k]];
      const ncp = new Array(8);
      for (let i = 0; i < 8; i++) ncp[i] = cp[cpM[i]];
      cpMove[c * 10 + k] = encodePerm(ncp);
    }
  }

  const epMove = new Int32Array(40320 * 10);
  for (let e = 0; e < 40320; e++) {
    const ep = decodePerm(e, 8).concat([8, 9, 10, 11]);
    for (let k = 0; k < 10; k++) {
      const epM = MEP[G1_MOVES[k]];
      const nep = new Array(12);
      for (let i = 0; i < 12; i++) nep[i] = ep[epM[i]];
      epMove[e * 10 + k] = encodePerm(nep.slice(0, 8));
    }
  }

  const spMove = new Int32Array(24 * 10);
  for (let s = 0; s < 24; s++) {
    const ep = [0, 1, 2, 3, 4, 5, 6, 7].concat(decodePerm(s, 4).map((v) => 8 + v));
    for (let k = 0; k < 10; k++) {
      const epM = MEP[G1_MOVES[k]];
      const nep = new Array(12);
      for (let i = 0; i < 12; i++) nep[i] = ep[epM[i]];
      spMove[s * 10 + k] = encodeSlicePerm(nep);
    }
  }

  return [twistMove, flipMove, sliceMove, cpMove, epMove, spMove];
}

function bfsDepth(moveTable, nstates, nmoves) {
  // BFS depths from state 0 over the given move table (Uint8Array, 255 = unseen).
  const depth = new Uint8Array(nstates).fill(255);
  depth[0] = 0;
  const q = [0];
  let head = 0;
  while (head < q.length) {
    const s = q[head++];
    const d = depth[s] + 1;
    const base = s * nmoves;
    for (let m = 0; m < nmoves; m++) {
      const ns = moveTable[base + m];
      if (depth[ns] === 255) { depth[ns] = d; q.push(ns); }
    }
  }
  return depth;
}

function buildFsDepth(flipMove, sliceMove) {
  // Combined (flip, slice) depth table: index f*495+s, 2048*495 states.
  const n = 2048 * 495;
  const depth = new Uint8Array(n).fill(255);
  depth[0] = 0;
  const q = [0];
  let head = 0;
  while (head < q.length) {
    const s = q[head++];
    const d = depth[s] + 1;
    const f = Math.floor(s / 495), sl = s % 495;
    const fb = f * 18, sb = sl * 18;
    for (let m = 0; m < 18; m++) {
      const ns = flipMove[fb + m] * 495 + sliceMove[sb + m];
      if (depth[ns] === 255) { depth[ns] = d; q.push(ns); }
    }
  }
  return depth;
}

// Tables are built once per process run (shared by all 10 cubes).
const [TWIST_MOVE, FLIP_MOVE, SLICE_MOVE, CP_MOVE, EP_MOVE, SP_MOVE] = buildMoveTables();
const TWIST_D = bfsDepth(TWIST_MOVE, 2187, 18);
const FS_D = buildFsDepth(FLIP_MOVE, SLICE_MOVE);
const CP_D = bfsDepth(CP_MOVE, 40320, 10);
const EP_D = bfsDepth(EP_MOVE, 40320, 10);
const SP_D = bfsDepth(SP_MOVE, 24, 10);

// ---------------------------------------------------------------- search
// Node budgets (deterministic work limits, no wall clock). Node runs the
// same search ~14x faster than the Python version, so the budgets below are
// far larger than the Python port's while still fitting the 60 s wall.
const P1_EXISTS_NODES = 10000000;  // nodes allowed while finding the minimal phase-1 depth
const P1_ENUM_NODES_D1 = 40000000; // nodes allowed while enumerating phase-1 solutions
const P1_ENUM_NODES_D1P1 = 40000000;
const P1_ENUM_NODES_D1P2 = 40000000;
const P1_ENUM_NODES_D1P3 = 40000000;
const P2_NODES_PER_START = 3000000; // nodes allowed for one phase-1 start's phase-2 search
const P2_NODES_PER_CUBE = 50000000; // shared phase-2 node budget per cube
const P2_MAX_DEPTH = 14;            // never search one start deeper than this
const P1_SOLUTIONS_AT_D1 = 600;
const P1_SOLUTIONS_AT_D1P1 = 600;
const P1_SOLUTIONS_AT_D1P2 = 600;
const P1_SOLUTIONS_AT_D1P3 = 300;

class Budget {
  // Node budget in node units. The search functions charge it in batches
  // of 256 nodes (budget.n += 256) to avoid a per-node method call.
  constructor(limit) { this.n = 0; this.limit = limit; }
}

function h1(t, f, s) {
  const x = TWIST_D[t];
  const y = FS_D[f * 495 + s];
  return x > y ? x : y;
}

function phase1Exists(t, f, s, maxDepth, budget) {
  // Minimal phase-1 depth <= maxDepth, or null (budget exhausted).
  const tm = TWIST_MOVE, fm = FLIP_MOVE, sm = SLICE_MOVE;
  const counter = [0];
  for (let limit = 0; limit <= maxDepth; limit++) {
    if (p1Dfs(t, f, s, 0, limit, -1, tm, fm, sm, budget, counter)) return limit;
    if (budget.n > budget.limit) return null;
  }
  return null;
}

function p1Dfs(t, f, s, depth, limit, prevFace, tm, fm, sm, budget, counter) {
  counter[0]++;
  if ((counter[0] & 255) === 0) {
    budget.n += 256;
    if (budget.n > budget.limit) return false;
  }
  if (t === 0 && f === 0 && s === 0) return true;
  if (depth === limit) return false;
  if (depth + h1(t, f, s) > limit) return false;
  for (let m = 0; m < 18; m++) {
    const face = Math.floor(m / 3);
    if (face === prevFace) continue;
    if (prevFace >= 0 && face === OPP[prevFace] && face < prevFace) continue;
    if (p1Dfs(tm[t * 18 + m], fm[f * 18 + m], sm[s * 18 + m],
      depth + 1, limit, face, tm, fm, sm, budget, counter)) return true;
    if (budget.n > budget.limit) return false;
  }
  return false;
}

function phase1Enumerate(t, f, s, depthLimit, cap, budget) {
  // Phase-1 move sequences of exactly depthLimit reaching G1 (up to cap).
  const out = [];
  const tm = TWIST_MOVE, fm = FLIP_MOVE, sm = SLICE_MOVE;
  const path = [];
  const counter = [0];

  function dfs(ct, cf, cs, depth, prevFace) {
    counter[0]++;
    if ((counter[0] & 255) === 0) budget.n += 256;
    if (out.length >= cap || budget.n > budget.limit) return;
    if (depth === depthLimit) {
      if (ct === 0 && cf === 0 && cs === 0) out.push(path.slice());
      return;
    }
    if (depth + h1(ct, cf, cs) > depthLimit) return;
    for (let m = 0; m < 18; m++) {
      const face = Math.floor(m / 3);
      if (face === prevFace) continue;
      if (prevFace >= 0 && face === OPP[prevFace] && face < prevFace) continue;
      path.push(m);
      dfs(tm[ct * 18 + m], fm[cf * 18 + m], sm[cs * 18 + m], depth + 1, face);
      path.pop();
      if (out.length >= cap || budget.n > budget.limit) return;
    }
  }

  dfs(t, f, s, 0, -1);
  return out;
}

function phase2Solve(cp, ep, sp, maxDepth, budget, shared) {
  // Shortest G1 solution of (cp, ep, sp) within maxDepth, or null.
  // `budget` caps this call's nodes (one phase-1 start); `shared` caps the
  // cube's total phase-2 nodes. Both keep one deep start from eating the run.
  const cm = CP_MOVE, em = EP_MOVE, smt = SP_MOVE;
  const cd = CP_D, ed = EP_D, sd = SP_D;
  let h0 = cd[cp];
  if (ed[ep] > h0) h0 = ed[ep];
  if (sd[sp] > h0) h0 = sd[sp];
  if (h0 > maxDepth) return null;
  const path = [];
  const counter = [0];

  function dfs(c, e, spv, depth, limit, prevFace) {
    counter[0]++;
    if ((counter[0] & 255) === 0) {
      budget.n += 256;
      shared.n += 256;
      if (budget.n > budget.limit || shared.n > shared.limit) return null;
    }
    if (c === 0 && e === 0 && spv === 0) return path.slice();
    if (depth === limit) return null;
    let h = cd[c];
    if (ed[e] > h) h = ed[e];
    if (sd[spv] > h) h = sd[spv];
    if (depth + h > limit) return null;
    for (let k = 0; k < 10; k++) {
      const face = Math.floor(G1_MOVES[k] / 3);
      if (face === prevFace) continue;
      if (prevFace >= 0 && face === OPP[prevFace] && face < prevFace) continue;
      path.push(G1_MOVES[k]);
      const r = dfs(cm[c * 10 + k], em[e * 10 + k], smt[spv * 10 + k],
        depth + 1, limit, face);
      if (r !== null) return r;
      path.pop();
      if (budget.n > budget.limit || shared.n > shared.limit) return null;
    }
    return null;
  }

  for (let limit = h0; limit <= maxDepth; limit++) {
    const r = dfs(cp, ep, sp, 0, limit, -1);
    if (r !== null) return r;
    if (budget.n > budget.limit || shared.n > shared.limit) return null;
  }
  return null;
}

function solveCube(facelets) {
  const st = fromFacelets(facelets);
  const cp = st[0], co = st[1], ep = st[2], eo = st[3];
  const t = encodeTwist(co);
  const f = encodeFlip(eo);
  const s = encodeSlice(ep);

  let d1 = phase1Exists(t, f, s, 12, new Budget(P1_EXISTS_NODES));
  if (d1 === null) d1 = 12;
  const starts = [];
  for (const sq of phase1Enumerate(t, f, s, d1, P1_SOLUTIONS_AT_D1, new Budget(P1_ENUM_NODES_D1))) starts.push(sq);
  for (const sq of phase1Enumerate(t, f, s, d1 + 1, P1_SOLUTIONS_AT_D1P1, new Budget(P1_ENUM_NODES_D1P1))) starts.push(sq);
  for (const sq of phase1Enumerate(t, f, s, d1 + 2, P1_SOLUTIONS_AT_D1P2, new Budget(P1_ENUM_NODES_D1P2))) starts.push(sq);
  for (const sq of phase1Enumerate(t, f, s, d1 + 3, P1_SOLUTIONS_AT_D1P3, new Budget(P1_ENUM_NODES_D1P3))) starts.push(sq);

  let best = null;
  let bestLen = 99;
  const shared2 = new Budget(P2_NODES_PER_CUBE);
  for (const seq of starts) {
    let cur = [cp, co, ep, eo];
    for (const m of seq) cur = applyMove(cur[0], cur[1], cur[2], cur[3], m);
    const maxD2 = Math.min(bestLen - seq.length - 1, P2_MAX_DEPTH);
    if (maxD2 < 0) continue;
    const sol2 = phase2Solve(encodePerm(cur[0]), encodePerm(cur[2].slice(0, 8)),
      encodeSlicePerm(cur[2]), maxD2, new Budget(P2_NODES_PER_START), shared2);
    if (sol2 !== null && seq.length + sol2.length < bestLen) {
      best = seq.concat(sol2);
      bestLen = best.length;
    }
    if (shared2.n > shared2.limit) break;
  }

  if (best === null) {
    // Fallback: more phase-1 starts, then one generous phase-2 search on
    // the most promising start (smallest phase-2 heuristic).
    const extra = phase1Enumerate(t, f, s, d1 + 2, 12, new Budget(2000000));
    const cands = starts.concat(extra);
    const scored = [];
    for (const seq of cands) {
      let cur = [cp, co, ep, eo];
      for (const m of seq) cur = applyMove(cur[0], cur[1], cur[2], cur[3], m);
      const cperm = encodePerm(cur[0]);
      const eperm = encodePerm(cur[2].slice(0, 8));
      const sperm = encodeSlicePerm(cur[2]);
      const h = Math.max(CP_D[cperm], EP_D[eperm], SP_D[sperm]);
      scored.push([h, seq, cperm, eperm, sperm]);
    }
    scored.sort((a, b) => a[0] - b[0]);
    const bigShared = new Budget(15000000);
    for (const item of scored) {
      const sol2 = phase2Solve(item[2], item[3], item[4], 18, new Budget(15000000), bigShared);
      if (sol2 !== null) { best = item[1].concat(sol2); break; }
    }
    if (best === null && cands.length > 0) best = cands[0]; // last resort: a phase-1 prefix (scores 0)
  }
  return best;
}

const IN_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
for (const id of readdirSync(IN_DIR).sort()) {
  const facelets = readFileSync(join(IN_DIR, id, 'cube.txt'), 'utf8').trim();
  const moves = solveCube(facelets);
  mkdirSync(join(OUT_DIR, id), { recursive: true });
  writeFileSync(join(OUT_DIR, id, 'solution.txt'), moves.map((m) => MOVE_NAMES[m]).join(' ') + '\n');
}

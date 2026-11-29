// Rubik's Cube 3x3 solver: Kociemba two-phase, written from scratch.
//
// Reads /input/<id>/cube.txt (54-letter Kociemba facelet string, faces U,R,F,D,L,B)
// and writes /output/<id>/solution.txt (moves separated by spaces, half-turn metric).
// One run answers all 10 cubes of a set, with a fixed total node budget shared
// deterministically across the cubes (no clock, no randomness, no environment
// reads besides the two directory variables below), so two executions are
// byte-identical.
//
// How it works:
//  * The six quarter-turn moves are derived at runtime from 3D geometry: each
//    facelet has a position and an outward normal; a face turn rotates the
//    facelets of one layer by 90 degrees. From the facelet permutation the
//    cubie tables (cp/co/ep/eo) and the edge-position permutation follow.
//  * Phase 1 reaches the subgroup G1 (all corners and edges oriented, the four
//    middle-slice edges inside the slice), guided by two pruning tables
//    (slice x flip, slice x twist) computed by breadth-first search at startup.
//  * Phase 2 solves inside G1 with the ten G1 moves, guided by corner/edge/
//    slice permutation pruning tables, also BFS-computed at startup.
//  * Search is IDA*: phase-1 depths increase, and every G1 state found is tried
//    in phase 2 with a limit that only ever looks for a shorter total than the
//    best solution so far. A fixed node budget bounds the whole run.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';

// ---------------------------------------------------------------- geometry
const FACES = 'URFDLB';
// Facelet i (face*9 + row*3 + col, Kociemba order): position and outward normal.
const FP = new Int8Array(54 * 3);
const FN = new Int8Array(54 * 3);
function mkFacelet(face, r, c, x, y, z, nx, ny, nz) {
  const i = face * 9 + r * 3 + c;
  FP[i * 3] = x; FP[i * 3 + 1] = y; FP[i * 3 + 2] = z;
  FN[i * 3] = nx; FN[i * 3 + 1] = ny; FN[i * 3 + 2] = nz;
}
for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
  mkFacelet(0, r, c, c - 1, 1, r - 1, 0, 1, 0);    // U: rows back->front, cols left->right
  mkFacelet(1, r, c, 1, 1 - r, 1 - c, 1, 0, 0);    // R: rows top->bottom, cols front->back
  mkFacelet(2, r, c, c - 1, 1 - r, 1, 0, 0, 1);    // F: rows top->bottom, cols left->right
  mkFacelet(3, r, c, c - 1, -1, 1 - r, 0, -1, 0);  // D: rows front->back, cols left->right
  mkFacelet(4, r, c, -1, 1 - r, c - 1, -1, 0, 0);  // L: rows top->bottom, cols back->front
  mkFacelet(5, r, c, 1 - c, 1 - r, -1, 0, 0, -1);  // B: rows top->bottom, cols right->left
}
const pk = (x, y, z) => (x + 1) + 3 * (y + 1) + 9 * (z + 1);
// (position, normal) -> facelet index
const FL = new Int16Array(27 * 27).fill(-1);
for (let i = 0; i < 54; i++) {
  FL[pk(FP[i * 3], FP[i * 3 + 1], FP[i * 3 + 2]) * 27
    + pk(FN[i * 3], FN[i * 3 + 1], FN[i * 3 + 2])] = i;
}
// Quarter-turn rotations (clockwise as seen from outside the face) as 3x3 matrices.
const ROT = [
  [0, 0, -1, 0, 1, 0, 1, 0, 0],   // U: (x,y,z) -> (-z, y, x)
  [1, 0, 0, 0, 0, 1, 0, -1, 0],   // R: (x,y,z) -> (x, z, -y)
  [0, 1, 0, -1, 0, 0, 0, 0, 1],   // F: (x,y,z) -> (y, -x, z)
  [0, 0, 1, 0, 1, 0, -1, 0, 0],   // D: (x,y,z) -> (z, y, -x)
  [1, 0, 0, 0, 0, -1, 0, 1, 0],   // L: (x,y,z) -> (x, -z, y)
  [0, -1, 0, 1, 0, 0, 0, 0, 1],   // B: (x,y,z) -> (-y, x, z)
];
const INLAYER = [
  (x, y, z) => y === 1, (x, y, z) => x === 1, (x, y, z) => z === 1,
  (x, y, z) => y === -1, (x, y, z) => x === -1, (x, y, z) => z === -1,
];
function rot(R, x, y, z) {
  return [R[0] * x + R[1] * y + R[2] * z, R[3] * x + R[4] * y + R[5] * z,
    R[6] * x + R[7] * y + R[8] * z];
}
// DEST[f][i]: facelet index the sticker at facelet i moves to under face f's turn.
const DEST = [];
for (let f = 0; f < 6; f++) {
  const d = new Int16Array(54);
  for (let i = 0; i < 54; i++) {
    const x = FP[i * 3], y = FP[i * 3 + 1], z = FP[i * 3 + 2];
    if (!INLAYER[f](x, y, z)) { d[i] = i; continue; }
    const np = rot(ROT[f], x, y, z);
    const nn = rot(ROT[f], FN[i * 3], FN[i * 3 + 1], FN[i * 3 + 2]);
    d[i] = FL[pk(np[0], np[1], np[2]) * 27 + pk(nn[0], nn[1], nn[2])];
  }
  DEST.push(d);
}
// Corner / edge positions (Kociemba order).
const CPOS = [[1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1]];
const EPOS = [[1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1]];
const atPos = Array.from({ length: 27 }, () => []);
for (let i = 0; i < 54; i++) atPos[pk(FP[i * 3], FP[i * 3 + 1], FP[i * 3 + 2])].push(i);
const cornerAt = new Int8Array(27).fill(-1);
const edgeAt = new Int8Array(27).fill(-1);
CPOS.forEach((p, i) => { cornerAt[pk(p[0], p[1], p[2])] = i; });
EPOS.forEach((p, i) => { edgeAt[pk(p[0], p[1], p[2])] = i; });
// Corner facelets in order [U/D facelet, side, side]; the sides follow the clockwise
// order seen from the U/D side, which is what makes the twist values add mod 3.
function cornerFacelets(sx, sy, sz) {
  const fs = atPos[pk(sx, sy, sz)];
  let prim = -1;
  const side = [];
  for (const f of fs) {
    if (FN[f * 3 + 1] === sy) prim = f; else side.push(f);
  }
  const [a, b] = side;
  const na = [FN[a * 3], FN[a * 3 + 2]], nb = [FN[b * 3], FN[b * 3 + 2]];
  const suc = (nx, nz) => sy === 1 ? [-nz, nx] : [nz, -nx]; // clockwise successor
  const sa = suc(na[0], na[1]);
  const first = (sa[0] === nb[0] && sa[1] === nb[1]) ? a : b;
  return [prim, first, first === a ? b : a];
}
// Edge facelets in order [primary facelet, other]; primary is the U/D facelet for
// the eight U/D edges and the F/B facelet for the four middle-slice edges.
function edgeFacelets(sx, sy, sz) {
  const fs = atPos[pk(sx, sy, sz)];
  if (sy !== 0) {
    return FN[fs[0] * 3 + 1] !== 0 ? [fs[0], fs[1]] : [fs[1], fs[0]];
  }
  return FN[fs[0] * 3 + 2] !== 0 ? [fs[0], fs[1]] : [fs[1], fs[0]];
}
const CF = CPOS.map((p) => cornerFacelets(p[0], p[1], p[2]));
const EF = EPOS.map((p) => edgeFacelets(p[0], p[1], p[2]));

// ------------------------------------------------------- cubie move tables
// A move: {cp, co, ep, eo, epos}; cp[to] is the cubie now at position `to`,
// co[to] the twist added to it; epos[p] is where the edge at position p goes.
function basicMove(f) {
  const dest = DEST[f];
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  const epos = new Array(12);
  for (let c = 0; c < 8; c++) {
    const g = CF[c];
    const d0 = dest[g[0]];
    const k = cornerAt[pk(FP[d0 * 3], FP[d0 * 3 + 1], FP[d0 * 3 + 2])];
    cp[k] = c;
    co[k] = CF[k][0] === d0 ? 0 : CF[k][1] === d0 ? 1 : 2;
  }
  for (let e = 0; e < 12; e++) {
    const g = EF[e];
    const d0 = dest[g[0]];
    const k = edgeAt[pk(FP[d0 * 3], FP[d0 * 3 + 1], FP[d0 * 3 + 2])];
    ep[k] = e;
    epos[e] = k;
    eo[k] = EPOS[k][1] !== 0
      ? (FN[d0 * 3 + 1] !== 0 ? 0 : 1)
      : (FN[d0 * 3 + 2] !== 0 ? 0 : 1);
  }
  return { cp, co, ep, eo, epos };
}
function composeMove(A, B) { // apply A, then B
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  const epos = new Array(12);
  for (let i = 0; i < 8; i++) {
    cp[i] = A.cp[B.cp[i]];
    co[i] = (A.co[B.cp[i]] + B.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[i] = A.ep[B.ep[i]];
    eo[i] = (A.eo[B.ep[i]] + B.eo[i]) % 2;
  }
  for (let i = 0; i < 12; i++) epos[i] = B.epos[A.epos[i]];
  return { cp, co, ep, eo, epos };
}
const BASIC = [0, 1, 2, 3, 4, 5].map(basicMove);
const MOVES = []; // index face*3 + power (0 = quarter, 1 = half, 2 = prime)
for (let f = 0; f < 6; f++) {
  const q = BASIC[f];
  const h = composeMove(q, q);
  MOVES.push(q, h, composeMove(q, h));
}
const MNAME = [];
for (let f = 0; f < 6; f++) for (let p = 0; p < 3; p++) {
  MNAME.push(FACES[f] + (p === 0 ? '' : p === 1 ? '2' : "'"));
}
// Phase-1 move order tried by the DFS. The default groups by face
// (U,U2,U',D,D2,D',...); ORDER1 can be swapped to try another traversal.
const ORDER1 = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
// The ten moves that stay inside G1: U,U2,U',D,D2,D',R2,L2,F2,B2.
const G1M = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// ------------------------------------------------------------ facelet <-> cubie
function faceLetterAt(i) { return FACES[(i / 9) | 0]; }
const cornerByColors = new Map();
const edgeByColors = new Map();
for (let c = 0; c < 8; c++) {
  const col = [faceLetterAt(CF[c][0]), faceLetterAt(CF[c][1]), faceLetterAt(CF[c][2])];
  cornerByColors.set([...col].sort().join(''), c);
}
for (let e = 0; e < 12; e++) {
  const col = [faceLetterAt(EF[e][0]), faceLetterAt(EF[e][1])];
  edgeByColors.set([...col].sort().join(''), e);
}
function fromFacelets(s) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let k = 0; k < 8; k++) {
    const g = CF[k];
    const L = [s[g[0]], s[g[1]], s[g[2]]];
    const c = cornerByColors.get([...L].sort().join(''));
    cp[k] = c;
    co[k] = L.indexOf(CPOS[c][1] === 1 ? 'U' : 'D');
  }
  for (let k = 0; k < 12; k++) {
    const g = EF[k];
    const L = [s[g[0]], s[g[1]]];
    const e = edgeByColors.get([...L].sort().join(''));
    ep[k] = e;
    const prim = EPOS[e][1] !== 0 ? (EPOS[e][1] === 1 ? 'U' : 'D')
      : (EPOS[e][2] === 1 ? 'F' : 'B');
    eo[k] = L[0] === prim ? 0 : 1;
  }
  return { cp, co, ep, eo };
}
function toFacelets(st) {
  const out = new Array(54);
  for (let f = 0; f < 6; f++) out[f * 9 + 4] = FACES[f]; // centres never move
  for (let k = 0; k < 8; k++) {
    const c = st.cp[k];
    for (let j = 0; j < 3; j++) {
      out[CF[k][(j + st.co[k]) % 3]] = faceLetterAt(CF[c][j]);
    }
  }
  for (let k = 0; k < 12; k++) {
    const e = st.ep[k];
    const prim = faceLetterAt(EF[e][0]);
    const other = faceLetterAt(EF[e][1]);
    out[EF[k][st.eo[k]]] = prim;
    out[EF[k][1 - st.eo[k]]] = other;
  }
  return out.join('');
}
function isSolved(st) {
  for (let i = 0; i < 8; i++) if (st.cp[i] !== i || st.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (st.ep[i] !== i || st.eo[i] !== 0) return false;
  return true;
}
function applyMove(st, m) {
  const M = MOVES[m];
  const ncp = new Array(8), nco = new Array(8), nep = new Array(12), neo = new Array(12);
  for (let i = 0; i < 8; i++) { ncp[i] = st.cp[M.cp[i]]; nco[i] = (st.co[M.cp[i]] + M.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { nep[i] = st.ep[M.ep[i]]; neo[i] = (st.eo[M.ep[i]] + M.eo[i]) % 2; }
  st.cp = ncp; st.co = nco; st.ep = nep; st.eo = neo;
}
function parseMoves(text) {
  if (!text || !text.trim()) return [];
  return text.trim().split(/\s+/).map((t) => MNAME.indexOf(t));
}

// ---------------------------------------------------------- coordinates
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const C = []; // binomials C[n][k]
for (let n = 0; n <= 12; n++) {
  C.push(new Array(13).fill(0));
  C[n][0] = 1;
  for (let k = 1; k <= n; k++) C[n][k] = C[n - 1][k - 1] + C[n - 1][k];
}
function permToIndex(p) {
  let idx = 0;
  const n = p.length;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++;
    idx += c * FACT[n - 1 - i];
  }
  return idx;
}
const _permOut = new Array(8);
function indexToPerm(idx, n) {
  const out = _permOut;
  const used = [false, false, false, false, false, false, false, false];
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const d = (idx / f) | 0;
    idx -= d * f;
    let c = -1;
    for (let v = 0; v < n; v++) {
      if (!used[v]) { c++; if (c === d) { out[i] = v; used[v] = true; break; } }
    }
  }
  return out;
}
function twistOf(co) {
  let t = 0;
  for (let i = 0; i < 7; i++) t = t * 3 + co[i];
  return t;
}
function flipOf(eo) {
  let t = 0;
  for (let i = 0; i < 11; i++) t = t * 2 + eo[i];
  return t;
}
function sliceOf(ep) {
  let idx = 0, k = 0;
  for (let p = 0; p < 12; p++) if (ep[p] >= 8) { idx += C[p][k + 1]; k++; }
  return idx;
}
function slicePositions(idx) {
  const out = [0, 0, 0, 0];
  for (let k = 3; k >= 0; k--) {
    let p = k;
    while (C[p + 1][k + 1] <= idx) p++;
    out[k] = p;
    idx -= C[p][k + 1];
  }
  return out;
}
function cpCoord(cp) { return permToIndex(cp); }
function epCoordUD(ep) {
  return permToIndex([ep[0], ep[1], ep[2], ep[3], ep[4], ep[5], ep[6], ep[7]]);
}
function spCoord(ep) {
  return permToIndex([ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8]);
}
function decodeTwist(t) {
  const co = new Array(8);
  let sum = 0;
  for (let i = 6; i >= 0; i--) { co[i] = t % 3; sum += co[i]; t = (t / 3) | 0; }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
function decodeFlip(t) {
  const eo = new Array(12);
  let sum = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = t % 2; sum += eo[i]; t = (t / 2) | 0; }
  eo[11] = sum % 2;
  return eo;
}

// The slice coordinate of the solved cube: the four slice edges sit at the
// positions {8,9,10,11}, whose combinadic index is 494 (not 0).
const SLICE_SOLVED = 494;
let twistMove, flipMove, sliceMove, cpMove2, epMove2, spMove2;
let sliceFlipPrune, sliceTwistPrune, twistFlipPrune, cpSpPrune, epSpPrune;
function buildTables() {
  twistMove = new Int16Array(2187 * 18);
  for (let t = 0; t < 2187; t++) {
    const co = decodeTwist(t);
    for (let m = 0; m < 18; m++) {
      const M = MOVES[m];
      let nt = 0;
      for (let i = 0; i < 7; i++) nt = nt * 3 + ((co[M.cp[i]] + M.co[i]) % 3);
      twistMove[t * 18 + m] = nt;
    }
  }
  flipMove = new Int16Array(2048 * 18);
  for (let t = 0; t < 2048; t++) {
    const eo = decodeFlip(t);
    for (let m = 0; m < 18; m++) {
      const M = MOVES[m];
      let nt = 0;
      for (let i = 0; i < 11; i++) nt = nt * 2 + ((eo[M.ep[i]] + M.eo[i]) % 2);
      flipMove[t * 18 + m] = nt;
    }
  }
  sliceMove = new Int16Array(495 * 18);
  for (let s = 0; s < 495; s++) {
    const pos = slicePositions(s);
    for (let m = 0; m < 18; m++) {
      const np = [MOVES[m].epos[pos[0]], MOVES[m].epos[pos[1]],
        MOVES[m].epos[pos[2]], MOVES[m].epos[pos[3]]].sort((a, b) => a - b);
      sliceMove[s * 18 + m] = C[np[0]][1] + C[np[1]][2] + C[np[2]][3] + C[np[3]][4];
    }
  }
  cpMove2 = new Int32Array(40320 * 10); // indices reach 40319 > Int16 max
  epMove2 = new Int32Array(40320 * 10);
  spMove2 = new Int16Array(24 * 10);
  for (let c = 0; c < 40320; c++) {
    const p = indexToPerm(c, 8);
    for (let g = 0; g < 10; g++) {
      const M = MOVES[G1M[g]];
      const np = new Array(8);
      for (let i = 0; i < 8; i++) np[i] = p[M.cp[i]];
      cpMove2[c * 10 + g] = permToIndex(np);
    }
  }
  for (let e = 0; e < 40320; e++) {
    const p = indexToPerm(e, 8);
    for (let g = 0; g < 10; g++) {
      const M = MOVES[G1M[g]];
      const np = new Array(8);
      for (let i = 0; i < 8; i++) np[i] = p[M.ep[i]];
      epMove2[e * 10 + g] = permToIndex(np);
    }
  }
  for (let s = 0; s < 24; s++) {
    const p = indexToPerm(s, 4);
    for (let g = 0; g < 10; g++) {
      const M = MOVES[G1M[g]];
      const np = new Array(4);
      for (let i = 0; i < 4; i++) np[i] = p[M.ep[8 + i] - 8];
      spMove2[s * 10 + g] = permToIndex(np);
    }
  }
  // ---- pruning tables (BFS from solved)
  sliceFlipPrune = bfsPair(495, 2048, sliceMove, flipMove, SLICE_SOLVED, 0, 18);
  sliceTwistPrune = bfsPair(495, 2187, sliceMove, twistMove, SLICE_SOLVED, 0, 18);
  // (twist, flip) orientation table: tightens the phase-1 heuristic, whose
  // other two tables underestimate the true phase-1 depth by several moves.
  twistFlipPrune = bfsPair(2187, 2048, twistMove, flipMove, 0, 0, 18);
  // Combined phase-2 tables: (corner perm, slice perm) and (edge perm, slice
  // perm). Each dominates the separate tables, so phase 2 prunes much harder.
  cpSpPrune = bfsPair(40320, 24, cpMove2, spMove2, 0, 0, 10);
  epSpPrune = bfsPair(40320, 24, epMove2, spMove2, 0, 0, 10);
}
// BFS over (a, b) pairs with `moves` moves, starting from (rootA, rootB);
// tables are flat [coord*moves + move].
function bfsPair(na, nb, moveA, moveB, rootA, rootB, moves) {
  const n = na * nb;
  const d = new Uint8Array(n).fill(255);
  const qa = new Int32Array(n), qb = new Int32Array(n);
  d[rootA * nb + rootB] = 0; qa[0] = rootA; qb[0] = rootB;
  let head = 0, tail = 1;
  while (head < tail) {
    const a = qa[head], b = qb[head];
    head++;
    const dd = d[a * nb + b] + 1;
    const ab = a * moves, bb = b * moves;
    for (let m = 0; m < moves; m++) {
      const a2 = moveA[ab + m], b2 = moveB[bb + m];
      const idx = a2 * nb + b2;
      if (d[idx] === 255) { d[idx] = dd; qa[tail] = a2; qb[tail] = b2; tail++; }
    }
  }
  return d;
}

// ---------------------------------------------------------- search
// Budgets are node counts only (deterministic): the whole run gets
// TOTAL_NODES, shared across the cubes; each phase-2 attempt is capped at
// P2_CAP nodes so one bad G1 state cannot eat the run.
const TOTAL_NODES = 300000000;
const P2_CAP = 600000;
const MAX_TOTAL = 26; // first solution may be this long; then we only improve

let nodes = 0;        // nodes spent so far in this run
let nodeCap = 0;      // absolute node cap for the cube being solved
let p2nodes = 0;      // nodes spent in the current phase-2 attempt
let abortedGlobal = false;
let bestLen = 27;
let bestPath = null;
let foundDepth = -1;
let tw = 0, fl = 0, sl = 0;     // phase-1 coordinates of the current node
let c2 = 0, e2 = 0, s2 = 0;     // phase-2 coordinates of the current G1 state
let initCp = null, initEp = null;
const path1 = new Array(15);
const path2 = new Array(27);
const failCache = new Map(); // G1 state key -> largest phase-2 limit proven to fail
const rpCp = new Array(8), rpEp = new Array(12), rpTmp = new Array(12);

function h1() {
  const a = sliceFlipPrune[sl * 2048 + fl];
  const b = sliceTwistPrune[sl * 2187 + tw];
  const c = twistFlipPrune[tw * 2048 + fl];
  return a > b ? (a > c ? a : c) : (b > c ? b : c);
}
function h2() {
  const a = cpSpPrune[c2 * 24 + s2];
  const b = epSpPrune[e2 * 24 + s2];
  return a > b ? a : b;
}
// Phase-2 coordinates of the G1 state reached by path1[0..depth).
function g1coords(depth) {
  for (let j = 0; j < 8; j++) rpCp[j] = initCp[j];
  for (let j = 0; j < 12; j++) rpEp[j] = initEp[j];
  for (let i = 0; i < depth; i++) {
    const M = MOVES[path1[i]];
    for (let j = 0; j < 8; j++) rpTmp[j] = rpCp[M.cp[j]];
    for (let j = 0; j < 8; j++) rpCp[j] = rpTmp[j];
    for (let j = 0; j < 12; j++) rpTmp[j] = rpEp[M.ep[j]];
    for (let j = 0; j < 12; j++) rpEp[j] = rpTmp[j];
  }
  return [cpCoord(rpCp), epCoordUD(rpEp), spCoord(rpEp)];
}
// Phase-2 IDA* from the current G1 state (c2,e2,s2). Returns 1 solved, 0 fail, 2 abort.
function dfs2(depth, limit, lastFace) {
  nodes++; p2nodes++;
  if (nodes > nodeCap || p2nodes > P2_CAP) {
    if (nodes > nodeCap) abortedGlobal = true;
    return 2;
  }
  if (c2 === 0 && e2 === 0 && s2 === 0) { foundDepth = depth; return 1; }
  if (depth === limit) return 0;
  if (depth + h2() > limit) return 0;
  const cb = c2 * 10, eb = e2 * 10, sb = s2 * 10;
  for (let g = 0; g < 10; g++) {
    const f = (G1M[g] / 3) | 0;
    if (f === lastFace) continue;
    if (f === (lastFace ^ 3) && f < lastFace) continue;
    const oc = c2, oe = e2, os = s2;
    c2 = cpMove2[cb + g]; e2 = epMove2[eb + g]; s2 = spMove2[sb + g];
    path2[depth] = G1M[g];
    const r = dfs2(depth + 1, limit, f);
    c2 = oc; e2 = oe; s2 = os;
    if (r !== 0) return r;
  }
  return 0;
}
// Try phase 2 from the current G1 state, looking for a total under bestLen.
// Returns 1 if bestLen/bestPath improved, 0 if not, 2 if the run budget is gone.
function tryPhase2(d1, limit2) {
  const key = c2 * 967680 + e2 * 24 + s2;
  const fc = failCache.get(key);
  if (fc !== undefined && fc >= limit2) return 0;
  const h = h2();
  p2nodes = 0; // per-call cap (not per limit): one G1 state must not eat the run
  for (let lim = h; lim <= limit2; lim++) {
    foundDepth = -1;
    const r = dfs2(0, lim, -1);
    if (r === 1) {
      bestLen = d1 + foundDepth;
      bestPath = path1.slice(0, d1).concat(path2.slice(0, foundDepth));
      return 1;
    }
    if (r === 2) return abortedGlobal ? 2 : 0;
  }
  failCache.set(key, limit2);
  return 0;
}
// Phase-1 IDA* to depth `limit`. Returns 2 if the run budget is gone.
function dfs1(depth, limit, lastFace) {
  nodes++;
  if (nodes > nodeCap) { abortedGlobal = true; return 2; }
  if (tw === 0 && fl === 0 && sl === SLICE_SOLVED) {
    const g = g1coords(depth);
    c2 = g[0]; e2 = g[1]; s2 = g[2];
    if (depth + h2() < bestLen) {
      const r = tryPhase2(depth, bestLen - 1 - depth);
      if (r === 2) return 2;
    }
  }
  if (depth === limit) return 0;
  const h = h1();
  if (depth + h > limit) return 0;
  if (depth + h >= bestLen) return 0;
  const tb = tw * 18, fb = fl * 18, sb = sl * 18;
  for (let oi = 0; oi < 18; oi++) {
    const m = ORDER1[oi];
    const f = (m / 3) | 0;
    if (f === lastFace) continue;
    if (f === (lastFace ^ 3) && f < lastFace) continue;
    const otw = tw, ofl = fl, osl = sl;
    tw = twistMove[tb + m]; fl = flipMove[fb + m]; sl = sliceMove[sb + m];
    path1[depth] = m;
    const r = dfs1(depth + 1, limit, f);
    tw = otw; fl = ofl; sl = osl;
    if (r === 2) return 2;
  }
  return 0;
}
function solveCube(facelets, cap) {
  nodeCap = cap;
  abortedGlobal = false;
  bestLen = MAX_TOTAL + 1;
  bestPath = null;
  const st = fromFacelets(facelets);
  initCp = st.cp; initEp = st.ep;
  tw = twistOf(st.co); fl = flipOf(st.eo); sl = sliceOf(st.ep);
  const start = h1();
  for (let d1 = start; d1 <= 12; d1++) {
    if (abortedGlobal || d1 >= bestLen) break;
    dfs1(0, d1, -1);
  }
  if (bestPath === null) {
    // Emergency fallback: longer phase 1 and phase 2, so the cube is answered.
    bestLen = 31;
    nodeCap = nodes + 3000000;
    for (let d1 = 13; d1 <= 14 && !abortedGlobal; d1++) {
      dfs1(0, d1, -1);
      if (bestPath !== null) break;
    }
  }
  return bestPath;
}

// ---------------------------------------------------------- main
function main() {
  buildTables();
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  const ids = readdirSync(I).sort();
  for (let i = 0; i < ids.length; i++) {
    const id = ids[i];
    const cube = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    const left = ids.length - i;
    const cap = nodes + Math.floor((TOTAL_NODES - nodes) / left);
    const path = solveCube(cube, cap);
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'),
      path ? path.map((m) => MNAME[m]).join(' ') + '\n' : '\n');
  }
}
if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) main();

export { fromFacelets, toFacelets, isSolved, applyMove, parseMoves, MOVES, MNAME,
  twistOf, flipOf, sliceOf, cpCoord, epCoordUD, spCoord, buildTables, solveCube,
  twistMove, flipMove, sliceMove, sliceFlipPrune, sliceTwistPrune, twistFlipPrune };

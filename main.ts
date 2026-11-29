// Rubik's Cube solver — from-scratch Kociemba two-phase search, round 2.
//
// Design (my own implementation, written from algorithmic knowledge):
//  * Cubie state: corner permutation/orientation (8) + edge permutation/orientation (12).
//  * Phase 1 reaches the subgroup G1 (corners oriented, edges oriented, UD-slice
//    edges in the slice) using coordinates twist (3^7), flip (2^11), slice (11880).
//  * Phase 2 finishes inside G1 using corner permutation (8!), UD-edge
//    permutation (8!) and slice permutation (4!), with the 10 G1 moves.
//  * Both phases are IDA* (iterative deepening A*) over pruning tables built at
//    runtime by breadth-first search from the solved state. All tables are
//    derived at startup from the move tables below — nothing is shipped.
//  * Round 2 (near-optimal search): phase 1 is enumerated EXHAUSTIVELY to each
//    depth (up to a fixed node cap) instead of taking the first few solutions;
//    every phase-1 solution is ranked by its exact phase-2 lower bound and the
//    most promising are solved with an OPTIMAL phase 2, made cheap by an exact
//    phase-2 table (every G1 state within 7 moves of solved, built by BFS).
//    Pre-moves (one quarter turn on each face, both directions) solve the
//    pre-moved cube and prepend the pre-move, reaching solutions one effective
//    phase-1 depth deeper. The search runs from all 24 cube rotations (and the
//    inverse state), keeping the shortest solution found. Work is budgeted by
//    fixed node counts, never by the wall clock, so two runs are byte-identical.
//  * Move strings use the half-turn metric: U, U2, U' each count one move.
//
// Input:  /input/<id>/cube.txt (54 letters, Kociemba order U,R,F,D,L,B), or
//         $MAKEFUN_INPUT_DIR for local runs.
// Output: /output/<id>/solution.txt (moves separated by whitespace), or
//         $MAKEFUN_OUTPUT_DIR for local runs.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';
const OPP = [3, 4, 5, 0, 1, 2]; // opposite face of U,R,F,D,L,B
const MOVE_NAME = [];
for (let f = 0; f < 6; f++) for (let p = 0; p < 3; p++) MOVE_NAME.push(FACES[f] + ['', '2', "'"][p]);

// Quarter-turn cubie tables, one per face (U,R,F,D,L,B), in the convention
// new.cp[i] = old.cp[cp[i]], new.co[i] = (old.co[cp[i]] + co[i]) % 3 (and the
// same for edges mod 2). These are the geometric facts of a 3x3x3: a clockwise
// quarter turn of the named face as seen looking at that face.
const QT = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// Facelet indices (Kociemba order: U 0-8, R 9-17, F 18-26, D 27-35, L 36-44, B 45-53),
// row-major as each face is seen from outside, U up, F at the bottom of U / top of D.
// Corner positions URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB; edge positions
// UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR.
const CORNER_FL = [[8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11], [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51]];
const EDGE_FL = [[5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25], [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14]];
const CORNER_COL = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COL = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

const _tcp = new Array(8); const _tco = new Array(8);
const _tep = new Array(12); const _teo = new Array(12);

// Apply move m (face*3+power: power 0 quarter, 1 half, 2 counter-quarter) to
// cubie arrays in place.
function applyMove(cp, co, ep, eo, m) {
  const q = QT[(m / 3) | 0];
  const reps = (m % 3) + 1;
  for (let r = 0; r < reps; r++) {
    for (let i = 0; i < 8; i++) { _tcp[i] = cp[q.cp[i]]; _tco[i] = (co[q.cp[i]] + q.co[i]) % 3; }
    for (let i = 0; i < 8; i++) { cp[i] = _tcp[i]; co[i] = _tco[i]; }
    for (let i = 0; i < 12; i++) { _tep[i] = ep[q.ep[i]]; _teo[i] = (eo[q.ep[i]] + q.eo[i]) & 1; }
    for (let i = 0; i < 12; i++) { ep[i] = _tep[i]; eo[i] = _teo[i]; }
  }
}

function applyMoves(cp, co, ep, eo, moves) {
  for (let i = 0; i < moves.length; i++) applyMove(cp, co, ep, eo, moves[i]);
}

function isSolved(cp, co, ep, eo) {
  for (let i = 0; i < 8; i++) if (cp[i] !== i || co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (ep[i] !== i || eo[i] !== 0) return false;
  return true;
}

function toFacelets(cp, co, ep, eo) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FL[i][(n + co[i]) % 3]] = CORNER_COL[cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FL[i][(n + eo[i]) % 2]] = EDGE_COL[ep[i]][n];
  return out.join('');
}

// Parse a 54-letter facelet string into cubie arrays. Returns false on bad input.
function fromFacelets(s, cp, co, ep, eo) {
  if (typeof s !== 'string' || s.length !== 54) return false;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return false;
  const seenC = new Array(8).fill(false);
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FL[i][ori]] !== 'U' && s[CORNER_FL[i][ori]] !== 'D') ori++;
    if (ori === 3) return false;
    const c0 = s[CORNER_FL[i][ori]];
    const c1 = s[CORNER_FL[i][(ori + 1) % 3]];
    const c2 = s[CORNER_FL[i][(ori + 2) % 3]];
    let j = -1;
    for (let k = 0; k < 8; k++) if (CORNER_COL[k][0] === c0 && CORNER_COL[k][1] === c1 && CORNER_COL[k][2] === c2) { j = k; break; }
    if (j < 0 || seenC[j]) return false;
    seenC[j] = true;
    cp[i] = j; co[i] = ori;
  }
  const seenE = new Array(12).fill(false);
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FL[i][0]]; const b = s[EDGE_FL[i][1]];
    let j = -1; let o = 0;
    for (let k = 0; k < 12; k++) if (EDGE_COL[k][0] === a && EDGE_COL[k][1] === b) { j = k; break; }
    if (j < 0) {
      for (let k = 0; k < 12; k++) if (EDGE_COL[k][0] === b && EDGE_COL[k][1] === a) { j = k; break; }
      o = 1;
    }
    if (j < 0 || seenE[j]) return false;
    seenE[j] = true;
    ep[i] = j; eo[i] = o;
  }
  return toFacelets(cp, co, ep, eo) === s;
}

// ---------- Coordinates ----------
// twist: co[0..6] as a base-3 number (co[7] follows from the twist sum).
// flip:  eo[0..10] as a base-2 number (eo[11] follows from the flip parity).
// slice: where the four UD-slice edges (FR,FL,BL,BR = 8..11) sit among the 12
//   edge positions: combination index (0..494) * 24 + permutation index (0..23).
// cp:    corner permutation as a factorial (Lehmer) number, 0..40319.
// ep:    permutation of the eight UD edges (0..7) at positions 0..7, 0..40319.
// sp:    permutation of the four slice edges at positions 8..11, 0..23.
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK.push(new Array(5).fill(0));
  CNK[n][0] = 1;
  for (let k = 1; k <= 4 && k <= n; k++) CNK[n][k] = CNK[n - 1][k - 1] + (CNK[n - 1][k] || 0);
}

function twistOf(co) { let t = 0; for (let i = 6; i >= 0; i--) t = t * 3 + co[i]; return t; }
function twistTo(t, co) { let s = 0; for (let i = 0; i < 7; i++) { co[i] = t % 3; s += co[i]; t = (t / 3) | 0; } co[7] = (3 - (s % 3)) % 3; }
function flipOf(eo) { let f = 0; for (let i = 10; i >= 0; i--) f = f * 2 + eo[i]; return f; }
function flipTo(f, eo) { let s = 0; for (let i = 0; i < 11; i++) { eo[i] = f & 1; s += eo[i]; f >>= 1; } eo[11] = (2 - (s & 1)) & 1; }

function sliceOf(ep) {
  const pos = []; const perm = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) { pos.push(i); perm.push(ep[i] - 8); }
  // Combination index in colex order over the reversed positions, so the
  // solved subset [8,9,10,11] maps to 0.
  let ci = 0;
  for (let j = 0; j < 4; j++) ci += CNK[11 - pos[3 - j]][j + 1];
  let pi = 0;
  for (let j = 0; j < 3; j++) { let c = 0; for (let k = j + 1; k < 4; k++) if (perm[k] < perm[j]) c++; pi += c * FACT[3 - j]; }
  return ci * 24 + pi;
}
function sliceTo(s, ep) {
  let ci = (s / 24) | 0; let pi = s % 24;
  const digits = [0, 1, 2, 3]; const perm = [0, 0, 0, 0];
  for (let j = 0; j < 4; j++) { const f = FACT[3 - j]; const d = (pi / f) | 0; pi -= d * f; perm[j] = digits.splice(d, 1)[0]; }
  const pos = [0, 0, 0, 0];
  for (let j = 3; j >= 0; j--) {
    let n = j;
    while (n + 1 <= 12 && CNK[n + 1][j + 1] <= ci) n++;
    pos[3 - j] = 11 - n; ci -= CNK[n][j + 1];
  }
  let oi = 0;
  for (let i = 0; i < 12; i++) {
    let isSlice = false;
    for (let j = 0; j < 4; j++) if (pos[j] === i) { ep[i] = perm[j] + 8; isSlice = true; break; }
    if (!isSlice) { ep[i] = oi; oi++; }
  }
}

function permRank(p, n) {
  let r = 0;
  for (let i = 0; i < n; i++) { let c = 0; for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++; r += c * FACT[n - 1 - i]; }
  return r;
}
function permUnrank(r, n, p) {
  const digits = [];
  for (let i = 0; i < n; i++) digits.push(i);
  for (let i = 0; i < n; i++) { const f = FACT[n - 1 - i]; const d = (r / f) | 0; r -= d * f; p[i] = digits.splice(d, 1)[0]; }
}
function cpOf(cp) { return permRank(cp, 8); }
function epOf(ep) { let p = new Array(8); for (let i = 0; i < 8; i++) p[i] = ep[i]; return permRank(p, 8); }
function spOf(ep) { let p = new Array(4); for (let i = 0; i < 4; i++) p[i] = ep[8 + i] - 8; return permRank(p, 4); }

// ---------- Move tables (built at startup by applying each move to a decoded state) ----------
const NTWIST = 2187, NFLIP = 2048, NSLICE = 11880, NCP = 40320, NEP = 40320, NSP = 24;
let TWIST_MOVE, FLIP_MOVE, SLICE_MOVE, SLICE_COMB_MOVE, CP_MOVE, EP_MOVE, SP_MOVE;
let TWIST_PRUN, FLIP_PRUN, SLICE_PRUN, SLICE_COMB_PRUN, CP_PRUN, EP_PRUN, SP_PRUN;
let CP_SP_PRUN, EP_SP_PRUN; // combined phase-2 pruning: (corner perm, slice perm) and (UD-edge perm, slice perm)
let FLIP_SC_PRUN, TWIST_SC_PRUN; // combined phase-1 pruning: (flip, slice-comb) and (twist, slice-comb)

function buildMoveTables() {
  TWIST_MOVE = new Uint16Array(NTWIST * 18);
  FLIP_MOVE = new Uint16Array(NFLIP * 18);
  SLICE_MOVE = new Uint16Array(NSLICE * 18);
  CP_MOVE = new Uint16Array(NCP * 10);
  EP_MOVE = new Uint16Array(NEP * 10);
  SP_MOVE = new Uint8Array(NSP * 10);
  const cp = [0, 1, 2, 3, 4, 5, 6, 7]; const co = [0, 0, 0, 0, 0, 0, 0, 0];
  const ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]; const eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  const P2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U U2 U' D D2 D' R2 L2 F2 B2
  for (let t = 0; t < NTWIST; t++) {
    twistTo(t, co);
    for (let i = 0; i < 8; i++) cp[i] = i;
    for (let m = 0; m < 18; m++) {
      const c2 = co.slice(); applyMove(cp.slice(), c2, ep.slice(), eo.slice(), m);
      TWIST_MOVE[t * 18 + m] = twistOf(c2);
    }
  }
  for (let f = 0; f < NFLIP; f++) {
    flipTo(f, eo);
    for (let m = 0; m < 18; m++) {
      const e2 = eo.slice(); applyMove(cp.slice(), co.slice(), ep.slice(), e2, m);
      FLIP_MOVE[f * 18 + m] = flipOf(e2);
    }
  }
  for (let s = 0; s < NSLICE; s++) {
    sliceTo(s, ep);
    for (let m = 0; m < 18; m++) {
      const e2 = ep.slice(); applyMove(cp.slice(), co.slice(), e2, eo.slice(), m);
      SLICE_MOVE[s * 18 + m] = sliceOf(e2);
    }
  }
  // Slice-combination move table: where the slice edges sit (495 combinations),
  // ignoring their order. Phase 1 only needs the edges in the slice, in any order.
  SLICE_COMB_MOVE = new Uint16Array(495 * 18);
  for (let ci = 0; ci < 495; ci++) {
    sliceTo(ci * 24, ep);
    for (let m = 0; m < 18; m++) {
      const e2 = ep.slice(); applyMove(cp.slice(), co.slice(), e2, eo.slice(), m);
      SLICE_COMB_MOVE[ci * 18 + m] = (sliceOf(e2) / 24) | 0;
    }
  }
  for (let c = 0; c < NCP; c++) {
    permUnrank(c, 8, cp);
    for (let k = 0; k < 10; k++) {
      const c2 = cp.slice(); applyMove(c2, co.slice(), ep.slice(), eo.slice(), P2[k]);
      CP_MOVE[c * 10 + k] = cpOf(c2);
    }
  }
  for (let e = 0; e < NEP; e++) {
    permUnrank(e, 8, ep);
    for (let i = 8; i < 12; i++) ep[i] = i;
    for (let k = 0; k < 10; k++) {
      const e2 = ep.slice(); applyMove(cp.slice(), co.slice(), e2, eo.slice(), P2[k]);
      EP_MOVE[e * 10 + k] = epOf(e2);
    }
  }
  for (let s = 0; s < NSP; s++) {
    permUnrank(s, 4, ep);
    for (let i = 0; i < 4; i++) ep[8 + i] = ep[i] + 8;
    for (let i = 0; i < 8; i++) ep[i] = i;
    for (let k = 0; k < 10; k++) {
      const e2 = ep.slice(); applyMove(cp.slice(), co.slice(), e2, eo.slice(), P2[k]);
      SP_MOVE[s * 10 + k] = spOf(e2);
    }
  }
}

// Breadth-first pruning table: distance from the solved coordinate (0).
function buildPrune(moveTable, n, nMoves) {
  const pr = new Int8Array(n).fill(-1);
  pr[0] = 0;
  const q = new Int32Array(n);
  let head = 0; let tail = 0;
  q[tail++] = 0;
  while (head < tail) {
    const s = q[head++];
    const d = pr[s] + 1;
    const base = s * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const ns = moveTable[base + m];
      if (pr[ns] < 0) { pr[ns] = d; q[tail++] = ns; }
    }
  }
  return pr;
}

function buildTables() {
  buildMoveTables();
  TWIST_PRUN = buildPrune(TWIST_MOVE, NTWIST, 18);
  FLIP_PRUN = buildPrune(FLIP_MOVE, NFLIP, 18);
  SLICE_PRUN = buildPrune(SLICE_MOVE, NSLICE, 18);
  SLICE_COMB_PRUN = buildPrune(SLICE_COMB_MOVE, 495, 18);
  CP_PRUN = buildPrune(CP_MOVE, NCP, 10);
  EP_PRUN = buildPrune(EP_MOVE, NEP, 10);
  SP_PRUN = buildPrune(SP_MOVE, NSP, 10);
  CP_SP_PRUN = buildPrunePair(CP_MOVE, SP_MOVE, NCP, NSP, 10);
  EP_SP_PRUN = buildPrunePair(EP_MOVE, SP_MOVE, NEP, NSP, 10);
  FLIP_SC_PRUN = buildPrunePair(FLIP_MOVE, SLICE_COMB_MOVE, NFLIP, 495, 18);
  TWIST_SC_PRUN = buildPrunePair(TWIST_MOVE, SLICE_COMB_MOVE, NTWIST, 495, 18);
  buildP2T();
}

// ---------- Exact phase-2 table ----------
// Every G1 state within P2T_DEPTH G1-moves of solved, with the move sequence
// that reaches it FROM solved, packed base-11 (digit k+1 = phase-2 move k).
// Key: (cp*40320 + ep)*24 + sp. Built once by breadth-first search, so the
// first visit to a state is its shortest sequence. The phase-2 search uses
// it to finish exactly whenever the remaining depth is <= P2T_DEPTH: one map
// lookup replaces a whole subtree, and the stored sequence is inverted
// (reversed, each move inverted) to get the moves that solve the state.
const P2T_DEPTH = 7;
const P2_INV = [2, 1, 0, 5, 4, 3, 6, 7, 8, 9]; // inverse of a phase-2 move index
let P2T = null;
function buildP2T() {
  P2T = new Map();
  P2T.set(0, 0);
  const P2F = [0, 0, 0, 3, 3, 3, 1, 4, 2, 5]; // face of phase-2 move k
  const qCp = [0]; const qEp = [0]; const qSp = [0]; const qSeq = [0];
  let head = 0;
  while (head < qCp.length) {
    const cp = qCp[head]; const ep = qEp[head]; const sp = qSp[head]; const seq = qSeq[head];
    head++;
    let len = 0; let s = seq;
    while (s > 0) { len++; s = (s / 11) | 0; }
    if (len >= P2T_DEPTH) continue;
    let lastF = -1; let secondF = -1;
    if (len > 0) {
      let t = seq; lastF = P2F[(t % 11) - 1]; t = (t / 11) | 0;
      if (t > 0) secondF = P2F[(t % 11) - 1];
    }
    for (let k = 0; k < 10; k++) {
      const f = P2F[k];
      if (f === lastF) continue;
      if (f === OPP[lastF] && f === secondF) continue;
      const ncp = CP_MOVE[cp * 10 + k]; const nep = EP_MOVE[ep * 10 + k]; const nsp = SP_MOVE[sp * 10 + k];
      const key = (ncp * 40320 + nep) * 24 + nsp;
      if (!P2T.has(key)) {
        const ns = seq * 11 + (k + 1);
        P2T.set(key, ns);
        qCp.push(ncp); qEp.push(nep); qSp.push(nsp); qSeq.push(ns);
      }
    }
  }
}

// Breadth-first pruning over a pair of coordinates (a, b) with nMoves moves:
// state index a * nB + b. Much stronger than the max of the two separate
// tables, because it sees how the two coordinates move together.
function buildPrunePair(moveA, moveB, nA, nB, nMoves) {
  const n = nA * nB;
  const pr = new Int8Array(n).fill(-1);
  pr[0] = 0;
  const q = new Int32Array(n);
  let head = 0; let tail = 0;
  q[tail++] = 0;
  while (head < tail) {
    const s = q[head++];
    const a = (s / nB) | 0; const b = s % nB;
    const d = pr[s] + 1;
    for (let k = 0; k < nMoves; k++) {
      const ns = moveA[a * nMoves + k] * nB + moveB[b * nMoves + k];
      if (pr[ns] < 0) { pr[ns] = d; q[tail++] = ns; }
    }
  }
  return pr;
}

// ---------- Search ----------
// Deterministic work budget: every depth-first node visit consumes one unit.
// When the budget is spent the search throws BUDGET_OUT, caught by the caller.
// No clock is ever read.
const BUDGET_OUT = {};
const P2MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U U2 U' D D2 D' R2 L2 F2 B2 (indices into the 18 moves)

// Phase-1 depth-first search. Collects solutions of length exactly maxDepth
// (a path that reaches G1 earlier keeps walking: it can only re-enter G1 at
// the same or greater length, and the caller only keeps exact-length ones).
// sols: array to append move arrays to; cap: max solutions to collect.
function p1DFS(t, f, s, depth, maxDepth, lastFace, secondLast, path, sols, cap, budget) {
  if (++budget.used > budget.max) throw BUDGET_OUT;
  if (depth === maxDepth) {
    // In G1 when corners and edges are oriented and the slice edges sit in
    // the slice (combination 0); their order inside the slice is free.
    if (t === 0 && f === 0 && ((s / 24) | 0) === 0) sols.push(path.slice(0, depth));
    return;
  }
  const rem = maxDepth - depth;
  const sc = (s / 24) | 0;
  let h = FLIP_SC_PRUN[f * 495 + sc];
  const ht = TWIST_SC_PRUN[t * 495 + sc];
  if (ht > h) h = ht;
  if (h > rem) return;
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    if (face === OPP[lastFace] && face === secondLast) continue;
    path[depth] = m;
    p1DFS(TWIST_MOVE[t * 18 + m], FLIP_MOVE[f * 18 + m], SLICE_MOVE[s * 18 + m],
      depth + 1, maxDepth, face, lastFace, path, sols, cap, budget);
    if (sols.length >= cap) return;
  }
}

// Phase-2 depth-first search to an exact depth. Returns the move array or null.
// When the remaining depth is within the exact table, one lookup settles the
// node: the table knows the exact distance of the state (or that it is
// further than the table reaches), so no subtree is explored at all.
function p2DFS(cp, ep, sp, depth, maxDepth, lastFace, secondLast, path, budget) {
  if (++budget.used > budget.max) throw BUDGET_OUT;
  const rem = maxDepth - depth;
  if (rem <= P2T_DEPTH) {
    const seq = P2T.get((cp * 40320 + ep) * 24 + sp);
    if (seq === undefined) return null;
    let len = 0; let s = seq;
    while (s > 0) { len++; s = (s / 11) | 0; }
    if (len > rem) return null;
    // The table stores the sequence FROM solved; invert it (the stored
    // digits come out last-move-first, so reversing them both reverses the
    // order and, with each move inverted, gives the solving sequence).
    const digs = [];
    s = seq;
    while (s > 0) { digs.push((s % 11) - 1); s = (s / 11) | 0; }
    for (let i = 0; i < len; i++) path[depth + i] = P2MOVES[P2_INV[digs[i]]];
    return path.slice(0, depth + len);
  }
  if (depth === maxDepth) return (cp === 0 && ep === 0 && sp === 0) ? path.slice(0, depth) : null;
  let h = CP_SP_PRUN[cp * 24 + sp];
  const he = EP_SP_PRUN[ep * 24 + sp];
  if (he > h) h = he;
  if (h > rem) return null;
  for (let k = 0; k < 10; k++) {
    const m = P2MOVES[k];
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    if (face === OPP[lastFace] && face === secondLast) continue;
    path[depth] = m;
    const r = p2DFS(CP_MOVE[cp * 10 + k], EP_MOVE[ep * 10 + k], SP_MOVE[sp * 10 + k],
      depth + 1, maxDepth, face, lastFace, path, budget);
    if (r !== null) return r;
  }
  return null;
}

// Phase-2 iterative deepening from its lower bound up to maxD2. lastFace /
// secondLast are the final two faces of the phase-1 prefix (the phase-2
// search must not repeat the last face first).
function p2Solve(cp, ep, sp, maxD2, budget, lastFace, secondLast) {
  let lb = CP_SP_PRUN[cp * 24 + sp];
  const he = EP_SP_PRUN[ep * 24 + sp];
  if (he > lb) lb = he;
  const path = new Array(24);
  for (let d2 = lb; d2 <= maxD2; d2++) {
    const r = p2DFS(cp, ep, sp, 0, d2, lastFace, secondLast, path, budget);
    if (r !== null) return r;
  }
  return null;
}

// Solve one oriented cube state (cubie arrays) within the given node budget
// (a per-view budget object {used, max}). bestLen is the length of the best
// solution found so far anywhere (99 if none): only totals below it are
// worth pursuing, and the search tightens as it improves. Returns the
// shortest two-phase solution found, or null.
// Unlike a first-few-candidates search, this enumerates phase 1 exhaustively
// to each depth (up to the node cap), evaluates EVERY phase-1 solution by its
// exact phase-2 lower bound, and runs the (table-assisted, optimal) phase-2
// search on the most promising candidates first.
function solveView(cp0, co0, ep0, eo0, budget, maxD1, solsPerDepth, p1Cap, p2Cap, bestLen) {
  const t0 = twistOf(co0); const f0 = flipOf(eo0); const s0 = sliceOf(ep0);
  const sc0 = (s0 / 24) | 0;
  let lb1 = FLIP_SC_PRUN[f0 * 495 + sc0];
  const ht0 = TWIST_SC_PRUN[t0 * 495 + sc0];
  if (ht0 > lb1) lb1 = ht0;
  let best = null;
  let bestL = bestLen;
  const path = new Array(24);
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
  for (let d1 = lb1; d1 <= maxD1; d1++) {
    if (d1 >= bestL) break;
    if (budget.used >= budget.max) return best;
    const sols = [];
    const savedMax = budget.max;
    budget.max = Math.min(budget.max, budget.used + p1Cap);
    try {
      p1DFS(t0, f0, s0, 0, d1, -1, -1, path, sols, solsPerDepth, budget);
    } catch (e) { if (e !== BUDGET_OUT) throw e; }
    budget.max = savedMax;
    // Rank this depth's phase-1 solutions by their phase-2 lower bound and
    // try the most promising first: a solution whose phase-2 lower bound is
    // already too big can never improve the best total.
    const p2Start = budget.used;
    const cands = [];
    for (let si = 0; si < sols.length; si++) {
      const s1 = sols[si];
      for (let i = 0; i < 8; i++) { cp[i] = cp0[i]; co[i] = co0[i]; }
      for (let i = 0; i < 12; i++) { ep[i] = ep0[i]; eo[i] = eo0[i]; }
      applyMoves(cp, co, ep, eo, s1);
      const c = cpOf(cp); const e = epOf(ep); const sp = spOf(ep);
      let lb2 = CP_SP_PRUN[c * 24 + sp];
      const he2 = EP_SP_PRUN[e * 24 + sp];
      if (he2 > lb2) lb2 = he2;
      if (d1 + lb2 >= bestL) continue;
      cands.push({ s1, c, e, sp, lb2, lastF: (s1[s1.length - 1] / 3) | 0, secondF: s1.length > 1 ? ((s1[s1.length - 2] / 3) | 0) : -1 });
    }
    cands.sort((a, b) => a.lb2 - b.lb2);
    for (let ci = 0; ci < cands.length; ci++) {
      if (budget.used - p2Start > P2_DEPTH_CAP) break;
      const cd = cands[ci];
      // Phase 2 never needs more than 14 moves for a useful candidate: a
      // longer phase 2 cannot beat the best total once one is known, and
      // before any is known a 14-move phase 2 already seeds a total.
      const maxD2 = Math.min(bestL - 1 - d1, 14);
      if (cd.lb2 > maxD2) continue;
      let s2 = null;
      const savedMax2 = budget.max;
      budget.max = Math.min(budget.max, budget.used + p2Cap);
      try { s2 = p2Solve(cd.c, cd.e, cd.sp, maxD2, budget, cd.lastF, cd.secondF); }
      catch (err) { if (err !== BUDGET_OUT) throw err; }
      budget.max = savedMax2;
      if (s2 !== null) {
        const total = simplifyMoves(cd.s1.concat(s2));
        if (total.length < bestL) { best = total; bestL = total.length; }
      }
      if (budget.used >= budget.max) return best;
    }
  }
  return best;
}

// ---------- Whole-cube rotations ----------
// Each facelet is located by a 3D position and an outward normal, built from
// the face's normal, up and right directions (row-major, seen from outside).
const FACE_N = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
const FACE_U = [[0, 0, -1], [0, 1, 0], [0, 1, 0], [0, 0, 1], [0, 1, 0], [0, 1, 0]];
const FACE_R = [[1, 0, 0], [0, 0, -1], [1, 0, 0], [1, 0, 0], [0, 0, 1], [-1, 0, 0]];
const _posKey = new Map();
for (let i = 0; i < 54; i++) {
  const f = (i / 9) | 0; const local = i % 9; const row = (local / 3) | 0; const col = local % 3;
  const n = FACE_N[f]; const u = FACE_U[f]; const r = FACE_R[f];
  const px = n[0] + (col - 1) * r[0] + (1 - row) * u[0];
  const py = n[1] + (col - 1) * r[1] + (1 - row) * u[1];
  const pz = n[2] + (col - 1) * r[2] + (1 - row) * u[2];
  _posKey.set(px + ',' + py + ',' + pz + '|' + n[0] + ',' + n[1] + ',' + n[2], i);
}
function rotVec(rot, v) {
  const x = v[0]; const y = v[1]; const z = v[2];
  if (rot === 0) return [x, -z, y]; // quarter turn about +x (right-hand rule)
  return [z, y, -x]; // quarter turn about +y
}
// Facelet permutation for a rotation: new[j] = old[perm[j]].
function rotPerm(rot) {
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    const f = (i / 9) | 0; const local = i % 9; const row = (local / 3) | 0; const col = local % 3;
    const n = FACE_N[f]; const u = FACE_U[f]; const r = FACE_R[f];
    const p = [n[0] + (col - 1) * r[0] + (1 - row) * u[0], n[1] + (col - 1) * r[1] + (1 - row) * u[1], n[2] + (col - 1) * r[2] + (1 - row) * u[2]];
    const rp = rotVec(rot, p); const rn = rotVec(rot, n);
    perm[_posKey.get(rp[0] + ',' + rp[1] + ',' + rp[2] + '|' + rn[0] + ',' + rn[1] + ',' + rn[2])] = i;
  }
  return perm;
}
function composePerm(p, q) { // apply p, then q: r[k] = p[q[k]]
  const r = new Array(54);
  for (let k = 0; k < 54; k++) r[k] = p[q[k]];
  return r;
}
// All 24 rotations: group generated by the x and y quarter turns.
function buildRotations() {
  const gx = rotPerm(0); const gy = rotPerm(1);
  const seen = new Map();
  const rots = [];
  const queue = [new Array(54).fill(0).map((_, i) => i)];
  seen.set(queue[0].join(','), 0);
  while (queue.length > 0) {
    const cur = queue.shift();
    rots.push(cur);
    for (const g of [gx, gy]) {
      const nxt = composePerm(cur, g);
      const key = nxt.join(',');
      if (!seen.has(key)) { seen.set(key, 1); queue.push(nxt); }
    }
  }
  return rots;
}
let ROTATIONS = null;
let ROT_FACE_INV = null; // ROT_FACE_INV[r][f] = face that rotation r maps f back from
function buildRotationFaceMaps() {
  ROT_FACE_INV = [];
  for (const perm of ROTATIONS) {
    // Face f's normal moves with the rotation: find where facelet 9*f+4 lands.
    const faceMap = new Array(6);
    for (let f = 0; f < 6; f++) {
      // The centre facelet of face f sits at perm position j where perm[j] = 9*f+4.
      let j = -1;
      for (let k = 0; k < 54; k++) if (perm[k] === 9 * f + 4) { j = k; break; }
      faceMap[f] = (j / 9) | 0;
    }
    const inv = new Array(6);
    for (let f = 0; f < 6; f++) inv[faceMap[f]] = f;
    ROT_FACE_INV.push(inv);
  }
}

function rotateState(cp, co, ep, eo, perm) {
  const s = toFacelets(cp, co, ep, eo);
  const t = new Array(54);
  for (let j = 0; j < 54; j++) t[j] = s[perm[j]];
  // The rotated cube's centres are permuted, so relabel its colours by the
  // face each colour's centre now sits on; the result parses as a cube in the
  // rotated frame (faces renamed by the rotation's face map).
  const faceOfColour = {};
  for (let f = 0; f < 6; f++) faceOfColour[t[9 * f + 4]] = FACES[f];
  const t2 = t.map((ch) => faceOfColour[ch]).join('');
  const c2 = new Array(8); const o2 = new Array(8); const e2 = new Array(12); const f2 = new Array(12);
  if (!fromFacelets(t2, c2, o2, e2, f2)) return null;
  return [c2, o2, e2, f2];
}
function unrotateMoves(moves, rotIdx) {
  const inv = ROT_FACE_INV[rotIdx];
  return moves.map((m) => inv[(m / 3) | 0] * 3 + (m % 3));
}

function invertState(cp, co, ep, eo) {
  const cp2 = new Array(8); const co2 = new Array(8); const ep2 = new Array(12); const eo2 = new Array(12);
  for (let i = 0; i < 8; i++) { cp2[cp[i]] = i; co2[cp[i]] = (3 - co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep2[ep[i]] = i; eo2[ep[i]] = eo[i]; }
  return [cp2, co2, ep2, eo2];
}
function invertMoves(moves) {
  const out = new Array(moves.length);
  for (let i = 0; i < moves.length; i++) {
    const m = moves[moves.length - 1 - i];
    out[i] = ((m / 3) | 0) * 3 + (m % 3 === 1 ? 1 : 2 - (m % 3));
  }
  return out;
}

// ---------- Move-string post-processing ----------
// Merge adjacent turns of one face (U U -> U2, U U' -> cancel) and use the fact
// that opposite faces commute (U D U' -> D). Shortens without changing the cube.
function simplifyMoves(moves) {
  let arr = moves.map((m) => [(m / 3) | 0, (m % 3) + 1]);
  let changed = true;
  while (changed) {
    changed = false;
    for (let i = 0; i + 1 < arr.length; i++) {
      if (arr[i][0] === arr[i + 1][0]) {
        const p = (arr[i][1] + arr[i + 1][1]) % 4;
        if (p === 0) arr.splice(i, 2);
        else { arr[i] = [arr[i][0], p]; arr.splice(i + 1, 1); }
        changed = true; break;
      }
    }
    if (changed) continue;
    for (let i = 0; i + 2 < arr.length; i++) {
      if (arr[i][0] === arr[i + 2][0] && OPP[arr[i][0]] === arr[i + 1][0]) {
        const p = (arr[i][1] + arr[i + 2][1]) % 4;
        const mid = arr[i + 1];
        if (p === 0) arr.splice(i, 3, mid);
        else arr.splice(i, 3, mid, [arr[i][0], p]);
        changed = true; break;
      }
    }
  }
  return arr.map(([f, p]) => f * 3 + (p - 1));
}

// ---------- Per-cube driver ----------
// Node budgets are fixed counts (deterministic). The cube's total budget is
// shared across the 48 views (original, inverse, 24 rotations x normal/inverse)
// plus the pre-move variants, each view capped so one hard orientation cannot
// eat the whole cube. No wall clock is ever read.
const NODES_PER_CUBE = 70000000;
const VIEW_CAP_MAIN = 12000000;
const VIEW_CAP_INV = 12000000;
const VIEW_CAP_ROT = 3000000;
const PRE_CAP = 1000000;
const MAXD1 = 12;
const SOLS_PER_DEPTH = 3000;
const P1_CAP_MAIN = 2000000;
const P1_CAP_ROT = 2000000;
const P2_CAP = 1000000;
const P2_DEPTH_CAP = 5000000; // max phase-2 nodes spent at one depth per view
const STOP_LEN = 18; // stop trying new views once a solution this short is found
// Pre-moves: one quarter turn on each face, both directions. Solving the
// pre-moved cube and prepending the pre-move reaches solutions whose first
// move is that turn with one extra effective phase-1 depth, without paying
// for a full depth-13 enumeration.
const PRE_MOVES = [0, 2, 3, 5, 6, 8, 9, 11, 12, 14, 15, 17];

function solveCube(cp0, co0, ep0, eo0) {
  const total = { used: 0, max: NODES_PER_CUBE };
  let best = null;
  const consider = (cand) => {
    if (cand === null) return;
    const s = simplifyMoves(cand);
    // Safety: only keep a candidate that really solves this cube.
    const cp = cp0.slice(); const co = co0.slice(); const ep = ep0.slice(); const eo = eo0.slice();
    applyMoves(cp, co, ep, eo, s);
    if (!isSolved(cp, co, ep, eo)) return;
    if (best === null || s.length < best.length) best = s;
  };
  const bestLen = () => (best === null ? 22 : best.length); // before any solution is known, only totals below 22 are worth pursuing
  const runView = (cp, co, ep, eo, cap, maxD1, p1Cap, unrotate) => {
    if (total.used >= total.max) return;
    if (best !== null && best.length <= STOP_LEN) return;
    const vb = { used: 0, max: Math.min(cap, total.max - total.used) };
    let s = null;
    try { s = solveView(cp, co, ep, eo, vb, maxD1, SOLS_PER_DEPTH, p1Cap, P2_CAP, bestLen()); }
    catch (e) { if (e !== BUDGET_OUT) throw e; }
    total.used += vb.used;
    if (s !== null) consider(unrotate ? unrotate(s) : s);
  };
  runView(cp0, co0, ep0, eo0, VIEW_CAP_MAIN, MAXD1, P1_CAP_MAIN, null);
  if (best === null || best.length > STOP_LEN) {
    const inv = invertState(cp0, co0, ep0, eo0);
    runView(inv[0], inv[1], inv[2], inv[3], VIEW_CAP_INV, MAXD1, P1_CAP_MAIN, (s) => invertMoves(s));
  }
  // Pre-move variants on the main orientation: solve P(cube), prepend P.
  for (let pi = 0; pi < PRE_MOVES.length; pi++) {
    if (total.used >= total.max) break;
    if (best !== null && best.length <= STOP_LEN) break;
    const pm = PRE_MOVES[pi];
    const cp = cp0.slice(); const co = co0.slice(); const ep = ep0.slice(); const eo = eo0.slice();
    applyMove(cp, co, ep, eo, pm);
    runView(cp, co, ep, eo, PRE_CAP, MAXD1, PRE_CAP, (s) => [pm].concat(s));
  }
  for (let r = 1; r < ROTATIONS.length; r++) {
    if (total.used >= total.max) break;
    if (best !== null && best.length <= STOP_LEN) break;
    const rs = rotateState(cp0, co0, ep0, eo0, ROTATIONS[r]);
    if (rs === null) continue;
    const rotIdx = r;
    runView(rs[0], rs[1], rs[2], rs[3], VIEW_CAP_ROT, MAXD1, P1_CAP_ROT, (s) => unrotateMoves(s, rotIdx));
    if (best === null || best.length > STOP_LEN) {
      const inv = invertState(rs[0], rs[1], rs[2], rs[3]);
      runView(inv[0], inv[1], inv[2], inv[3], VIEW_CAP_ROT, MAXD1, P1_CAP_ROT, (s) => unrotateMoves(invertMoves(s), rotIdx));
    }
  }
  if (best === null) {
    // Fallback: guarantee an answer even if no view beat the 22 target.
    // Re-run the main view with no total cap and a small extra budget.
    const vb = { used: 0, max: 5000000 };
    let s = null;
    try { s = solveView(cp0, co0, ep0, eo0, vb, MAXD1, SOLS_PER_DEPTH, P1_CAP_MAIN, P2_CAP, 99); }
    catch (e) { if (e !== BUDGET_OUT) throw e; }
    if (s !== null) consider(s);
  }
  return best;
}

// ---------- Main ----------
function main() {
  buildTables();
  ROTATIONS = buildRotations();
  buildRotationFaceMaps();
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  for (const id of readdirSync(I).sort()) {
    const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    let sol = '';
    const cp = new Array(8); const co = new Array(8); const ep = new Array(12); const eo = new Array(12);
    if (fromFacelets(facelets, cp, co, ep, eo)) {
      const best = solveCube(cp, co, ep, eo);
      if (best !== null) sol = best.map((m) => MOVE_NAME[m]).join(' ');
    }
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), sol + '\n');
  }
}

main();

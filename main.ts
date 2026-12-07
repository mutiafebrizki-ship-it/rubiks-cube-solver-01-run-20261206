// Rubik's Cube solver — a fresh implementation of Herbert Kociemba's
// two-phase algorithm, written for make.fun's "Build the best Rubik's
// Cube solver, 6 December 2026" bounty.
//
// Everything geometric is derived at startup from the 3D positions of
// the 54 facelets, so the program carries no copied tables: a face turn
// is a -90 degree rotation about the face's outward normal, and the
// cubie data (permutation + orientation) follows from that. The search
// is the two-phase IDA* search: phase 1 reaches the subgroup
// <U, D, R2, F2, L2, B2>, phase 2 finishes inside it, with pruning
// tables built by breadth-first search. The search is budgeted by a
// fixed number of nodes, never by the wall clock, so two runs write
// byte-identical answers. Each cube is also tried with the F/B axis
// and the R/L axis turned up, and the shortest solution over the three
// orientations wins.
//
// SPDX-License-Identifier: MIT

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- 3D geometry
//
// A facelet is named by its face (U R F D L B, Kociemba order) and its
// row and column (1..3) in the net as drawn in the kit: on U the F side
// is the bottom row, on D the F side is the top row, on the side faces
// U is up. Its 3D position (x right, y up, z towards F) and its outward
// normal follow from that picture:
//
//   U(r,c) = (c-2, +1, r-2)   R(r,c) = (+1, 2-r, 2-c)
//   F(r,c) = (c-2, 2-r, +1)   D(r,c) = (c-2, -1, 2-r)
//   L(r,c) = (-1, 2-r, c-2)   B(r,c) = (2-c, 2-r, -1)

const FACES = 'URFDLB';
const NORM = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

function faceletPos(face, r, c) {
  switch (face) {
    case 0: return [c - 2, 1, r - 2];
    case 1: return [1, 2 - r, 2 - c];
    case 2: return [c - 2, 2 - r, 1];
    case 3: return [c - 2, -1, 2 - r];
    case 4: return [-1, 2 - r, c - 2];
    default: return [2 - c, 2 - r, -1];
  }
}

// Every facelet's position and normal, and a lookup from (position,
// normal) back to its index.
const FL_POS = new Array(54);
const FL_NRM = new Array(54);
const FL_BY_KEY = new Map();
for (let f = 0; f < 6; f++) {
  for (let r = 1; r <= 3; r++) {
    for (let c = 1; c <= 3; c++) {
      const i = f * 9 + (r - 1) * 3 + (c - 1);
      FL_POS[i] = faceletPos(f, r, c);
      FL_NRM[i] = NORM[f];
      FL_BY_KEY.set(FL_POS[i].join(',') + '|' + FL_NRM[i].join(','), i);
    }
  }
}
const faceletAt = (pos, nrm) => FL_BY_KEY.get(pos.join(',') + '|' + nrm.join(','));

// A clockwise quarter turn of a face, seen from outside it, is a -90
// degree rotation about the face's outward normal.
function rotNeg90(axis, v) {
  const [x, y, z] = v;
  switch (axis) {
    case 0: return [-z, y, x];   // about +y
    case 1: return [x, z, -y];   // about +x
    case 2: return [y, -x, z];   // about +z
    case 3: return [z, y, -x];   // about -y
    case 4: return [x, -z, y];   // about -x
    default: return [-y, x, z];  // about -z
  }
}

// Whole-cube rotations used for the extra orientations: 120-degree
// turns about the URF-DBL body diagonal. A 90-degree face-axis turn
// would flip the corner/edge parity relation, leaving the two-phase
// coordinates blind to a DL/DB swap; a diagonal turn keeps the
// relation intact, so the rotated cube stays inside the cube group
// and the coordinates stay complete. rotD1 turns the R/L axis up,
// rotD2 the F/B axis.
const rotD1 = (v) => [v[1], v[2], v[0]];
const rotD2 = (v) => [v[2], v[0], v[1]];

// The facelet permutation of a move: dest[j] = the facelet the sticker
// at j moves to. A sticker in the turned layer rotates with the face;
// every other sticker stays.
function turnPerm(face) {
  const dest = new Array(54);
  const n = NORM[face];
  for (let j = 0; j < 54; j++) {
    const p = FL_POS[j];
    if (p[0] * n[0] + p[1] * n[1] + p[2] * n[2] === 1) {
      dest[j] = faceletAt(rotNeg90(face, p), rotNeg90(face, FL_NRM[j]));
    } else dest[j] = j;
  }
  return dest;
}

// ---------------------------------------------------------------- cubie model
//
// Corners, in the order URF UFL ULB UBR DFR DLF DBL DRB, and edges, in
// the order UR UF UL UB DR DF DL DB FR FL BL BR. Each entry lists its
// faces, the first one the U/D face where there is one, else the F/B
// face: that first facelet is the orientation reference.
const CORNER_FACES = [
  ['U', 'R', 'F'], ['U', 'F', 'L'], ['U', 'L', 'B'], ['U', 'B', 'R'],
  ['D', 'F', 'R'], ['D', 'L', 'F'], ['D', 'B', 'L'], ['D', 'R', 'B'],
];
const EDGE_FACES = [
  ['U', 'R'], ['U', 'F'], ['U', 'L'], ['U', 'B'],
  ['D', 'R'], ['D', 'F'], ['D', 'L'], ['D', 'B'],
  ['F', 'R'], ['F', 'L'], ['B', 'L'], ['B', 'R'],
];
const CORNER_POS = [
  [1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1],
];
const EDGE_POS = [
  [1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1],
];

// The facelets of each cubie position, in the order of its faces above.
const CORNER_FACELET = CORNER_FACES.map((fs, i) =>
  fs.map((f) => faceletAt(CORNER_POS[i], NORM[FACES.indexOf(f)])));
const EDGE_FACELET = EDGE_FACES.map((fs, i) =>
  fs.map((f) => faceletAt(EDGE_POS[i], NORM[FACES.indexOf(f)])));
const CORNER_COLOR = CORNER_FACES.map((fs) => fs.join(''));
const EDGE_COLOR = EDGE_FACES.map((fs) => fs.join(''));
const SOLVED_FACELETS = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';

// A cube state: cp/co for the 8 corners, ep/eo for the 12 edges.
const freshState = () => ({
  cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
  ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
});

// The six face turns as cubie data, derived from the geometry: turn the
// solved cube's facelets and read off the cubie state. For a turn, the
// cube after it has cp[to] = the cubie that was at BASIC.cp[to], with
// orientation BASIC.co[to] added (edges likewise, mod 2).
const BASIC = [];
for (let f = 0; f < 6; f++) {
  const dest = turnPerm(f);
  const moved = new Array(54);
  for (let j = 0; j < 54; j++) moved[dest[j]] = SOLVED_FACELETS[j];
  const st = fromFacelets(moved.join(''));
  BASIC.push({ cp: st.cp, co: st.co, ep: st.ep, eo: st.eo });
}

function applyBasic(s, face) {
  const b = BASIC[face];
  const ocp = s.cp.slice(), oco = s.co.slice(), oep = s.ep.slice(), oeo = s.eo.slice();
  for (let to = 0; to < 8; to++) {
    const from = b.cp[to];
    s.cp[to] = ocp[from];
    s.co[to] = (oco[from] + b.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    const from = b.ep[to];
    s.ep[to] = oep[from];
    s.eo[to] = (oeo[from] + b.eo[to]) % 2;
  }
}
// Move m = face * 3 + power (0 quarter, 1 half, 2 counter-quarter).
function applyMove(s, m) {
  const face = (m / 3) | 0;
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) applyBasic(s, face);
}
function isSolved(s) {
  for (let i = 0; i < 8; i++) if (s.cp[i] !== i || s.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (s.ep[i] !== i || s.eo[i] !== 0) return false;
  return true;
}

// The facelet string of a cubie state.
function toFacelets(s) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + s.co[i]) % 3]] = CORNER_COLOR[s.cp[i]][n];
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + s.eo[i]) % 2]] = EDGE_COLOR[s.ep[i]][n];
  }
  return out.join('');
}

// The cube a facelet string names, or null when it names none. The
// corner orientation is the slot holding the U/D colour; the edge
// orientation is whether its two colours come in the listed order.
function fromFacelets(str) {
  if (typeof str !== 'string' || !/^[URFDLB]{54}$/.test(str)) return null;
  for (let i = 0; i < 6; i++) if (str[9 * i + 4] !== FACES[i]) return null;
  const c = freshState();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && str[CORNER_FACELET[i][ori]] !== 'U' && str[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = str[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = str[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === str[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = str[EDGE_FACELET[i][0]];
    const b = str[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j;
    c.eo[i] = o;
  }
  if (toFacelets(c) !== str) return null;
  return c;
}

// ---------------------------------------------------------------- rotations
//
// Trying the cube from another angle can find a shorter solution: the
// two-phase search orients and slices with respect to one axis, and a
// cube that is awkward on the U/D axis may be easy on the R/L or F/B
// axis. The rotation must be a symmetry of the cube group — it must
// send the solved state to itself — or the search targets the wrong
// state and the mapped-back moves do not solve the cube. A plain
// cubie rotation does not qualify: it moves the centres, so the
// rotated cube's solved state is a rotated solved cube, not the
// standard one, and the solver's coordinate system is blind to the
// difference (a 90-degree face-axis turn even flips the corner/edge
// parity relation, hiding a DL/DB swap).
//
// The rotation that does qualify works on the facelet string: rotate
// every sticker's position by the rotation AND rename its letter by
// the same rotation (the colour of face f is now called by the face f
// rotated to). The centres then match their faces again, the string
// parses, the solved state stays the solved state, and the search
// runs against a different axis. A move on the rotated cube maps back
// to the move on the face the rotation sends to it, same power.
//
// The rotations used are the 120-degree turns about the URF-DBL body
// diagonal: rotD1 turns the R/L axis up, rotD2 the F/B axis. (A
// 90-degree face-axis turn would break the parity relation, as
// above.)

function rotationMaps(rot) {
  // faceTo[f]: the face f's stickers move to.
  const faceTo = new Array(6);
  for (let f = 0; f < 6; f++) {
    const n = rot(NORM[f]);
    faceTo[f] = NORM.findIndex((m) => m[0] === n[0] && m[1] === n[1] && m[2] === n[2]);
  }
  // backFace[f']: the original face a rotated move of face f' means.
  const backFace = new Array(6);
  for (let f = 0; f < 6; f++) backFace[faceTo[f]] = f;
  return { faceTo, backFace };
}
const ROTATIONS = [
  null, // identity
  { rot: rotD1, ...rotationMaps(rotD1) },
  { rot: rotD2, ...rotationMaps(rotD2) },
];
// Rotate a facelet string's positions by rot and rename its letters
// by the same rotation, so the centres match again.
function rotateFacelets(s, maps) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) {
    const dst = faceletAt(maps.rot(FL_POS[i]), maps.rot(FL_NRM[i]));
    out[dst] = FACES[maps.faceTo[FACES.indexOf(s[i])]];
  }
  return out.join('');
}
function mapMoveBack(m, rot) {
  if (rot === null) return m;
  return rot.backFace[(m / 3) | 0] * 3 + (m % 3);
}

// ---------------------------------------------------------------- coordinates
//
// Twist is the base-3 number of co[0..6], flip the base-2 number of
// eo[0..10]; the rest are partial-permutation coordinates: which of a
// chosen set of cubies sit where, ranked as combination x permutation.
// FRtoBR ranks the four slice edges from the end, so the solved cube
// has rank 0; its high part is the slice coordinate (495) and its low
// part the within-slice order (24).

const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK[n] = [];
  for (let k = 0; k <= 12; k++) {
    CNK[n][k] = (k < 0 || k > n) ? 0 : (k === 0 || k === n) ? 1 : CNK[n - 1][k - 1] + CNK[n - 1][k];
  }
}
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040];

function comboRank(pos, k) {
  let r = 0;
  for (let i = 0; i < k; i++) r += CNK[pos[i]][i + 1];
  return r;
}
function comboRankEnd(pos, k, nPos) {
  let r = 0;
  for (let i = 0; i < k; i++) r += CNK[(nPos - 1) - pos[k - 1 - i]][i + 1];
  return r;
}
function comboUnrank(rank, k, out) {
  for (let i = k - 1; i >= 0; i--) {
    let p = i;
    while (CNK[p + 1][i + 1] <= rank) p++;
    out[i] = p;
    rank -= CNK[p][i + 1];
  }
}
function comboUnrankEnd(rank, k, nPos, out) {
  for (let i = k - 1; i >= 0; i--) {
    let q = i;
    while (CNK[q + 1][i + 1] <= rank) q++;
    out[k - 1 - i] = (nPos - 1) - q;
    rank -= CNK[q][i + 1];
  }
}
function permRank(ord, k) {
  let r = 0;
  const used = new Array(k).fill(false);
  for (let i = 0; i < k; i++) {
    let smaller = 0;
    for (let v = 0; v < ord[i]; v++) if (!used[v]) smaller++;
    r += smaller * FACT[k - 1 - i];
    used[ord[i]] = true;
  }
  return r;
}
function permUnrank(rank, k, out) {
  const rem = [];
  for (let v = 0; v < k; v++) rem.push(v);
  for (let i = 0; i < k; i++) {
    const f = FACT[k - 1 - i];
    const q = (rank / f) | 0;
    rank -= q * f;
    out[i] = rem.splice(q, 1)[0];
  }
}

// A partial-permutation coordinate over the values `vals` among `nPos`
// positions of array `arr`.
function makePermCoord(vals, nPos, fromEnd) {
  const k = vals.length;
  const size = CNK[nPos][k] * FACT[k];
  return {
    size,
    get(arr) {
      const pos = [];
      const ord = [];
      for (let p = 0; p < nPos; p++) {
        const idx = vals.indexOf(arr[p]);
        if (idx >= 0) { pos.push(p); ord.push(idx); }
      }
      const combo = fromEnd ? comboRankEnd(pos, k, nPos) : comboRank(pos, k);
      return combo * FACT[k] + permRank(ord, k);
    },
    set(idx, arr) {
      for (let p = 0; p < nPos; p++) arr[p] = -1;
      const perm = idx % FACT[k];
      const combo = (idx / FACT[k]) | 0;
      const pos = new Array(k);
      const ord = new Array(k);
      if (fromEnd) comboUnrankEnd(combo, k, nPos, pos); else comboUnrank(combo, k, pos);
      permUnrank(perm, k, ord);
      for (let i = 0; i < k; i++) arr[pos[i]] = vals[ord[i]];
    },
  };
}

const twistGet = (s) => {
  let v = 0;
  for (let i = 0; i < 7; i++) v = 3 * v + s.co[i];
  return v;
};
const flipGet = (s) => {
  let v = 0;
  for (let i = 0; i < 11; i++) v = 2 * v + s.eo[i];
  return v;
};
function twistSet(s, idx) {
  let parity = 0;
  for (let i = 6; i >= 0; i--) {
    const o = idx % 3;
    idx = (idx / 3) | 0;
    s.co[i] = o;
    parity += o;
  }
  s.co[7] = (3 - (parity % 3)) % 3;
  for (let i = 0; i < 8; i++) s.cp[i] = i;
}
function flipSet(s, idx) {
  let parity = 0;
  for (let i = 10; i >= 0; i--) {
    const o = idx % 2;
    idx = (idx / 2) | 0;
    s.eo[i] = o;
    parity += o;
  }
  s.eo[11] = (2 - (parity % 2)) % 2;
  for (let i = 0; i < 12; i++) s.ep[i] = i;
}

const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 495, N_WITHIN = 24;
const C_FRtoBR = makePermCoord([8, 9, 10, 11], 12, true);   // 11880
const C_URFtoDLF = makePermCoord([0, 1, 2, 3, 4, 5], 8, false); // 20160
const C_URtoDF = makePermCoord([0, 1, 2, 3, 4, 5], 8, false);   // 20160
const C_URtoUL = makePermCoord([0, 1, 2], 12, false);           // 1320
const C_UBtoDF = makePermCoord([3, 4, 5], 12, false);           // 1320

// Phase-2 moves in the order the search tries them: U, U2, U', D, D2,
// D', R2, L2, F2, B2.
const MOVES2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
const MI2 = new Int8Array(18).fill(-1);
for (let i = 0; i < MOVES2.length; i++) MI2[MOVES2[i]] = i;
// A quarter turn flips the corner parity; a half turn does not.
const PARITY_FLIP = new Int8Array(18);
for (let m = 0; m < 18; m++) PARITY_FLIP[m] = (m % 3 === 1) ? 0 : 1;

// ---------------------------------------------------------------- tables

const ALL18 = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];

function buildMoveTable(size, moves, setFn, getFn) {
  const table = new Int32Array(size * moves.length);
  const base = freshState();
  const work = freshState();
  for (let i = 0; i < size; i++) {
    setFn(base, i);
    for (let mi = 0; mi < moves.length; mi++) {
      work.cp = base.cp.slice(); work.co = base.co.slice();
      work.ep = base.ep.slice(); work.eo = base.eo.slice();
      applyMove(work, moves[mi]);
      table[i * moves.length + mi] = getFn(work);
    }
  }
  return table;
}

function buildTables() {
  const twist = buildMoveTable(N_TWIST, ALL18, twistSet, twistGet);
  const flip = buildMoveTable(N_FLIP, ALL18, flipSet, flipGet);
  const frtobr = buildMoveTable(C_FRtoBR.size, ALL18,
    (s, i) => {
      C_FRtoBR.set(i, s.ep);
      for (let p = 0; p < 12; p++) s.eo[p] = 0;
      for (let p = 0; p < 8; p++) { s.cp[p] = p; s.co[p] = 0; }
    },
    (s) => C_FRtoBR.get(s.ep));
  const urftodlf = buildMoveTable(C_URFtoDLF.size, ALL18,
    (s, i) => {
      C_URFtoDLF.set(i, s.cp);
      for (let p = 0; p < 8; p++) s.co[p] = 0;
      for (let p = 0; p < 12; p++) { s.ep[p] = p; s.eo[p] = 0; }
    },
    (s) => C_URFtoDLF.get(s.cp));
  const urftodlf2 = buildMoveTable(C_URFtoDLF.size, MOVES2,
    (s, i) => {
      C_URFtoDLF.set(i, s.cp);
      for (let p = 0; p < 8; p++) s.co[p] = 0;
      for (let p = 0; p < 12; p++) { s.ep[p] = p; s.eo[p] = 0; }
    },
    (s) => C_URFtoDLF.get(s.cp));
  const urtodf2 = buildMoveTable(C_URtoDF.size, MOVES2,
    (s, i) => {
      C_URtoDF.set(i, s.ep);
      for (let p = 8; p < 12; p++) s.ep[p] = p;
      for (let p = 0; p < 12; p++) s.eo[p] = 0;
      for (let p = 0; p < 8; p++) { s.cp[p] = p; s.co[p] = 0; }
    },
    (s) => C_URtoDF.get(s.ep));
  const urtoul = buildMoveTable(C_URtoUL.size, ALL18,
    (s, i) => {
      C_URtoUL.set(i, s.ep);
      for (let p = 0; p < 12; p++) s.eo[p] = 0;
      for (let p = 0; p < 8; p++) { s.cp[p] = p; s.co[p] = 0; }
    },
    (s) => C_URtoUL.get(s.ep));
  const ubtodf = buildMoveTable(C_UBtoDF.size, ALL18,
    (s, i) => {
      C_UBtoDF.set(i, s.ep);
      for (let p = 0; p < 12; p++) s.eo[p] = 0;
      for (let p = 0; p < 8; p++) { s.cp[p] = p; s.co[p] = 0; }
    },
    (s) => C_UBtoDF.get(s.ep));

  // The slice coordinate's own move table, and the within-slice order's
  // phase-2 move table, both read off the FRtoBR table.
  const sliceMove = new Int16Array(N_SLICE * 18);
  for (let sl = 0; sl < N_SLICE; sl++) {
    for (let m = 0; m < 18; m++) sliceMove[sl * 18 + m] = (frtobr[(sl * N_WITHIN) * 18 + m] / N_WITHIN) | 0;
  }
  const within2 = new Int16Array(N_WITHIN * 10);
  for (let w = 0; w < N_WITHIN; w++) {
    for (let mi = 0; mi < 10; mi++) within2[w * 10 + mi] = frtobr[w * 18 + MOVES2[mi]];
  }

  // Merge table: at a phase-1 leaf the UR/UF/UL edges and the UB/DR/DF
  // edges both sit in the eight non-slice positions, so their two
  // 336-valued coordinates combine into the URtoDF coordinate, or -1
  // when they claim the same position.
  const merge = new Int16Array(336 * 336);
  const epA = new Array(12);
  const epB = new Array(12);
  const ep = new Array(12);
  for (let x = 0; x < 336; x++) {
    C_URtoUL.set(x, epA);
    for (let y = 0; y < 336; y++) {
      C_UBtoDF.set(y, epB);
      let bad = false;
      for (let p = 0; p < 12; p++) ep[p] = -1;
      for (let p = 0; p < 8; p++) {
        if (epA[p] >= 0) ep[p] = epA[p];
        if (epB[p] >= 0) {
          if (ep[p] >= 0) { bad = true; break; }
          ep[p] = epB[p];
        }
      }
      merge[x * 336 + y] = bad ? -1 : C_URtoDF.get(ep);
    }
  }

  // Pruning tables by breadth-first search: exact distance to the goal
  // coordinate, so each entry is an admissible lower bound.
  const bfs = (size, expand) => {
    const dist = new Uint8Array(size).fill(255);
    const queue = new Int32Array(size);
    let head = 0, tail = 0;
    dist[0] = 0;
    queue[tail++] = 0;
    while (head < tail) {
      const i = queue[head++];
      const d = dist[i] + 1;
      expand(i, (j) => {
        if (dist[j] === 255) { dist[j] = d; queue[tail++] = j; }
      });
    }
    return dist;
  };
  const sliceFlip = bfs(N_FLIP * N_SLICE, (i, emit) => {
    const flp = (i / N_SLICE) | 0;
    const sl = i % N_SLICE;
    for (let m = 0; m < 18; m++) emit(flip[flp * 18 + m] * N_SLICE + sliceMove[sl * 18 + m]);
  });
  const sliceTwist = bfs(N_TWIST * N_SLICE, (i, emit) => {
    const tw = (i / N_SLICE) | 0;
    const sl = i % N_SLICE;
    for (let m = 0; m < 18; m++) emit(twist[tw * 18 + m] * N_SLICE + sliceMove[sl * 18 + m]);
  });
  // Phase-2 pruning: state = (coord * 24 + within) * 2 + parity.
  const bfs2 = (coordTable) => bfs(C_URtoDF.size * N_WITHIN * 2, (i, emit) => {
    const parity = i % 2;
    const within = ((i / 2) | 0) % N_WITHIN;
    const coord = (i / 2 / N_WITHIN) | 0;
    for (let mi = 0; mi < 10; mi++) {
      const m = MOVES2[mi];
      emit((coordTable[coord * 10 + mi] * N_WITHIN + within2[within * 10 + mi]) * 2 + (parity ^ PARITY_FLIP[m]));
    }
  });
  const sliceURtoDFParity = bfs2(urtodf2);
  const sliceURFtoDLFParity = bfs2(urftodlf2);

  // A third phase-1 bound: the exact distance to twist 0 AND flip 0
  // together. A phase-1 solution must fix both, so this is a lower
  // bound on its length, and it is often one or two above the max of
  // the slice tables. Built with a tight loop: 4.48M states.
  const twistFlip = new Uint8Array(N_TWIST * N_FLIP).fill(255);
  {
    const queue = new Int32Array(N_TWIST * N_FLIP);
    let head = 0, tail = 0;
    twistFlip[0] = 0;
    queue[tail++] = 0;
    while (head < tail) {
      const i = queue[head++];
      const d = twistFlip[i] + 1;
      const tw = (i / N_FLIP) | 0;
      const fl = i % N_FLIP;
      const twBase = tw * 18;
      const flBase = fl * 18;
      for (let m = 0; m < 18; m++) {
        const j = twist[twBase + m] * N_FLIP + flip[flBase + m];
        if (twistFlip[j] === 255) { twistFlip[j] = d; queue[tail++] = j; }
      }
    }
  }

  return { twist, flip, frtobr, urftodlf, urftodlf2, urtodf2, urtoul, ubtodf, sliceMove, within2, merge, sliceFlip, sliceTwist, twistFlip, sliceURtoDFParity, sliceURFtoDLFParity };
}

// ---------------------------------------------------------------- search
//
// Two-phase IDA*: phase 1 walks to the subgroup <U, D, R2, F2, L2, B2>
// (twist 0, flip 0, slice 0); every phase-1 leaf tries its shortest
// phase-2 completion that still beats the best solution so far. The
// move lists never repeat a face, and never follow a face by its
// opposite except in the order U then D, R then L, F then B.

// Next moves after a move of face `last` (6 = none yet), phase 1 in
// the order U, D, R, L, F, B — the U/D turns first, since they leave
// the orientations alone — phase 2 in the order U, D, R2, L2, F2, B2.
function nextList(phase2) {
  const faces = phase2 ? [0, 3, 1, 4, 2, 5] : [0, 3, 1, 4, 2, 5];
  const out = [];
  for (let last = 0; last < 7; last++) {
    const list = [];
    for (const f of faces) {
      if (last !== 6 && (f === last || (last >= 3 && f === last - 3))) continue;
      if (phase2) {
        if (f === 0 || f === 3) { list.push(f * 3, f * 3 + 1, f * 3 + 2); }
        else list.push(f * 3 + 1);
      } else {
        list.push(f * 3, f * 3 + 1, f * 3 + 2);
      }
    }
    out.push(Int8Array.from(list));
  }
  return out;
}
const NEXT1 = nextList(false);
const NEXT2 = nextList(true);

const MAX_LEN = 22;

// The search's working state lives in module scope so the hot loops
// stay free of object lookups.
let T;
let path;
let bestMoves;
let bestLen;
let spent;
let budget;
let exhausted;

function dist2(urtodf, urftodlf, within, parity) {
  const a = T.sliceURtoDFParity[(urtodf * N_WITHIN + within) * 2 + parity];
  const b = T.sliceURFtoDLFParity[(urftodlf * N_WITHIN + within) * 2 + parity];
  return a > b ? a : b;
}

function phase2(depth, togo, urtodf, urftodlf, within, parity, last) {
  if (++spent > budget) { exhausted = true; return false; }
  if (togo === 0) return dist2(urtodf, urftodlf, within, parity) === 0;
  if (dist2(urtodf, urftodlf, within, parity) > togo) return false;
  const next = NEXT2[last];
  for (let k = 0; k < next.length; k++) {
    const m = next[k];
    const mi = MI2[m];
    path[depth] = m;
    if (phase2(depth + 1, togo - 1,
      T.urtodf2[urtodf * 10 + mi],
      T.urftodlf2[urftodlf * 10 + mi],
      T.within2[within * 10 + mi],
      parity ^ PARITY_FLIP[m], (m / 3) | 0)) return true;
    if (exhausted) return false;
  }
  return false;
}

function startPhase2(d1, urftodlf, urtodf, within, parity) {
  if (urtodf < 0) return;
  const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
  const d2min = dist2(urtodf, urftodlf, within, parity);
  for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
    if (phase2(d1, d2, urtodf, urftodlf, within, parity, last)) {
      bestMoves = Array.from(path.subarray(0, d1 + d2));
      bestLen = d1 + d2;
      return;
    }
    if (exhausted) return;
  }
}

function phase1(depth, togo, flip, twist, frtobr, urftodlf, urtoul, ubtodf, parity, last, d1pre, slice) {
  if (++spent > budget) { exhausted = true; return; }
  let d1 = d1pre;
  if (d1 < 0) {
    // Phase-1 distance, cheapest tables first: the combined twist/flip
    // table is only consulted when the slice tables do not already
    // prune the branch.
    const a = T.sliceFlip[flip * N_SLICE + slice];
    const b = T.sliceTwist[twist * N_SLICE + slice];
    d1 = a > b ? a : b;
    if (d1 <= togo) {
      const c = T.twistFlip[twist * N_FLIP + flip];
      if (c > d1) d1 = c;
    }
  }
  if (d1 > togo) return;
  if (togo === 0) {
    if (d1 === 0 && (depth === 0 || MI2[path[depth - 1]] < 0)) {
      const urtodf = T.merge[urtoul * 336 + ubtodf];
      startPhase2(depth, urftodlf, urtodf, frtobr % N_WITHIN, parity);
    }
    return;
  }
  const next = NEXT1[last];
  for (let k = 0; k < next.length; k++) {
    const m = next[k];
    // The child's own phase-1 bound, from the three coordinates the
    // bound needs. A child the bound prunes never costs the three
    // lookups that only the phase-2 handoff needs, nor a node of
    // budget; a child that passes carries its bound into the call.
    // The slice travels as its own coordinate (sliceMove table), so
    // no division is spent per child.
    const flip2 = T.flip[flip * 18 + m];
    const twist2 = T.twist[twist * 18 + m];
    const frtobr2 = T.frtobr[frtobr * 18 + m];
    const slice2 = T.sliceMove[slice * 18 + m];
    const a2 = T.sliceFlip[flip2 * N_SLICE + slice2];
    const b2 = T.sliceTwist[twist2 * N_SLICE + slice2];
    let d12 = a2 > b2 ? a2 : b2;
    if (d12 <= togo - 1) {
      const c2 = T.twistFlip[twist2 * N_FLIP + flip2];
      if (c2 > d12) d12 = c2;
    }
    if (d12 > togo - 1) continue;
    path[depth] = m;
    phase1(depth + 1, togo - 1,
      flip2, twist2, frtobr2,
      T.urftodlf[urftodlf * 18 + m],
      T.urtoul[urtoul * 18 + m],
      T.ubtodf[ubtodf * 18 + m],
      parity ^ PARITY_FLIP[m], (m / 3) | 0, d12, slice2);
    if (exhausted) return;
  }
}

// The best solution of `cube` found within `nodeBudget` nodes, or null
// when none fits in MAX_LEN moves. `cap` is the length to beat: the
// search only keeps solutions shorter than it.
function solveCube(cube, nodeBudget, cap) {
  bestMoves = null;
  bestLen = cap;
  spent = 0;
  budget = nodeBudget;
  exhausted = false;
  const flip0 = flipGet(cube);
  const twist0 = twistGet(cube);
  const frtobr0 = C_FRtoBR.get(cube.ep);
  const urftodlf0 = C_URFtoDLF.get(cube.cp);
  const urtoul0 = C_URtoUL.get(cube.ep);
  const ubtodf0 = C_UBtoDF.get(cube.ep);
  let parity0 = 0;
  for (let i = 7; i >= 1; i--) {
    for (let j = i - 1; j >= 0; j--) if (cube.cp[j] > cube.cp[i]) parity0 ^= 1;
  }
  for (let d1 = 0; d1 < bestLen && !exhausted; d1++) {
    phase1(0, d1, flip0, twist0, frtobr0, urftodlf0, urtoul0, ubtodf0, parity0, 6, -1, (frtobr0 / N_WITHIN) | 0);
  }
  return { moves: bestMoves, used: spent };
}

// ---------------------------------------------------------------- driver

const MOVE_NAME = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
// Fixed node budget for the whole set; unused nodes roll over to the
// later cubes. Deterministic: it depends only on node counts, never on
// the clock.
const TOTAL_NODES = 10_000_000;

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

// Solve one cube within `nodeBudget` nodes, trying the three
// orientations in turn; what one orientation does not spend rolls to
// the next. Only solutions shorter than `cap` are kept, and a cube
// already at 17 moves or fewer stops early: a further move there is
// worth few points, and the nodes help a worse cube more. Returns the
// best move list found (mapped back to the cube's own faces) and the
// nodes actually spent.
function solveOne(text, cube, nodeBudget, cap) {
  let share = nodeBudget;
  let best = null;
  let bestCap = cap;
  for (let o = 0; o < 3 && share > 0; o++) {
    const rot = ROTATIONS[o];
    const ocube = rot === null ? cube : fromFacelets(rotateFacelets(text, rot));
    const give = o === 2 ? share : Math.floor(share / (3 - o));
    const r = solveCube(ocube, give, bestCap);
    share -= r.used;
    if (r.moves !== null && r.moves.length < bestCap) {
      bestCap = r.moves.length;
      best = r.moves.map((m) => mapMoveBack(m, rot));
    }
    if (bestCap <= 17) break;
  }
  return { moves: best, used: nodeBudget - share };
}

T = buildTables();
path = new Int8Array(64);
const ids = readdirSync(I).sort();
const cubes = ids.map((id) => {
  const text = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  return { id, text, cube: fromFacelets(text), moves: null };
});

// Two-pass adaptive allocation of the fixed TOTAL_NODES budget.
//
// Pass 1 gives every cube the same small share, just enough for an
// initial solution. Pass 2 spends the rest only where it helps most:
// on the cubes whose pass-1 solution is still furthest above 17
// moves (an unsolved cube counts as six over). Each cube's pass-2
// share is proportional to that gap, worst first, and what a cube
// does not spend rolls to the next one. The gaps come from the
// pass-1 results alone — never from any manifest — so the same code
// runs unchanged on the final set, whose pars it never sees. Every
// split is integer arithmetic on node counts, so the run stays
// deterministic: no clock, no unseeded randomness.
let pool = TOTAL_NODES;
const pass1Each = Math.floor(TOTAL_NODES / 10 / ids.length);
for (const c of cubes) {
  if (c.cube === null) continue;
  const r = solveOne(c.text, c.cube, pass1Each, MAX_LEN + 1);
  pool -= r.used;
  if (r.moves !== null) c.moves = r.moves;
}
const gap = (c) => (c.moves === null ? 6 : Math.max(0, c.moves.length - 17));
const gaps = cubes.map((c) => ({ c, g: gap(c) }));
let totalGap = 0;
for (const e of gaps) totalGap += e.g;
if (totalGap === 0) {
  // Every cube already at 17 or better: share the rest equally and
  // still try to shorten the longest ones first.
  for (const e of gaps) if (e.c.cube !== null) { e.g = 1; totalGap += 1; }
}
if (totalGap > 0 && pool > 0) {
  const pool2 = pool;
  const order = gaps
    .filter((e) => e.c.cube !== null && e.g > 0)
    .sort((a, b) => b.g - a.g || (a.c.id < b.c.id ? -1 : 1));
  let carry = 0;
  for (const e of order) {
    const c = e.c;
    const alloc = Math.floor(pool2 * e.g / totalGap) + carry;
    if (alloc <= 0) continue;
    const cap = c.moves === null ? MAX_LEN + 1 : c.moves.length;
    const r = solveOne(c.text, c.cube, alloc, cap);
    pool -= r.used;
    carry = alloc - r.used;
    if (r.moves !== null) c.moves = r.moves;
  }
}
// Safety net: if a cube still has no solution, spend what is left on
// it rather than leaving it unanswered.
for (const c of cubes) {
  if (c.cube !== null && c.moves === null && pool > 0) {
    const r = solveOne(c.text, c.cube, pool, MAX_LEN + 1);
    pool -= r.used;
    if (r.moves !== null) c.moves = r.moves;
  }
}
for (const c of cubes) {
  const moves = c.moves === null ? [] : c.moves;
  mkdirSync(join(O, c.id), { recursive: true });
  writeFileSync(join(O, c.id, 'solution.txt'), moves.map(MOVE_NAME).join(' ') + '\n');
}

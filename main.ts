// Two-phase Rubik's cube solver with a tightening search over six views and a cross-axis lower bound.
// Every table is built at start-up; the search is budgeted by node counts only, so runs are byte-identical.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const IN = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUT = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const TOTAL_BUDGET = 1.6e8; // search nodes for the whole set (~17 s on a fast core; no clock is ever read)

// ---------- cubie level ----------
// corners URF UFL ULB UBR DFR DLF DBL DRB; edges UR UF UL UB DR DF DL DB FR FL BL BR
const mk = (cp, co, ep, eo) => ({ cp, co, ep, eo });
const Z8 = [0, 0, 0, 0, 0, 0, 0, 0], Z12 = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
const ID = mk([0, 1, 2, 3, 4, 5, 6, 7], Z8, [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], Z12);
const FACE = [
  mk([3, 0, 1, 2, 4, 5, 6, 7], Z8, [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], Z12),
  mk([4, 1, 2, 0, 7, 5, 6, 3], [2, 0, 0, 1, 1, 0, 0, 2], [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], Z12),
  mk([1, 5, 2, 3, 0, 4, 6, 7], [1, 2, 0, 0, 2, 1, 0, 0], [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0]),
  mk([0, 1, 2, 3, 5, 6, 7, 4], Z8, [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], Z12),
  mk([0, 2, 6, 3, 4, 1, 5, 7], [0, 1, 2, 0, 0, 2, 1, 0], [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], Z12),
  mk([0, 1, 3, 7, 4, 5, 2, 6], [0, 0, 1, 2, 0, 0, 2, 1], [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1]),
];
// a then b
function mul(a, b) {
  const cp = [], co = [], ep = [], eo = [];
  for (let i = 0; i < 8; i++) { cp[i] = a.cp[b.cp[i]]; co[i] = (a.co[b.cp[i]] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = a.ep[b.ep[i]]; eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2; }
  return mk(cp, co, ep, eo);
}
function inv(a) {
  const cp = [], co = [], ep = [], eo = [];
  for (let i = 0; i < 8; i++) { cp[a.cp[i]] = i; co[a.cp[i]] = (3 - a.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[a.ep[i]] = i; eo[a.ep[i]] = a.eo[i]; }
  return mk(cp, co, ep, eo);
}
const same = (a, b) => a.cp.join() + a.co.join() + a.ep.join() + a.eo.join() === b.cp.join() + b.co.join() + b.ep.join() + b.eo.join();
// move m = face*3 + power (0 quarter, 1 half, 2 counter-quarter)
const MOVE = [];
for (let f = 0; f < 6; f++) { let c = FACE[f]; for (let p = 0; p < 3; p++) { MOVE.push(c); c = mul(c, FACE[f]); } }
const NAME = (m) => 'URFDLB'[(m / 3) | 0] + ['', '2', "'"][m % 3];
const G1 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16]; // U* R2 F2 D* L2 B2
const isG1 = new Uint8Array(18); for (const m of G1) isG1[m] = 1;

// 120-degree rotation about the URF-DBL axis; conjugation by it relabels the faces U->R->F->U.
const ROT = mk([0, 4, 5, 1, 3, 7, 6, 2], [1, 2, 1, 2, 2, 1, 2, 1], [1, 8, 5, 9, 3, 11, 7, 10, 0, 4, 6, 2], [1, 0, 1, 0, 1, 0, 1, 0, 1, 1, 1, 1]);
const ROTI = inv(ROT);
const conj = (c) => mul(mul(ROTI, c), ROT);
// RMAP[m]: the move that m becomes on the conjugated cube
const RMAP = MOVE.map((mv) => {
  const t = conj(mv);
  const k = MOVE.findIndex((x) => same(x, t));
  if (k < 0) throw new Error('rotation does not conjugate moves');
  return k;
});
const RMAPI = []; RMAP.forEach((k, m) => { RMAPI[k] = m; });

// ---------- facelets ----------
const CF = [[8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11], [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51]];
const EF = [[5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25], [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14]];
const CN = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EN = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
function parse(s) {
  const cp = [], co = [], ep = [], eo = [];
  for (let i = 0; i < 8; i++) {
    let o = 0;
    while (o < 3 && s[CF[i][o]] !== 'U' && s[CF[i][o]] !== 'D') o++;
    const a = s[CF[i][(o + 1) % 3]], b = s[CF[i][(o + 2) % 3]];
    cp[i] = CN.findIndex((n) => n[1] === a && n[2] === b); co[i] = o;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EF[i][0]], b = s[EF[i][1]];
    let j = EN.indexOf(a + b), o = 0;
    if (j < 0) { j = EN.indexOf(b + a); o = 1; }
    ep[i] = j; eo[i] = o;
  }
  return mk(cp, co, ep, eo);
}

// ---------- coordinates ----------
// Getters read a flat piece array at offset o: W permutation entries, then W orientations (W = 8 corners, 12 edges).
function permRank(a, o, n) {
  let r = 0;
  for (let i = 0; i < n; i++) { let c = 0; for (let j = i + 1; j < n; j++) if (a[o + j] < a[o + i]) c++; r = r * (n - i) + c; }
  return r;
}
const BIN = []; for (let n = 0; n < 13; n++) { BIN[n] = []; for (let k = 0; k < 13; k++) BIN[n][k] = k === 0 ? 1 : n === 0 ? 0 : BIN[n - 1][k - 1] + (k <= n - 1 ? BIN[n - 1][k] : 0); }
const twistOf = (a, o) => { let r = 0; for (let i = 0; i < 7; i++) r = r * 3 + a[o + 8 + i]; return r; };
const flipOf = (a, o) => { let r = 0; for (let i = 0; i < 11; i++) r = r * 2 + a[o + 12 + i]; return r; };
// slice edges' positions (495) x their order (24); 0 when home
function ssOf(a, o) {
  let comb = 0, x = 0; const ord = [];
  for (let j = 11; j >= 0; j--) if (a[o + j] >= 8) { comb += BIN[11 - j][x + 1]; x++; ord.unshift(a[o + j] - 8); }
  return comb * 24 + permRank(ord, 0, 4);
}
const cpOf = (a, o) => permRank(a, o, 8);
const udOf = (a, o) => permRank(a, o, 8);
const cornersOf = (c) => c.cp.concat(c.co), edgesOf = (c) => c.ep.concat(c.eo);

// move table by breadth-first discovery of representatives (kept in one flat queue): table[x*18+m]
function moveTable(n, get, moves, edge) {
  const W = edge ? 12 : 8, M = edge ? 2 : 3, S = 2 * W;
  const t = new Uint16Array(n * 18), seen = new Uint8Array(n), q = new Int8Array(n * S), tmp = new Int8Array(S);
  for (let i = 0; i < W; i++) q[i] = i;
  seen[get(q, 0)] = 1;
  let cnt = 1;
  for (let h = 0; h < cnt; h++) {
    const o = h * S, x = get(q, o);
    for (const m of moves) {
      const p = edge ? MOVE[m].ep : MOVE[m].cp, r = edge ? MOVE[m].eo : MOVE[m].co;
      for (let i = 0; i < W; i++) { tmp[i] = q[o + p[i]]; tmp[W + i] = (q[o + W + p[i]] + r[i]) % M; }
      const y = get(tmp, 0);
      t[x * 18 + m] = y;
      if (!seen[y]) { seen[y] = 1; q.set(tmp, cnt++ * S); }
    }
  }
  if (cnt !== n) throw new Error('coordinate size');
  return t;
}
const ALL = [...Array(18).keys()];
const TW = moveTable(2187, twistOf, ALL, false);
const FL = moveTable(2048, flipOf, ALL, true);
const SS = moveTable(11880, ssOf, ALL, true);
const CPM = moveTable(40320, cpOf, ALL, false);
const UDM = moveTable(40320, udOf, G1, true);
const COMB = new Uint16Array(11880); for (let i = 0; i < 11880; i++) COMB[i] = (i / 24) | 0;

// pruning table over a product of two coordinates (a*n2+b), breadth-first
function prune(n1, n2, t1, t2, moves) {
  const N = n1 * n2, p = new Int8Array(N).fill(-1);
  p[0] = 0;
  let done = 1;
  for (let d = 0; done < N; d++) {
    const back = done > N / 2;
    for (let i = 0; i < N; i++) {
      if (back ? p[i] >= 0 : p[i] !== d) continue;
      const a = ((i / n2) | 0) * 18, b = (i % n2) * 18;
      for (const m of moves) {
        const j = t1[a + m] * n2 + t2[b + m];
        if (back) { if (p[j] === d) { p[i] = d + 1; done++; break; } }
        else if (p[j] < 0) { p[j] = d + 1; done++; }
      }
    }
  }
  return p;
}
// slice-only table over 495 combos
const CM = new Uint16Array(495 * 18);
for (let i = 0; i < 495; i++) for (let m = 0; m < 18; m++) CM[i * 18 + m] = COMB[SS[i * 24 * 18 + m]];
const SPM = new Uint16Array(24 * 18); for (let i = 0; i < 24 * 18; i++) SPM[i] = SS[i];
const P1T = prune(2187, 495, TW, CM, ALL);
const P1F = prune(2048, 495, FL, CM, ALL);
const P1X = prune(2187, 2048, TW, FL, ALL);
const P2C = prune(40320, 24, CPM, SPM, G1);
const P2E = prune(40320, 24, UDM, SPM, G1);

// ---------- search ----------
const P2CAP = 12;
let nodes = 0, limit = 0, B = 0, best = null, ABORT = {};
const path = new Int8Array(40), path2 = new Int8Array(40);
let V; // current view
let R1 = RMAP, R2 = RMAP.map((m) => RMAP[m]);

const h1 = (t, f, s) => {
  const c = COMB[s]; let a = P1T[t * 495 + c]; const b = P1F[f * 495 + c], x = P1X[t * 2048 + f];
  if (b > a) a = b; return x > a ? x : a;
};
// Exact phase-1 distance of every (twist, flip, slice) coset within 5 moves of G1, in an open-addressing hash.
const NEAR = 5, HB = 18, HMASK = (1 << HB) - 1, EMPTY = 0xffffffff;
const HK = new Uint32Array(1 << HB).fill(EMPTY), HD = new Int8Array(1 << HB);
const slot = (k) => { let i = Math.imul(k, 0x9e3779b1) >>> (32 - HB); while (HK[i] !== k && HK[i] !== EMPTY) i = (i + 1) & HMASK; return i; };
const key = (t, f, c) => (t * 2048 + f) * 495 + c;
const nbr = (k, m) => { const c = k % 495, f = ((k / 495) | 0) % 2048, t = (k / 1013760) | 0; return key(TW[t * 18 + m], FL[f * 18 + m], CM[c * 18 + m]); };
HK[slot(0)] = 0; HD[slot(0)] = 0;
for (let d = 0; d < NEAR; d++)
  for (let x = 0; x <= HMASK; x++) {
    if (HK[x] === EMPTY || HD[x] !== d) continue;
    for (let m = 0; m < 18; m++) {
      const j = nbr(HK[x], m), i = slot(j);
      if (HK[i] === EMPTY) { HK[i] = j; HD[i] = d + 1; }
    }
  }
// ---------- phase-1 distance up to 8, reduced by the 8 rotations that keep the UD axis ----------
// Conjugating by such a rotation maps moves to moves and G1 to G1, so a coset's distance is the same as its
// conjugate's. (flip, slice) pairs fall into ~127K classes; two bits per (class, twist) say: 3 within 6 moves,
// 2 exactly 7, 1 exactly 8, 0 farther.
const SU4 = mk([3, 0, 1, 2, 7, 4, 5, 6], Z8, [3, 0, 1, 2, 7, 4, 5, 6, 11, 8, 9, 10], [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1]);
const SF2 = mk([5, 4, 7, 6, 1, 0, 3, 2], Z8, [6, 5, 4, 7, 2, 1, 0, 3, 9, 8, 11, 10], Z12);
const SYM = [];
for (let a = 0; a < 2; a++) for (let b = 0; b < 4; b++) { let S = ID; for (let i = 0; i < a; i++) S = mul(S, SF2); for (let i = 0; i < b; i++) S = mul(S, SU4); SYM.push(S); }
const SYMI = SYM.map(inv);
const SINV = SYM.map((S) => SYM.findIndex((T) => same(mul(S, T), ID)));
SYM.forEach((S, s) => MOVE.forEach((mv, m) => {
  const k = MOVE.findIndex((x) => same(x, mul(mul(SYMI[s], mv), S)));
  if (k < 0 || isG1[k] !== isG1[m]) throw new Error('bad symmetry');
}));
// twist of the conjugate S^-1 c S
const TC = new Uint16Array(2187 * 8);
for (let t = 0; t < 2187; t++) {
  const co = []; let x = t, sum = 0;
  for (let i = 6; i >= 0; i--) { co[i] = x % 3; sum += co[i]; x = (x / 3) | 0; }
  co[7] = (3 - (sum % 3)) % 3;
  const c = mk(ID.cp, co, ID.ep, Z12);
  for (let s = 0; s < 8; s++) TC[t * 8 + s] = twistOf(cornersOf(mul(mul(SYMI[s], c), SYM[s])), 0);
}
// slice positions of each comb value
const COMBEP = [];
for (let a = 0; a < 12; a++) for (let b = a + 1; b < 12; b++) for (let c = b + 1; c < 12; c++) for (let d = c + 1; d < 12; d++) {
  const ep = [], pos = [a, b, c, d]; let u = 0, v = 8;
  for (let i = 0; i < 12; i++) ep[i] = pos.includes(i) ? v++ : u++;
  COMBEP[COMB[ssOf(ep.concat(Z12), 0)]] = ep;
}
const combOf = (ep) => { let comb = 0, x = 0; for (let j = 11; j >= 0; j--) if (ep[j] >= 8) { comb += BIN[11 - j][x + 1]; x++; } return comb; };
// (flip*495 + comb) of the conjugate by symmetry s
const fsConj = (fs, s) => {
  const ep = COMBEP[fs % 495], f = (fs / 495) | 0, S = SYM[s], Si = SYMI[s], e2 = [];
  let flip = 0, par = 0;
  for (let k = 0; k < 11; k++) par ^= (f >>> k) & 1; // edge 11's orientation makes the total even
  for (let i = 0; i < 12; i++) {
    const j = S.ep[i], src = ep[j], o = j < 11 ? (f >>> (10 - j)) & 1 : par;
    e2[i] = Si.ep[src];
    if (i < 11) flip = flip * 2 + ((Si.eo[src] + o + S.eo[i]) & 1);
  }
  return flip * 495 + combOf(e2);
};
const NFS = 2048 * 495, FSC = new Int32Array(NFS).fill(-1), REP = [], STAB = [];
for (let fs = 0; fs < NFS; fs++) {
  if (FSC[fs] >= 0) continue;
  const cls = REP.length, st = [];
  REP.push(fs);
  for (let s = 0; s < 8; s++) {
    const x = fsConj(fs, s);
    if (x === fs && s) st.push(s);
    if (FSC[x] < 0) FSC[x] = (cls << 3) | SINV[s];
  }
  STAB.push(st);
}
const NCLS = REP.length, DC = new Int32Array(((NCLS * 2187) >>> 4) + 1);
const dget = (i) => (DC[i >>> 4] >>> ((i & 15) << 1)) & 3;
const dset = (i, v) => { DC[i >>> 4] |= v << ((i & 15) << 1); };
const canon = (t, fs) => { const v = FSC[fs]; return (v >>> 3) * 2187 + TC[t * 8 + (v & 7)]; };
{
  const CMV = new Uint32Array(NCLS * 18), HS = new Uint8Array(NCLS); // class x move -> FSC value of the result
  for (let k = 0; k < NCLS; k++) {
    const fs = REP[k], f = (fs / 495) | 0, c = fs % 495;
    for (let m = 0; m < 18; m++) CMV[k * 18 + m] = FSC[FL[f * 18 + m] * 495 + CM[c * 18 + m]];
    HS[k] = STAB[k].length;
  }
  let fr = new Uint32Array([canon(0, 0)]), nx = new Uint32Array(1 << 21);
  dset(fr[0], 3);
  for (let d = 0; d < 8; d++) {
    const code = d < 6 ? 3 : d === 6 ? 2 : 1; // for depth d + 1
    let n = 0;
    fr.sort();
    for (let x = 0; x < fr.length; x++) {
      const cls = (fr[x] / 2187) | 0, t = fr[x] % 2187;
      for (let m = 0; m < 18; m++) {
        const v = CMV[cls * 18 + m], c2 = v >>> 3, t3 = TC[TW[t * 18 + m] * 8 + (v & 7)], i = c2 * 2187 + t3;
        if (dget(i)) continue;
        dset(i, code);
        if (HS[c2]) for (const s of STAB[c2]) { const j = c2 * 2187 + TC[t3 * 8 + s]; if (!dget(j)) dset(j, code); }
        if (d < 7) { if (n === nx.length) { const g = new Uint32Array(n * 2); g.set(nx); nx = g; } nx[n++] = i; }
      }
    }
    fr = nx.slice(0, n);
  }
}
const in8 = (t, f, c) => dget(canon(t, f * 495 + c)) !== 0;

// can the coset (t, f, slice-sorted s) reach G1 in at most r (<= 8) moves? false only when it surely cannot
const within = (t, f, s, r) => {
  if (r > NEAR) return dget(canon(t, f * 495 + COMB[s])) >= 9 - r;
  const i = slot(key(t, f, COMB[s]));
  return HK[i] !== EMPTY && HD[i] <= r;
};
const XR = 8; // deepest remaining depth `within` decides
// moves m may follow last? (no same face; opposite faces only in order U D, R L, F B)
const OKT = new Uint8Array(19 * 18); // OKT[(last+1)*18+m]
for (let l = -1; l < 18; l++) for (let m = 0; m < 18; m++) { const a = (l / 3) | 0, b = (m / 3) | 0; OKT[(l + 1) * 18 + m] = l < 0 || (a !== b && a !== b + 3) ? 1 : 0; }
const ok = (last, m) => OKT[(last + 1) * 18 + m] === 1;

function p1(g, d1, t0, f0, s0, t1, f1, s1, t2, f2, s2, cp, last) {
  if (g === d1) { phase2Leaf(d1, cp, s0, last); return; }
  for (let m = 0; m < 18; m++) {
    if (!ok(last, m)) continue;
    if (g + 1 === d1 && d1 > 0 && isG1[m]) continue;
    if (++nodes > limit && best) throw ABORT;
    const nt0 = TW[t0 * 18 + m], nf0 = FL[f0 * 18 + m], ns0 = SS[s0 * 18 + m], r = d1 - g - 1;
    if (r <= XR ? !within(nt0, nf0, ns0, r) : h1(nt0, nf0, ns0) > r) continue;
    const m1 = R1[m], m2 = R2[m];
    const nt1 = TW[t1 * 18 + m1], nf1 = FL[f1 * 18 + m1], ns1 = SS[s1 * 18 + m1];
    const rt = B - 2 - g; // moves left for a strictly shorter solution
    if (rt <= XR ? !within(nt1, nf1, ns1, rt) : h1(nt1, nf1, ns1) > rt) continue;
    const nt2 = TW[t2 * 18 + m2], nf2 = FL[f2 * 18 + m2], ns2 = SS[s2 * 18 + m2];
    if (rt <= XR ? !within(nt2, nf2, ns2, rt) : h1(nt2, nf2, ns2) > rt) continue;
    path[g] = m;
    p1(g + 1, d1, nt0, nf0, ns0, nt1, nf1, ns1, nt2, nf2, ns2, CPM[cp * 18 + m], m);
  }
}

function phase2Leaf(d1, cp, sp, last) {
  const room = Math.min(B - 1 - d1, P2CAP);
  if (P2C[cp * 24 + sp] > room) return;
  let ep = V.cube.ep;
  for (let i = 0; i < d1; i++) { const mv = MOVE[path[i]].ep, e = ep; ep = e.map((_, k) => e[mv[k]]); }
  const ud = permRank(ep, 0, 8);
  const h0 = Math.max(P2C[cp * 24 + sp], P2E[ud * 24 + sp]);
  for (let d2 = h0; d2 <= room; d2++) {
    if (p2(0, d2, cp, ud, sp, last)) {
      B = d1 + d2;
      const seq = [];
      for (let i = 0; i < d1; i++) seq.push(path[i]);
      for (let i = 0; i < d2; i++) seq.push(path2[i]);
      best = V.toOrig(seq);
      return;
    }
  }
}

function p2(g, d2, cp, ud, sp, last) {
  if (g === d2) return cp === 0 && ud === 0 && sp === 0;
  for (let k = 0; k < 10; k++) {
    const m = G1[k];
    if (!ok(last, m)) continue;
    if (++nodes > limit && best) throw ABORT;
    const nc = CPM[cp * 18 + m], nu = UDM[ud * 18 + m], ns = SPM[sp * 18 + m];
    const a = P2C[nc * 24 + ns], b = P2E[nu * 24 + ns];
    if (g + 1 + (a > b ? a : b) > d2) continue;
    path2[g] = m;
    if (p2(g + 1, d2, nc, nu, ns, m)) return true;
  }
  return false;
}

const invMove = (m) => m - (m % 3) + 2 - (m % 3);
function makeViews(c) {
  const out = [];
  for (const inverse of [false, true]) {
    let x = inverse ? inv(c) : c;
    for (let a = 0; a < 3; a++) {
      const cube = x, rot = a, iv = inverse;
      const toOrig = (seq) => {
        let s = seq.map((m) => { for (let r = 0; r < rot; r++) m = RMAPI[m]; return m; });
        if (iv) s = s.reverse().map(invMove);
        return s;
      };
      const y = conj(x), z = conj(y);
      const st = [];
      for (const w of [x, y, z]) { const C = cornersOf(w), E = edgesOf(w); st.push(twistOf(C, 0), flipOf(E, 0), ssOf(E, 0)); }
      out.push({ cube, toOrig, st, cp: cpOf(cornersOf(x), 0) });
      x = y;
    }
  }
  return out;
}

function solve(c, budget) {
  const views = makeViews(c);
  nodes = 0; limit = budget; B = 23; best = null;
  try {
    for (let d1 = 0; d1 < B; d1++) {
      for (const v of views) {
        const s = v.st;
        if (h1(s[0], s[1], s[2]) > d1) continue;
        V = v;
        p1(0, d1, s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], s[8], v.cp, -1);
      }
      if (!best && d1 === 22) { B = 40; d1 = -1; } // never expected: widen and retry
    }
  } catch (e) { if (e !== ABORT) throw e; }
  return best;
}

// ---------- driver ----------
const check = (c, seq) => { let x = c; for (const m of seq) x = mul(x, MOVE[m]); return same(x, ID); };
const ids = readdirSync(IN).sort();
let left = TOTAL_BUDGET;
ids.forEach((id, k) => {
  const budget = Math.floor(left / (ids.length - k));
  let text = '\n';
  try {
    const c = parse(readFileSync(join(IN, id, 'cube.txt'), 'utf8').trim());
    const seq = solve(c, budget);
    if (seq && check(c, seq)) text = seq.map(NAME).join(' ') + '\n';
  } catch (e) { console.error(id, e); }
  left -= Math.min(nodes, budget);
  mkdirSync(join(OUT, id), { recursive: true });
  writeFileSync(join(OUT, id, 'solution.txt'), text);
});

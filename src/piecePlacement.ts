/**
 * 2D exact overlap and structural placement validation for C12 pieces.
 */
import { type Exact, ROOT3, ZERO, abs, add, cmp, half, max, min, mul, neg, sub } from "./scalar.js";
import { type ExactVec3, type Yaw, mApply, rotY, vAdd, vEq, vSub, vec, wrapYaw, yawCos, yawSin } from "./rotation.js";
import { steps } from "./transform.js";
import {
    type PieceKind,
    type PiecePose,
    type PlacedPiece,
    type Socket,
    SIDE,
    STOREY,
    TRI_CORNER_YAWS,
    TRI_EDGE_YAWS,
    worldSockets,
} from "./pieces.js";

const HALF_SIDE = half(SIDE);
const NEG_HALF_SIDE = neg(HALF_SIDE);
const SLAB_CLEARANCE: Exact = steps(2); // 0.50 m minimum vertical clearance between overlapping slabs

const SQ_CORNERS: ExactVec3[] = [
    vec(NEG_HALF_SIDE, ZERO, NEG_HALF_SIDE), vec(HALF_SIDE, ZERO, NEG_HALF_SIDE),
    vec(HALF_SIDE, ZERO, HALF_SIDE), vec(NEG_HALF_SIDE, ZERO, HALF_SIDE),
];
const TRI_CORNERS: ExactVec3[] = TRI_CORNER_YAWS.map((y) => mApply(rotY(y), vec(ZERO, ZERO, ROOT3)));

const exactVecKey = (v: ExactVec3): string => `${v.x.a}/${v.x.b}/${v.x.k}|${v.y.a}/${v.y.b}/${v.y.k}|${v.z.a}/${v.z.b}/${v.z.k}`;

const isTriangleSlab = (k: PieceKind): boolean =>
    k === "FoundationTriangle" || k === "FloorTriangle" || k === "RoofTriangle";
const isGroundPad = (k: PieceKind): boolean =>
    k === "FoundationSquare" || k === "FoundationTriangle" || k === "Street";
const isSlab = (k: PieceKind): boolean =>
    isGroundPad(k) || k === "Floor" || k === "FloorTriangle" || k === "Roof" || k === "RoofTriangle";
const isEdgePiece = (k: PieceKind): boolean => k === "Wall" || k === "Doorway";

const sameEdge = (a: Socket, b: Socket): boolean => {
    const ay = wrapYaw(a.yaw);
    const by = wrapYaw(b.yaw);
    return vEq(a.mid, b.mid) && (ay === by || ay === wrapYaw(by + 6));
};

function canonicalEdgeKey(mid: ExactVec3, yaw: Yaw): string {
    const y = wrapYaw(yaw);
    const canonYaw = Math.min(y, wrapYaw(y + 6));
    return `${exactVecKey(mid)}@${canonYaw}`;
}

function projectRange(verts: ExactVec3[], axis: Yaw): [Exact, Exact] {
    const nx = yawSin(axis);
    const nz = yawCos(axis);
    let lo = add(mul(verts[0].x, nx), mul(verts[0].z, nz));
    let hi = lo;
    for (let i = 1; i < verts.length; i++) {
        const d = add(mul(verts[i].x, nx), mul(verts[i].z, nz));
        lo = min(lo, d);
        hi = max(hi, d);
    }
    return [lo, hi];
}

function slabsOverlap2D(aKind: PieceKind, aPose: PiecePose, bKind: PieceKind, bPose: PiecePose): boolean {
    const aTri = isTriangleSlab(aKind);
    const bTri = isTriangleSlab(bKind);
    const rotA = rotY(aPose.yaw);
    const rotB = rotY(bPose.yaw);
    const vertsA = (aTri ? TRI_CORNERS : SQ_CORNERS).map((c) => vAdd(aPose.pos, mApply(rotA, c)));
    const vertsB = (bTri ? TRI_CORNERS : SQ_CORNERS).map((c) => vAdd(bPose.pos, mApply(rotB, c)));
    const axesA = (aTri ? TRI_EDGE_YAWS : [0, 3]).map((a) => wrapYaw(aPose.yaw + a));
    const axesB = (bTri ? TRI_EDGE_YAWS : [0, 3]).map((a) => wrapYaw(bPose.yaw + a));
    for (const axis of [...axesA, ...axesB]) {
        const [aLo, aHi] = projectRange(vertsA, axis);
        const [bLo, bHi] = projectRange(vertsB, axis);
        if (cmp(max(aLo, bLo), min(aHi, bHi)) >= 0)
            return false;
    }
    return true;
}

export interface IndexedSlabEntry {
    readonly kind: PieceKind;
    readonly pose: PiecePose;
    readonly groundPad: boolean;
}

/**
 * Incremental exact C12 occupancy index for zero-allocation interactive cursor snapping
 * and authoritative room placement validation.
 */
export interface PlacementIndex {
    readonly pieces: PlacedPiece[];
    readonly slabs: IndexedSlabEntry[];
    readonly wallEdgeKeys: Set<string>;
    readonly edgePieceKindByKey: Map<string, PieceKind>;
    readonly doorwayEdgeKeys: Set<string>;
    readonly doorLeafEdgeKeys: Set<string>;
    readonly baseEdgeKeys: Set<string>;
    readonly slabEdgesByKind: Map<PieceKind, Array<{ yaw: Yaw; edges: ReadonlySet<string> }>>;
    readonly triTopBases: Map<string, PlacedPiece>;
    readonly sqTopBases: Map<string, PlacedPiece>;
    readonly sqCellBases: Map<string, PlacedPiece>;
    readonly stairByPos: Map<string, PlacedPiece>;
    readonly floorOrRoofKeys: Set<string>;
}

/** Indexes a single placed piece into `index` in O(1) exact cyclotomic key operations. */
export function addPieceToPlacementIndex(index: PlacementIndex, p: PlacedPiece): void {
    const pPose: PiecePose = { pos: p.pose.pos, yaw: wrapYaw(p.pose.yaw) };
    const normalized: PlacedPiece = pPose.yaw === p.pose.yaw ? p : { ...p, pose: pPose };
    index.pieces.push(normalized);

    if (isSlab(p.kind)) {
        index.slabs.push({ kind: p.kind, pose: pPose, groundPad: isGroundPad(p.kind) });
    }
    if (isEdgePiece(p.kind)) {
        const edgeKey = canonicalEdgeKey(pPose.pos, pPose.yaw);
        index.wallEdgeKeys.add(edgeKey);
        if (!index.edgePieceKindByKey.has(edgeKey)) {
            index.edgePieceKindByKey.set(edgeKey, p.kind);
        }
        if (p.kind === "Doorway") {
            index.doorwayEdgeKeys.add(edgeKey);
        }
    } else if (p.kind === "DoorLeaf") {
        index.doorLeafEdgeKeys.add(canonicalEdgeKey(pPose.pos, pPose.yaw));
    }
    if (p.kind === "Floor" || p.kind === "Roof") {
        index.floorOrRoofKeys.add(exactVecKey(pPose.pos));
    }
    if (p.kind === "Stairs") {
        const stairKey = exactVecKey(pPose.pos);
        if (!index.stairByPos.has(stairKey)) {
            index.stairByPos.set(stairKey, normalized);
        }
    }
    if (p.kind === "Floor" || p.kind === "Roof" || p.kind === "FloorTriangle" || p.kind === "RoofTriangle") {
        const tmpl: PieceKind = isTriangleSlab(p.kind) ? "FoundationTriangle" : "FoundationSquare";
        const edges = new Set<string>();
        for (const s of worldSockets(tmpl, pPose)) {
            if (s.kind === "edge")
                edges.add(canonicalEdgeKey(s.mid, s.yaw));
        }
        let list = index.slabEdgesByKind.get(p.kind);
        if (!list) {
            list = [];
            index.slabEdgesByKind.set(p.kind, list);
        }
        list.push({ yaw: pPose.yaw, edges });
    }
    if (p.kind === "FoundationSquare" || p.kind === "FoundationTriangle" || p.kind === "Floor" || p.kind === "FloorTriangle") {
        const tri = isTriangleSlab(p.kind);
        for (const s of worldSockets(p.kind, pPose)) {
            if (s.kind === "edge")
                index.baseEdgeKeys.add(canonicalEdgeKey(s.mid, s.yaw));
            else if (s.kind === "top")
                (tri ? index.triTopBases : index.sqTopBases).set(exactVecKey(s.mid), normalized);
            else if (s.kind === "cell" && !tri)
                index.sqCellBases.set(exactVecKey(s.mid), normalized);
        }
    }
}

/** Builds a reusable exact C12 `PlacementIndex` from `existing` pieces. */
export function createPlacementIndex(existing: readonly PlacedPiece[] = []): PlacementIndex {
    const index: PlacementIndex = {
        pieces: [],
        slabs: [],
        wallEdgeKeys: new Set<string>(),
        edgePieceKindByKey: new Map<string, PieceKind>(),
        doorwayEdgeKeys: new Set<string>(),
        doorLeafEdgeKeys: new Set<string>(),
        baseEdgeKeys: new Set<string>(),
        slabEdgesByKind: new Map<PieceKind, Array<{ yaw: Yaw; edges: ReadonlySet<string> }>>(),
        triTopBases: new Map<string, PlacedPiece>(),
        sqTopBases: new Map<string, PlacedPiece>(),
        sqCellBases: new Map<string, PlacedPiece>(),
        stairByPos: new Map<string, PlacedPiece>(),
        floorOrRoofKeys: new Set<string>(),
    };
    for (const p of existing) {
        addPieceToPlacementIndex(index, p);
    }
    return index;
}

/**
 * Validates whether `kind` can be placed at `rawPose` using a pre-built `PlacementIndex`
 * without per-call Set/Map allocations across existing pieces.
 */
export function canPlaceWithIndex(index: PlacementIndex, kind: PieceKind, rawPose: PiecePose): { ok: boolean; reason: string } {
    const pose: PiecePose = { pos: rawPose.pos, yaw: wrapYaw(rawPose.yaw) };
    const groundPad = isGroundPad(kind);
    const slab = isSlab(kind);
    const poseKey = exactVecKey(pose.pos);

    if (slab) {
        for (const s of index.slabs) {
            const band = groundPad && s.groundPad ? STOREY : SLAB_CLEARANCE;
            if (cmp(abs(sub(s.pose.pos.y, pose.pos.y)), band) < 0 && slabsOverlap2D(s.kind, s.pose, kind, pose)) {
                return { ok: false, reason: `a ${s.kind} already stands there` };
            }
        }
    } else if (isEdgePiece(kind)) {
        const occupiedKind = index.edgePieceKindByKey.get(canonicalEdgeKey(pose.pos, pose.yaw));
        if (occupiedKind !== undefined) {
            return { ok: false, reason: `a ${occupiedKind} already stands there` };
        }
    } else if (kind === "DoorLeaf") {
        const edgeKey = canonicalEdgeKey(pose.pos, pose.yaw);
        if (index.doorLeafEdgeKeys.has(edgeKey)) {
            return { ok: false, reason: "a DoorLeaf already stands there" };
        }
    } else if (kind === "Stairs") {
        if (index.stairByPos.has(poseKey)) {
            return { ok: false, reason: "a Stairs already stands there" };
        }
    }

    if (groundPad)
        return { ok: true, reason: "" };

    if (kind === "DoorLeaf") {
        const framed = index.doorwayEdgeKeys.has(canonicalEdgeKey(pose.pos, pose.yaw));
        return framed ? { ok: true, reason: "" } : { ok: false, reason: "a DoorLeaf needs a Doorway at the same edge" };
    }

    const oneStoreyUp = vec(ZERO, STOREY, ZERO);
    if (isEdgePiece(kind)) {
        const hereEdgeKey = canonicalEdgeKey(pose.pos, pose.yaw);
        const heldByBase = index.baseEdgeKeys.has(hereEdgeKey);
        const lowerEdgeKey = canonicalEdgeKey(vSub(pose.pos, oneStoreyUp), pose.yaw);
        const heldByWall = index.wallEdgeKeys.has(lowerEdgeKey);
        return heldByBase || heldByWall ? { ok: true, reason: "" } : { ok: false, reason: `a ${kind} needs a foundation, floor, or wall below` };
    }

    const hasEdgeWall = (cellKind: PieceKind, cellPose: PiecePose): boolean =>
        worldSockets(cellKind, cellPose).some((e) => e.kind === "edge" && index.wallEdgeKeys.has(canonicalEdgeKey(e.mid, e.yaw)));

    const hasAdjSlab = (slabKind: PieceKind, slabPose: PiecePose): boolean => {
        const peers = index.slabEdgesByKind.get(slabKind);
        if (!peers || peers.length === 0)
            return false;
        const tri = isTriangleSlab(slabKind);
        const templateKind: PieceKind = tri ? "FoundationTriangle" : "FoundationSquare";
        const myEdges = worldSockets(templateKind, slabPose).filter((e) => e.kind === "edge").map((e) => canonicalEdgeKey(e.mid, e.yaw));
        for (const peer of peers) {
            if (!tri && wrapYaw(peer.yaw - slabPose.yaw) % 3 !== 0)
                continue;
            if (myEdges.some((k) => peer.edges.has(k)))
                return true;
        }
        return false;
    };

    if (kind === "FloorTriangle" || kind === "RoofTriangle") {
        const below = index.triTopBases.get(poseKey);
        if (!below)
            return { ok: false, reason: `a ${kind} needs a triangle foundation or triangle floor one storey below it` };
        if (wrapYaw(pose.yaw - below.pose.yaw) % 4 !== 0)
            return { ok: false, reason: `${kind} yaw must align in 120° steps with triangle support below` };
        return hasEdgeWall(below.kind, below.pose) || hasAdjSlab(kind, pose)
            ? { ok: true, reason: "" }
            : { ok: false, reason: `a ${kind} needs a wall under one of its edges` };
    }

    if (kind === "Floor" || kind === "Roof") {
        const stairAtCell = index.stairByPos.has(poseKey);
        const stairOneBelow = index.stairByPos.get(exactVecKey(vSub(pose.pos, oneStoreyUp)));
        if (kind === "Floor" && (stairAtCell || stairOneBelow))
            return { ok: false, reason: "a Floor cannot cap or occupy a stairwell cell" };
        if (kind === "Roof" && stairOneBelow)
            return { ok: false, reason: "a flat Roof cannot directly cap an open stairwell one storey below" };
        const below = index.sqTopBases.get(poseKey);
        if (below) {
            if (wrapYaw(pose.yaw - below.pose.yaw) % 3 !== 0)
                return { ok: false, reason: `${kind} yaw must align in 90° steps with support below` };
            return hasEdgeWall("FoundationSquare", below.pose) || hasAdjSlab(kind, pose)
                ? { ok: true, reason: "" }
                : { ok: false, reason: `a ${kind} needs a wall under one of its edges` };
        }
        if (kind === "Roof") {
            const twoStoreysDownPos = vSub(vSub(pose.pos, oneStoreyUp), oneStoreyUp);
            const candidateStair = !stairAtCell ? index.stairByPos.get(exactVecKey(twoStoreysDownPos)) : undefined;
            const stairBelow = candidateStair && !index.stairByPos.has(exactVecKey(vAdd(candidateStair.pose.pos, oneStoreyUp)))
                ? candidateStair
                : undefined;
            if (stairBelow) {
                if (wrapYaw(pose.yaw - stairBelow.pose.yaw) % 3 !== 0)
                    return { ok: false, reason: "Roof yaw must align in 90° steps with stairwell below" };
                return hasEdgeWall("FoundationSquare", { pos: vSub(pose.pos, oneStoreyUp), yaw: pose.yaw }) || hasAdjSlab("Roof", pose)
                    ? { ok: true, reason: "" }
                    : { ok: false, reason: "a Roof above a stairwell needs a supporting wall at the storey below" };
            }
        }
        return { ok: false, reason: `a ${kind} needs a square foundation, floor, or stairwell below it` };
    }

    // Stairs
    const topPos = vAdd(pose.pos, oneStoreyUp);
    if (index.floorOrRoofKeys.has(exactVecKey(topPos)))
        return { ok: false, reason: "stairs cannot rise into a solid floor or flat roof above" };
    const baseCell = index.sqCellBases.get(poseKey);
    if (baseCell)
        return wrapYaw(pose.yaw - baseCell.pose.yaw) % 3 === 0 ? { ok: true, reason: "" } : { ok: false, reason: "stairs yaw must align in 90° steps with base below" };
    const stairUnder = index.stairByPos.get(exactVecKey(vSub(pose.pos, oneStoreyUp)));
    if (stairUnder) {
        if (wrapYaw(pose.yaw - stairUnder.pose.yaw) % 3 !== 0)
            return { ok: false, reason: "stairs yaw must align in 90° steps with stairs below" };
        return hasEdgeWall("FoundationSquare", pose) || hasAdjSlab("Floor", pose)
            ? { ok: true, reason: "" }
            : { ok: false, reason: "upper stairs need a wall or adjacent floor" };
    }
    return { ok: false, reason: "stairs need a square foundation, floor, or stairwell below" };
}

/** Whether a piece may be placed at a pose, given what stands already. */
export function canPlace(existing: readonly PlacedPiece[], kind: PieceKind, rawPose: PiecePose): { ok: boolean; reason: string } {
    return canPlaceWithIndex(createPlacementIndex(existing), kind, rawPose);
}

import assert from "node:assert/strict";
import { test } from "node:test";
import {
    STOREY,
    ZERO,
    addPieceToPlacementIndex,
    canPlace,
    canPlaceWithIndex,
    createPlacementIndex,
    vec,
    worldSockets,
    type PieceKind,
    type PlacedPiece,
} from "../src/index.js";

function assertParity(existing: readonly PlacedPiece[], index: ReturnType<typeof createPlacementIndex>, kind: PieceKind, pos: ReturnType<typeof vec>, yaw: number): void {
    const pose = { pos, yaw };
    assert.deepEqual(canPlaceWithIndex(index, kind, pose), canPlace(existing, kind, pose));
}

test("PlacementIndex matches canPlace across foundations, walls, doorways, DoorLeaf, and upper floors", () => {
    const existing: PlacedPiece[] = [];
    const index = createPlacementIndex();

    const origin = vec(ZERO, ZERO, ZERO);
    assertParity(existing, index, "FoundationSquare", origin, 0);

    const f1: PlacedPiece = { kind: "FoundationSquare", pose: { pos: origin, yaw: 0 } };
    existing.push(f1);
    addPieceToPlacementIndex(index, f1);

    // Duplicate foundation must fail identically
    assertParity(existing, index, "FoundationSquare", origin, 0);

    const edges = worldSockets("FoundationSquare", f1.pose).filter((s) => s.kind === "edge");
    assert.equal(edges.length, 4);

    // Wall on edge 0, Doorway on edge 1
    const wallEdge = edges[0]!;
    const doorEdge = edges[1]!;
    assertParity(existing, index, "Wall", wallEdge.mid, wallEdge.yaw);
    assertParity(existing, index, "DoorLeaf", doorEdge.mid, doorEdge.yaw); // fails without Doorway

    const wall: PlacedPiece = { kind: "Wall", pose: { pos: wallEdge.mid, yaw: wallEdge.yaw } };
    existing.push(wall);
    addPieceToPlacementIndex(index, wall);
    assertParity(existing, index, "Wall", wallEdge.mid, wallEdge.yaw); // duplicate wall fails

    assertParity(existing, index, "Doorway", doorEdge.mid, doorEdge.yaw);
    const doorway: PlacedPiece = { kind: "Doorway", pose: { pos: doorEdge.mid, yaw: doorEdge.yaw } };
    existing.push(doorway);
    addPieceToPlacementIndex(index, doorway);

    // DoorLeaf succeeds now that Doorway exists, then fails on second DoorLeaf
    assertParity(existing, index, "DoorLeaf", doorEdge.mid, doorEdge.yaw);
    const leaf: PlacedPiece = { kind: "DoorLeaf", pose: { pos: doorEdge.mid, yaw: doorEdge.yaw } };
    existing.push(leaf);
    addPieceToPlacementIndex(index, leaf);
    assertParity(existing, index, "DoorLeaf", doorEdge.mid, doorEdge.yaw);

    // Upper floor at y = STOREY supported by wall
    const floorPos = vec(ZERO, STOREY, ZERO);
    assertParity(existing, index, "Floor", floorPos, 0);
    const upperFloor: PlacedPiece = { kind: "Floor", pose: { pos: floorPos, yaw: 0 } };
    existing.push(upperFloor);
    addPieceToPlacementIndex(index, upperFloor);
    assertParity(existing, index, "Floor", floorPos, 0);
    assertParity(existing, index, "Roof", vec(ZERO, STOREY, ZERO), 0);
});

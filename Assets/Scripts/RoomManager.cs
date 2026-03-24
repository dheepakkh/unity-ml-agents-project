using UnityEngine;
using Unity.MLAgents;

public class RoomManager : MonoBehaviour
{
    [Header("Wall References")]
    public Transform wallSouth;
    public Transform wallEast;
    public Transform wallWest;
    public Transform wallNorthLeft;
    public Transform wallNorthRight;
    public Transform floor;

    [Header("Exit References")]
    public Transform exit;
    public Transform exitBlocker;

    [Header("Room Settings")]
    public float defaultRoomSize = 10f;
    public float wallThickness   = 0.5f;
    public float wallHeight      = 2f;

    // Exit gap width — must match your current exit opening size
    // Measure the gap between wall_north_left and wall_north_right in Unity
    public float exitGapWidth = 2f;

    private float currentRoomSize;

    // ─────────────────────────────────────────
    // Called every episode begin by EvacAgent
    // ─────────────────────────────────────────
    public void UpdateRoom(float newRoomSize)
    {
        currentRoomSize = newRoomSize;
        float half = newRoomSize / 2f;

        // ── FLOOR ────────────────────────────────────────────────────────────
        // Scale floor to match room size
        floor.localScale    = new Vector3(newRoomSize, 0.1f, newRoomSize);
        floor.localPosition = new Vector3(0f, 0f, 0f);

        // ── WALL SOUTH ───────────────────────────────────────────────────────
        // Full wall, no gap
        wallSouth.localScale    = new Vector3(newRoomSize, wallHeight, wallThickness);
        wallSouth.localPosition = new Vector3(0f, wallHeight / 2f, -half);

        // ── WALL EAST ────────────────────────────────────────────────────────
        wallEast.localScale    = new Vector3(wallThickness, wallHeight, newRoomSize);
        wallEast.localPosition = new Vector3(half, wallHeight / 2f, 0f);

        // ── WALL WEST ────────────────────────────────────────────────────────
        wallWest.localScale    = new Vector3(wallThickness, wallHeight, newRoomSize);
        wallWest.localPosition = new Vector3(-half, wallHeight / 2f, 0f);

        // ── WALL NORTH LEFT ──────────────────────────────────────────────────
        // North wall has exit gap — split into left and right segments
        // Left segment fills from west wall to left edge of exit gap
        float sideWallWidth = (newRoomSize - exitGapWidth) / 2f;

        wallNorthLeft.localScale    = new Vector3(sideWallWidth, wallHeight, wallThickness);
        wallNorthLeft.localPosition = new Vector3(
            -(exitGapWidth / 2f + sideWallWidth / 2f),
            wallHeight / 2f,
            half);

        // ── WALL NORTH RIGHT ─────────────────────────────────────────────────
        wallNorthRight.localScale    = new Vector3(sideWallWidth, wallHeight, wallThickness);
        wallNorthRight.localPosition = new Vector3(
            (exitGapWidth / 2f + sideWallWidth / 2f),
            wallHeight / 2f,
            half);

        // ── EXIT ─────────────────────────────────────────────────────────────
        // Keep exit centered in the north wall gap
        if (exit != null)
            exit.localPosition = new Vector3(0f, exit.localPosition.y, half);

        // ── EXIT BLOCKER ─────────────────────────────────────────────────────
        // Scale blocker to match exit gap width
        if (exitBlocker != null)
        {
            exitBlocker.localScale    = new Vector3(exitGapWidth, wallHeight, wallThickness);
            exitBlocker.localPosition = new Vector3(0f, wallHeight / 2f, half);
        }
    }

    // ─────────────────────────────────────────
    // Called from EvacAgent.OnEpisodeBegin
    // ─────────────────────────────────────────
    public float GetRoomSize()
    {
        return currentRoomSize;
    }
}

using UnityEngine;
using System.Collections.Generic;

public class ObstacleSpawner : MonoBehaviour
{
    [Header("Obstacle Settings")]
    public GameObject[] obstaclePrefabs;    // Drag your obstacle prefabs here
    public float obstacleHeight = 1f;       // Y position of obstacle centre
    public float obstacleSize  = 2f;        // Size of obstacle for overlap check

    [Header("Room Reference")]
    public RoomManager roomManager;         // Drag TrainingArea RoomManager here

    [Header("Exit Protection")]
    public Transform exitTransform;         // Drag exit Transform here
    public float exitClearRadius = 3f;      // No obstacles within this radius of exit

    [Header("Agent Protection")]  
    public Transform agentTransform;        // Drag Agent Transform here
    public float agentClearRadius = 2f;     // No obstacles within this radius of agent spawn

    // Track spawned obstacles for cleanup
    private List<GameObject> spawnedObstacles = new List<GameObject>();

    // ─────────────────────────────────────────
    // Called by EvacAgent.OnEpisodeBegin
    // ─────────────────────────────────────────
    public void SpawnObstacles(float roomSize, float obstacleDensity)
    {
        ClearObstacles();

        if (obstacleDensity <= 0f || obstaclePrefabs == null || obstaclePrefabs.Length == 0) return;

        int obstacleCount = Mathf.RoundToInt((roomSize / 20f) * 12 * obstacleDensity * 3f);
        float spawnRange = (roomSize / 2f) - 2.0f;

        // Debug.Log($"[ObstacleSpawner] Spawning {obstacleCount} obstacles for roomSize={roomSize}, density={obstacleDensity}");

        for (int i = 0; i < obstacleCount; i++)
        {
            bool placed = false;

            for (int attempt = 0; attempt < 30; attempt++)
            {
                Vector3 localPos = new Vector3(
                    Random.Range(-spawnRange, spawnRange),
                    obstacleHeight,
                    Random.Range(-spawnRange, spawnRange)
                );
                Vector3 worldPos = transform.TransformPoint(localPos);

                // Exit Protection
                if (exitTransform != null && Vector3.Distance(worldPos, exitTransform.position) < exitClearRadius)
                    continue;

                // Agent Protection
                if (agentTransform != null && Vector3.Distance(worldPos, agentTransform.position) < agentClearRadius)
                    continue;

                // Overlap Check
                Collider[] hits = Physics.OverlapSphere(worldPos, obstacleSize * 0.5f);
                bool blocked = false;
                foreach (var hit in hits)
                {
                    if (hit.CompareTag("Wall")) { blocked = true; break; }
                }

                if (!blocked)
                {
                    GameObject prefab = obstaclePrefabs[Random.Range(0, obstaclePrefabs.Length)];
                    GameObject obs = Instantiate(prefab, worldPos, Quaternion.Euler(0f, Random.Range(0f, 360f), 0f), transform);
                    spawnedObstacles.Add(obs);
                    placed = true;
                    break;
                }
            }

            if (!placed)
                Debug.LogWarning($"[ObstacleSpawner] Could not place obstacle {i} after 30 attempts.");
        }
    }

    // ─────────────────────────────────────────
    // Clear all spawned obstacles
    // ─────────────────────────────────────────
    public void ClearObstacles()
    {
        for (int i = spawnedObstacles.Count - 1; i >= 0; i--)
        {
            if (spawnedObstacles[i] != null)
                Destroy(spawnedObstacles[i]);   // Fixed: Destroy instead of DestroyImmediate
        }
        spawnedObstacles.Clear();
    }

    // ─────────────────────────────────────────
    // Cleanup on destroy
    // ─────────────────────────────────────────
    private void OnDestroy()
    {
        ClearObstacles();
    }
}
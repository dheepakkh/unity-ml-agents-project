using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;

public class EvacAgent : Agent
{
    [Header("Movement")]
    public float moveSpeed = 8f;
    public float turnSpeed = 180f;

    [Header("Environment")]
    public float roomSize = 10f;
    public int maxSteps = 1000;

    [Header("References")]
    public Transform exitTransform;
    public Transform roomCentre;

    [Header("Room Manager")]
    public RoomManager roomManager;

    [Header("Obstacle Spawner")]
    public ObstacleSpawner obstacleSpawner;

    [Header("Heuristic Debug")]
    public bool heuristicDebugMode = false;
    public float heuristicSpawnDistance = 3f;

    [Header("Boundary Safety")]
    public float boundaryMargin = 2f;

    // Episode metrics
    private Vector3 startPosition;
    private Vector3 lastPosition;
    private float pathLength;
    private int stepCount;
    private int collisionCount;
    private int successFlag;
    private float pathEfficiency;

    // Episode state
    private bool episodeActive = false;
    private bool episodeEnding = false;
    private bool physicsSettled = false;
    private int framesSinceEpisodeBegin = 0;

    private const int PHYSICS_SETTLE_FRAMES = 5;
    private int stuckFrames = 0;

    private Rigidbody rb;

    // ─────────────────────────────────────────
    // INITIALIZE
    // ─────────────────────────────────────────
    public override void Initialize()
    {
        rb = GetComponent<Rigidbody>();
        rb.mass = 70f;
        rb.drag = 4f;
        rb.angularDrag = 5f;
        rb.constraints = RigidbodyConstraints.FreezeRotationX |
                         RigidbodyConstraints.FreezeRotationZ;

        if (exitTransform == null)
            Debug.LogError($"[{gameObject.name}] Exit Transform NOT assigned!");
    }

    // ─────────────────────────────────────────
    // EPISODE BEGIN
    // ─────────────────────────────────────────
    public override void OnEpisodeBegin()
    {
        episodeActive = false;
        episodeEnding = false;
        physicsSettled = false;
        framesSinceEpisodeBegin = 0;
        stuckFrames = 0;

        rb.isKinematic = true;
        rb.velocity = Vector3.zero;
        rb.angularVelocity = Vector3.zero;

        //Curriculum parameters
        roomSize = Academy.Instance.EnvironmentParameters
            .GetWithDefault("room_size", roomSize);

        float obstacleDensity = Academy.Instance.EnvironmentParameters
            .GetWithDefault("obstacle_density", 0f);
        

        if (roomManager != null)
            roomManager.UpdateRoom(roomSize);

        if (obstacleSpawner != null)
            obstacleSpawner.SpawnObstacles(roomSize, obstacleDensity);

        if (heuristicDebugMode && exitTransform != null)
            SpawnInFrontOfExit();
        else
            SpawnRandom();

        startPosition = transform.localPosition;
        lastPosition = transform.localPosition;

        pathLength = 0f;
        stepCount = 0;
        collisionCount = 0;
        successFlag = 0;
        pathEfficiency = 0f;
    }

    // ─────────────────────────────────────────
    // SPAWN HELPERS
    // ─────────────────────────────────────────
    private void SpawnRandom()
    {
        float spawnRange = (roomSize / 2f) - 1.5f;

        transform.localPosition = new Vector3(
            Random.Range(-spawnRange, spawnRange),
            0.9f,
            Random.Range(-spawnRange, spawnRange)
        );

        transform.localRotation = Quaternion.Euler(
            0f,
            Random.Range(0f, 360f),
            0f
        );
    }

    private void SpawnInFrontOfExit()
    {
        Vector3 exitPos = (transform.parent != null)
            ? transform.parent.InverseTransformPoint(exitTransform.position)
            : exitTransform.position;

        Vector3 exitForward = exitTransform.forward;

        if (transform.parent != null)
            exitForward = transform.parent.InverseTransformDirection(exitForward);

        exitForward.y = 0f;
        exitForward.Normalize();

        Vector3 spawnPos = exitPos - exitForward * heuristicSpawnDistance;
        spawnPos.y = 0.9f;

        transform.localPosition = spawnPos;

        Vector3 lookDir = exitPos - spawnPos;
        lookDir.y = 0f;

        if (lookDir != Vector3.zero)
            transform.localRotation = Quaternion.LookRotation(lookDir);
    }

    // ─────────────────────────────────────────
    // OBSERVATIONS
    // ─────────────────────────────────────────
    public override void CollectObservations(VectorSensor sensor)
    {
        if (!physicsSettled || exitTransform == null)
        {
            sensor.AddObservation(new float[5]);
            return;
        }

        Vector3 exitPos;
        Vector3 agentPos;

        if (transform.parent != null)
        {
            exitPos = transform.parent.InverseTransformPoint(exitTransform.position);
            agentPos = transform.localPosition;
        }
        else
        {
            exitPos = exitTransform.position;
            agentPos = transform.position;
        }

        Vector3 dirToExit = exitPos - agentPos;
        dirToExit.y = 0f;
        dirToExit.Normalize();

        sensor.AddObservation(new Vector2(dirToExit.x, dirToExit.z));

        float dist = Vector3.Distance(agentPos, exitPos);
        float maxDiagonal = roomSize * 1.414f;

        sensor.AddObservation(dist / maxDiagonal);

        Vector3 fwd = transform.forward;
        sensor.AddObservation(new Vector2(fwd.x, fwd.z));
    }

    // ─────────────────────────────────────────
    // ACTIONS
    // ─────────────────────────────────────────
    public override void OnActionReceived(ActionBuffers actions)
    {
        if (!physicsSettled) return;

        stepCount++;

        int moveAction = actions.DiscreteActions[0];
        int turnAction = actions.DiscreteActions[1];

        Vector3 curLocalPos = transform.localPosition;
        pathLength += Vector3.Distance(lastPosition, curLocalPos);

        if (exitTransform != null)
        {
            Vector3 exitPos = (transform.parent != null)
                ? transform.parent.InverseTransformPoint(exitTransform.position)
                : exitTransform.position;

            float distNow    = Vector3.Distance(curLocalPos, exitPos);
            float distBefore = Vector3.Distance(lastPosition, exitPos);

            AddReward((distBefore - distNow) * 0.01f);

            // Alignment reward — only when moving forward AND actually moving
            if (moveAction == 1 && rb.velocity.magnitude > 0.1f)
            {
                Vector3 toExit = exitPos - curLocalPos;
                toExit.y = 0f;

                if (toExit.sqrMagnitude > 0.001f)
                {
                    toExit.Normalize();
                    float alignment = Vector3.Dot(transform.forward, toExit);
                    AddReward(alignment * 0.002f);
                }
            }
        }

        lastPosition = curLocalPos;

        if (moveAction == 1)
            rb.AddForce(transform.forward * moveSpeed, ForceMode.VelocityChange);

        float maxSpeed = moveSpeed * 1.5f;
        if (rb.velocity.magnitude > maxSpeed)
            rb.velocity = rb.velocity.normalized * maxSpeed;

        if (turnAction == 1)
            transform.Rotate(0f, -turnSpeed * Time.fixedDeltaTime, 0f);
        else if (turnAction == 2)
            transform.Rotate(0f,  turnSpeed * Time.fixedDeltaTime, 0f);

        AddReward(-0.001f);

        // ── Stuck Detector ──────────────────────────────
        if (rb.velocity.magnitude < 0.5f && episodeActive)
        {
            stuckFrames++;
            if (stuckFrames > 100)
                AddReward(-0.01f);
        }
        else
        {
            stuckFrames = 0;
        }
        // ────────────────────────────────────────────────

        if (stepCount >= maxSteps)
            EndEpisodeSafely(false, -0.5f);
    }

    // ─────────────────────────────────────────
    // EXIT DETECTION
    // ─────────────────────────────────────────
    private void OnTriggerEnter(Collider other)
    {
        if (other.CompareTag("Exit"))
        {
            Vector3 exitPos = (transform.parent != null)
                ? transform.parent.InverseTransformPoint(exitTransform.position)
                : exitTransform.position;

            float optimalDist = Vector3.Distance(startPosition, exitPos);

            pathEfficiency = (pathLength > 0.01f)
                ? Mathf.Clamp01(optimalDist / pathLength)
                : 1.0f;

            successFlag = 1;

            EndEpisodeSafely(true, 1.0f);
        }
    }

    // ─────────────────────────────────────────
    // WALL COLLISIONS
    // ─────────────────────────────────────────
    private void OnCollisionEnter(Collision collision)
    {
        if (collision.collider.CompareTag("Wall"))
        {
            collisionCount++;
            AddReward(-0.1f);
        }
    }

    private void OnCollisionStay(Collision collision)
    {
        if (collision.collider.CompareTag("Wall"))
            AddReward(-0.005f);
    }

    // ─────────────────────────────────────────
    // FIXED UPDATE
    // ─────────────────────────────────────────
    private void FixedUpdate()
    {
        if (!episodeActive)
        {
            framesSinceEpisodeBegin++;

            if (framesSinceEpisodeBegin >= PHYSICS_SETTLE_FRAMES)
            {
                rb.isKinematic = false;
                episodeActive = true;
                physicsSettled = true;
            }

            return;
        }

        Vector3 referencePos = Vector3.zero;

        if (roomCentre != null)
        {
            referencePos = (transform.parent != null)
                ? transform.parent.InverseTransformPoint(roomCentre.position)
                : roomCentre.position;
        }

        Vector3 localPos = transform.localPosition;
        Vector3 offsetFromCentre = localPos - referencePos;

        float boundary = (roomSize / 2f) + boundaryMargin;

        if (Mathf.Abs(offsetFromCentre.x) > boundary ||
            Mathf.Abs(offsetFromCentre.z) > boundary)
        {
            Debug.LogWarning($"[{gameObject.name}] Escaped room at step {stepCount}!");
            EndEpisodeSafely(false, -1.0f);
        }
    }

    // ─────────────────────────────────────────
    // SAFE EPISODE END
    // ─────────────────────────────────────────
    private void EndEpisodeSafely(bool success, float reward)
    {
        if (episodeEnding) return;

        episodeEnding = true;
        episodeActive = false;
        physicsSettled = false;

        rb.isKinematic = true;
        rb.velocity = Vector3.zero;
        rb.angularVelocity = Vector3.zero;

        if (!success)
        {
            successFlag = 0;
            pathEfficiency = 0f;
        }

        AddReward(reward);
        LogMetrics();
       
        // -------------------------------------
        EndEpisode();
    }

    // ─────────────────────────────────────────
    // METRICS
    // ─────────────────────────────────────────
    private void LogMetrics()
    {
        Academy.Instance.StatsRecorder.Add("Evac/Steps", stepCount);
        Academy.Instance.StatsRecorder.Add("Evac/PathEfficiency", pathEfficiency);
        Academy.Instance.StatsRecorder.Add("Evac/Collisions", collisionCount);
        Academy.Instance.StatsRecorder.Add("Evac/Success", successFlag);
    }

    // ─────────────────────────────────────────
    // HEURISTIC (WASD)
    // ─────────────────────────────────────────
    public override void Heuristic(in ActionBuffers actionsOut)
    {
        var d = actionsOut.DiscreteActions;

        d[0] = Input.GetKey(KeyCode.W) ? 1 : 0;

        if (Input.GetKey(KeyCode.A))
            d[1] = 1;
        else if (Input.GetKey(KeyCode.D))
            d[1] = 2;
        else
            d[1] = 0;
    }

    // ─────────────────────────────────────────
    // DEBUG GIZMOS
    // ─────────────────────────────────────────
    private void OnDrawGizmos()
    {
        if (exitTransform == null || !Application.isPlaying)
            return;

        Gizmos.color = Color.green;
        Gizmos.DrawLine(transform.position, exitTransform.position);
    }
}






















// using UnityEngine;
// using Unity.MLAgents;
// using Unity.MLAgents.Actuators;
// using Unity.MLAgents.Sensors;

// public class EvacAgent : Agent
// {
//     [Header("Movement")]
//     public float moveSpeed = 8f;
//     public float turnSpeed = 180f;

//     [Header("Environment")]
//     public float roomSize = 10f;
//     public int maxSteps = 1000;

//     [Header("References")]
//     public Transform exitTransform;
//     public Transform roomCentre;

//     // ADDED: RoomManager reference for dynamic room scaling
//     [Header("Room Manager")]
//     public RoomManager roomManager;

//     [Header("Heuristic Debug")]
//     public bool heuristicDebugMode = false;
//     public float heuristicSpawnDistance = 3f;

//     [Header("Boundary Safety")]
//     public float boundaryMargin = 2f;

//     // Episode metrics
//     private Vector3 startPosition;
//     private Vector3 lastPosition;
//     private float pathLength;
//     private int stepCount;
//     private int collisionCount;
//     private int successFlag;
//     private float pathEfficiency;

//     // Episode state
//     private bool episodeActive           = false;
//     private bool episodeEnding           = false;
//     private bool physicsSettled          = false;
//     private int  framesSinceEpisodeBegin = 0;
//     private const int PHYSICS_SETTLE_FRAMES = 5;

//     private Rigidbody rb;

//     // ─────────────────────────────────────────
//     // INITIALIZE
//     // ─────────────────────────────────────────
//     public override void Initialize()
//     {
//         rb = GetComponent<Rigidbody>();

//         rb.mass        = 70f;
//         rb.drag        = 4f;
//         rb.angularDrag = 5f;
//         rb.constraints = RigidbodyConstraints.FreezeRotationX |
//                          RigidbodyConstraints.FreezeRotationZ;

//         if (exitTransform == null)
//             Debug.LogError($"[{gameObject.name}] Exit Transform NOT assigned!");
//     }

//     // ─────────────────────────────────────────
//     // EPISODE BEGIN
//     // ─────────────────────────────────────────
//     public override void OnEpisodeBegin()
//     {
//         episodeActive            = false;
//         episodeEnding            = false;
//         physicsSettled           = false;
//         framesSinceEpisodeBegin  = 0;

//         rb.isKinematic     = true;
//         rb.velocity        = Vector3.zero;
//         rb.angularVelocity = Vector3.zero;

//         // Read room size from curriculum parameter
//         roomSize = Academy.Instance.EnvironmentParameters
//                           .GetWithDefault("room_size", roomSize);

//         // ADDED: Tell RoomManager to resize walls/floor to match new roomSize
//         if (roomManager != null)
//             roomManager.UpdateRoom(roomSize);

//         if (heuristicDebugMode && exitTransform != null)
//             SpawnInFrontOfExit();
//         else
//             SpawnRandom();

//         startPosition = transform.localPosition;
//         lastPosition  = transform.localPosition;

//         pathLength     = 0f;
//         stepCount      = 0;
//         collisionCount = 0;
//         successFlag    = 0;
//         pathEfficiency = 0f;
//     }

//     // ─────────────────────────────────────────
//     // SPAWN HELPERS
//     // ─────────────────────────────────────────
//     private void SpawnRandom()
//     {
//         float spawnRange = (roomSize / 2f) - 1.5f;
//         transform.localPosition = new Vector3(
//             Random.Range(-spawnRange, spawnRange),
//             0.9f,
//             Random.Range(-spawnRange, spawnRange)
//         );
//         transform.localRotation = Quaternion.Euler(0f, Random.Range(0f, 360f), 0f);
//     }

//     private void SpawnInFrontOfExit()
//     {
//         Vector3 exitPos = (transform.parent != null)
//             ? transform.parent.InverseTransformPoint(exitTransform.position)
//             : exitTransform.position;

//         Vector3 exitForward = exitTransform.forward;
//         if (transform.parent != null)
//             exitForward = transform.parent.InverseTransformDirection(exitForward);

//         exitForward.y = 0f;
//         exitForward   = exitForward.normalized;

//         Vector3 spawnPos = exitPos - exitForward * heuristicSpawnDistance;
//         spawnPos.y = 0.9f;

//         transform.localPosition = spawnPos;

//         Vector3 lookDir = exitPos - spawnPos;
//         lookDir.y = 0f;
//         if (lookDir != Vector3.zero)
//             transform.localRotation = Quaternion.LookRotation(lookDir);
//     }

//     // ─────────────────────────────────────────
//     // OBSERVATIONS
//     // ─────────────────────────────────────────
//     public override void CollectObservations(VectorSensor sensor)
//     {
//         // Early return if physics not settled — prevents noisy observations
//         if (!physicsSettled)
//         {
//             sensor.AddObservation(new float[5]);
//             return;
//         }

//         if (exitTransform == null)
//         {
//             sensor.AddObservation(new float[5]);
//             return;
//         }

//         Vector3 exitPos;
//         Vector3 agentPos;

//         if (transform.parent != null)
//         {
//             exitPos  = transform.parent.InverseTransformPoint(exitTransform.position);
//             agentPos = transform.localPosition;
//         }
//         else
//         {
//             exitPos  = exitTransform.position;
//             agentPos = transform.position;
//         }

//         Vector3 dirToExit = (exitPos - agentPos);
//         dirToExit.y = 0f;
//         dirToExit   = dirToExit.normalized;
//         sensor.AddObservation(new Vector2(dirToExit.x, dirToExit.z));

//         float dist        = Vector3.Distance(agentPos, exitPos);
//         float maxDiagonal = roomSize * 1.414f;
//         sensor.AddObservation(dist / maxDiagonal);

//         Vector3 fwd = transform.forward;
//         sensor.AddObservation(new Vector2(fwd.x, fwd.z));
//     }

//     // ─────────────────────────────────────────
//     // ACTIONS
//     // ─────────────────────────────────────────
//     public override void OnActionReceived(ActionBuffers actions)
//     {
//         if (!physicsSettled) return;

//         stepCount++;

//         int moveAction = actions.DiscreteActions[0];
//         int turnAction = actions.DiscreteActions[1];

//         Vector3 curLocalPos = transform.localPosition;
//         pathLength += Vector3.Distance(lastPosition, curLocalPos);

//         if (exitTransform != null)
//         {
//             Vector3 exitPos = (transform.parent != null)
//                 ? transform.parent.InverseTransformPoint(exitTransform.position)
//                 : exitTransform.position;

//             // Progress shaping reward
//             float distNow    = Vector3.Distance(curLocalPos, exitPos);
//             float distBefore = Vector3.Distance(lastPosition, exitPos);
//             AddReward((distBefore - distNow) * 0.01f);

//             // Alignment reward — only when moving forward
//             // Encourages agent to face exit while moving, not spin in place
//             if (moveAction == 1)
//             {
//                 Vector3 toExit = (exitPos - curLocalPos);
//                 toExit.y = 0f;
//                 if (toExit.sqrMagnitude > 0.001f)
//                 {
//                     toExit.Normalize();
//                     float alignment = Vector3.Dot(transform.forward, toExit);
//                     AddReward(alignment * 0.002f);
//                 }
//             }
//         }

//         lastPosition = curLocalPos;

//         if (moveAction == 1)
//             rb.AddForce(transform.forward * moveSpeed, ForceMode.VelocityChange);

//         float maxSpeed = moveSpeed * 1.5f;
//         if (rb.velocity.magnitude > maxSpeed)
//             rb.velocity = rb.velocity.normalized * maxSpeed;

//         if (turnAction == 1)
//             transform.Rotate(0f, -turnSpeed * Time.fixedDeltaTime, 0f);
//         else if (turnAction == 2)
//             transform.Rotate(0f,  turnSpeed * Time.fixedDeltaTime, 0f);

//         AddReward(-0.001f);

//         if (stepCount >= maxSteps)
//             EndEpisodeSafely(false, -0.5f);
//     }

//     // ─────────────────────────────────────────
//     // EXIT DETECTION
//     // ─────────────────────────────────────────
//     private void OnTriggerEnter(Collider other)
//     {
//         if (other.CompareTag("Exit"))
//         {
//             Vector3 exitPos = (transform.parent != null)
//                 ? transform.parent.InverseTransformPoint(exitTransform.position)
//                 : exitTransform.position;

//             float optimalDist = Vector3.Distance(startPosition, exitPos);

//             pathEfficiency = (pathLength > 0.01f)
//                 ? Mathf.Clamp01(optimalDist / pathLength)
//                 : 1.0f;

//             successFlag = 1;
//             EndEpisodeSafely(true, 1.0f);
//         }
//     }

//     // ─────────────────────────────────────────
//     // WALL COLLISION — ENTER
//     // ─────────────────────────────────────────
//     private void OnCollisionEnter(Collision collision)
//     {
//         if (collision.collider.CompareTag("Wall"))
//         {
//             collisionCount++;
//             AddReward(-0.1f);
//         }
//     }

//     // ─────────────────────────────────────────
//     // WALL COLLISION — STAY
//     // ─────────────────────────────────────────
//     private void OnCollisionStay(Collision collision)
//     {
//         if (collision.collider.CompareTag("Wall"))
//         {
//             AddReward(-0.005f);
//         }
//     }

//     // ─────────────────────────────────────────
//     // FIXED UPDATE — physics settle + boundary check
//     // ─────────────────────────────────────────
//     private void FixedUpdate()
//     {
//         if (!episodeActive)
//         {
//             framesSinceEpisodeBegin++;
//             if (framesSinceEpisodeBegin >= PHYSICS_SETTLE_FRAMES)
//             {
//                 rb.isKinematic = false;
//                 episodeActive  = true;
//                 physicsSettled = true;
//             }
//             return;
//         }

//         Vector3 referencePos = Vector3.zero;
//         if (roomCentre != null)
//         {
//             referencePos = (transform.parent != null)
//                 ? transform.parent.InverseTransformPoint(roomCentre.position)
//                 : roomCentre.position;
//         }

//         Vector3 localPos         = transform.localPosition;
//         Vector3 offsetFromCentre = localPos - referencePos;
//         float   boundary         = (roomSize / 2f) + boundaryMargin;

//         if (Mathf.Abs(offsetFromCentre.x) > boundary ||
//             Mathf.Abs(offsetFromCentre.z) > boundary)
//         {
//             Debug.LogWarning($"[{gameObject.name}] Escaped room at step {stepCount}!");
//             EndEpisodeSafely(false, -1.0f);
//         }
//     }

//     // ─────────────────────────────────────────
//     // SAFE EPISODE END
//     // ─────────────────────────────────────────
//     private void EndEpisodeSafely(bool success, float reward)
//     {
//         if (episodeEnding) return;
//         episodeEnding  = true;
//         episodeActive  = false;
//         physicsSettled = false;

//         rb.isKinematic     = true;
//         rb.velocity        = Vector3.zero;
//         rb.angularVelocity = Vector3.zero;

//         if (!success)
//         {
//             successFlag    = 0;
//             pathEfficiency = 0f;
//         }

//         AddReward(reward);
//         LogMetrics();
//         EndEpisode();
//     }

//     // ─────────────────────────────────────────
//     // METRICS LOGGING
//     // ─────────────────────────────────────────
//     private void LogMetrics()
//     {
//         Academy.Instance.StatsRecorder.Add("Evac/Steps",          stepCount);
//         Academy.Instance.StatsRecorder.Add("Evac/PathEfficiency", pathEfficiency);
//         Academy.Instance.StatsRecorder.Add("Evac/Collisions",     collisionCount);
//         Academy.Instance.StatsRecorder.Add("Evac/Success",        successFlag);
//     }

//     // ─────────────────────────────────────────
//     // HEURISTIC (Manual WASD Testing)
//     // ─────────────────────────────────────────
//     public override void Heuristic(in ActionBuffers actionsOut)
//     {
//         var d = actionsOut.DiscreteActions;

//         d[0] = Input.GetKey(KeyCode.W) ? 1 : 0;

//         if      (Input.GetKey(KeyCode.A)) d[1] = 1;
//         else if (Input.GetKey(KeyCode.D)) d[1] = 2;
//         else                              d[1] = 0;
//     }

//     // ─────────────────────────────────────────
//     // DEBUG GIZMOS
//     // ─────────────────────────────────────────
//     private void OnDrawGizmos()
//     {
//         if (exitTransform == null || !Application.isPlaying) return;

//         Gizmos.color = Color.green;
//         Gizmos.DrawLine(transform.position, exitTransform.position);
//     }
// }







































// using UnityEngine;
// using Unity.MLAgents;
// using Unity.MLAgents.Actuators;
// using Unity.MLAgents.Sensors;

// public class EvacAgent : Agent
// {
//     [Header("Movement")]
//     public float moveSpeed = 8f;
//     public float turnSpeed = 180f;

//     [Header("Environment")]
//     public float roomSize = 10f;
//     public int maxSteps = 1000;

//     [Header("References")]
//     public Transform exitTransform;
//     public Transform roomCentre;

//     [Header("Heuristic Debug")]
//     public bool heuristicDebugMode = false;
//     public float heuristicSpawnDistance = 3f;

//     [Header("Boundary Safety")]
//     public float boundaryMargin = 2f;

//     // Episode metrics
//     private Vector3 startPosition;
//     private Vector3 lastPosition;
//     private float pathLength;
//     private int stepCount;
//     private int collisionCount;
//     private int successFlag;
//     private float pathEfficiency;

//     // Episode state
//     private bool episodeActive           = false;
//     private bool episodeEnding           = false;
//     private bool physicsSettled          = false;
//     private int  framesSinceEpisodeBegin = 0;
//     private const int PHYSICS_SETTLE_FRAMES = 5;

//     private Rigidbody rb;

//     // ─────────────────────────────────────────
//     // INITIALIZE
//     // ─────────────────────────────────────────
//     public override void Initialize()
//     {
//         rb = GetComponent<Rigidbody>();

//         rb.mass        = 70f;
//         rb.drag        = 4f;
//         rb.angularDrag = 5f;
//         rb.constraints = RigidbodyConstraints.FreezeRotationX |
//                          RigidbodyConstraints.FreezeRotationZ;

//         if (exitTransform == null)
//             Debug.LogError($"[{gameObject.name}] Exit Transform NOT assigned!");
//     }
//     // void Start()
//     // {
//     //     Time.timeScale = 0.5f;
//     //     Time.fixedDeltaTime = 0.02f * Time.timeScale;
//     // }
//     // ─────────────────────────────────────────
//     // EPISODE BEGIN
//     // ─────────────────────────────────────────
//     public override void OnEpisodeBegin()
//     {
//         episodeActive            = false;
//         episodeEnding            = false;
//         physicsSettled           = false;
//         framesSinceEpisodeBegin  = 0;

//         rb.isKinematic     = true;
//         rb.velocity        = Vector3.zero;
//         rb.angularVelocity = Vector3.zero;

//         roomSize = Academy.Instance.EnvironmentParameters.GetWithDefault("room_size", roomSize);
//         if (heuristicDebugMode && exitTransform != null)
//             SpawnInFrontOfExit();
//         else
//             SpawnRandom();

//         startPosition = transform.localPosition;
//         lastPosition  = transform.localPosition;

//         pathLength     = 0f;
//         stepCount      = 0;
//         collisionCount = 0;
//         successFlag    = 0;
//         pathEfficiency = 0f;
//     }

//     // ─────────────────────────────────────────
//     // SPAWN HELPERS
//     // ─────────────────────────────────────────
//     private void SpawnRandom()
//     {
//         float spawnRange = (roomSize / 2f) - 1.5f;
//         transform.localPosition = new Vector3(
//             Random.Range(-spawnRange, spawnRange),
//             0.9f,
//             Random.Range(-spawnRange, spawnRange)
//         );
//         transform.localRotation = Quaternion.Euler(0f, Random.Range(0f, 360f), 0f);
//     }

//     private void SpawnInFrontOfExit()
//     {
//         Vector3 exitPos = (transform.parent != null)
//             ? transform.parent.InverseTransformPoint(exitTransform.position)
//             : exitTransform.position;

//         Vector3 exitForward = exitTransform.forward;
//         if (transform.parent != null)
//             exitForward = transform.parent.InverseTransformDirection(exitForward);

//         exitForward.y = 0f;
//         exitForward   = exitForward.normalized;

//         Vector3 spawnPos = exitPos - exitForward * heuristicSpawnDistance;
//         spawnPos.y = 0.9f;

//         transform.localPosition = spawnPos;

//         Vector3 lookDir = exitPos - spawnPos;
//         lookDir.y = 0f;
//         if (lookDir != Vector3.zero)
//             transform.localRotation = Quaternion.LookRotation(lookDir);
//     }

//     // ─────────────────────────────────────────
//     // OBSERVATIONS
//     // ─────────────────────────────────────────
//     public override void CollectObservations(VectorSensor sensor)
//     {
//         // Early return if physics not settled — prevents noisy observations
//         if (!physicsSettled)
//         {
//             sensor.AddObservation(new float[5]);
//             return;
//         }

//         if (exitTransform == null)
//         {
//             sensor.AddObservation(new float[5]);
//             return;
//         }

//         Vector3 exitPos;
//         Vector3 agentPos;

//         if (transform.parent != null)
//         {
//             exitPos  = transform.parent.InverseTransformPoint(exitTransform.position);
//             agentPos = transform.localPosition;
//         }
//         else
//         {
//             exitPos  = exitTransform.position;
//             agentPos = transform.position;
//         }

//         Vector3 dirToExit = (exitPos - agentPos);
//         dirToExit.y = 0f;
//         dirToExit   = dirToExit.normalized;
//         sensor.AddObservation(new Vector2(dirToExit.x, dirToExit.z));

//         float dist        = Vector3.Distance(agentPos, exitPos);
//         float maxDiagonal = roomSize * 1.414f;
//         sensor.AddObservation(dist / maxDiagonal);

//         Vector3 fwd = transform.forward;
//         sensor.AddObservation(new Vector2(fwd.x, fwd.z));
//     }

//     // ─────────────────────────────────────────
//     // ACTIONS
//     // ─────────────────────────────────────────
//     public override void OnActionReceived(ActionBuffers actions)
//     {
//         if (!physicsSettled) return;

//         stepCount++;

//         int moveAction = actions.DiscreteActions[0];
//         int turnAction = actions.DiscreteActions[1];

//         Vector3 curLocalPos = transform.localPosition;
//         pathLength += Vector3.Distance(lastPosition, curLocalPos);

//         if (exitTransform != null)
//         {
//             Vector3 exitPos = (transform.parent != null)
//                 ? transform.parent.InverseTransformPoint(exitTransform.position)
//                 : exitTransform.position;

//             // Progress shaping reward
//             float distNow    = Vector3.Distance(curLocalPos, exitPos);
//             float distBefore = Vector3.Distance(lastPosition, exitPos);
//             AddReward((distBefore - distNow) * 0.01f);

//             // Alignment reward — only when moving forward
//             // Encourages agent to face exit while moving, not spin in place
//             if (moveAction == 1)
//             {
//                 Vector3 toExit = (exitPos - curLocalPos);
//                 toExit.y = 0f;
//                 if (toExit.sqrMagnitude > 0.001f)
//                 {
//                     toExit.Normalize();
//                     float alignment = Vector3.Dot(transform.forward, toExit);
//                     AddReward(alignment * 0.002f);
//                 }
//             }
//         }

//         lastPosition = curLocalPos;

//         if (moveAction == 1)
//             rb.AddForce(transform.forward * moveSpeed, ForceMode.VelocityChange);

//         float maxSpeed = moveSpeed * 1.5f;
//         if (rb.velocity.magnitude > maxSpeed)
//             rb.velocity = rb.velocity.normalized * maxSpeed;

//         if (turnAction == 1)
//             transform.Rotate(0f, -turnSpeed * Time.fixedDeltaTime, 0f);
//         else if (turnAction == 2)
//             transform.Rotate(0f,  turnSpeed * Time.fixedDeltaTime, 0f);

//         AddReward(-0.001f);

//         if (stepCount >= maxSteps)
//             EndEpisodeSafely(false, -0.5f);
//     }

//     // ─────────────────────────────────────────
//     // EXIT DETECTION
//     // ─────────────────────────────────────────
//     private void OnTriggerEnter(Collider other)
//     {
//         if (other.CompareTag("Exit"))
//         {
//             Vector3 exitPos = (transform.parent != null)
//                 ? transform.parent.InverseTransformPoint(exitTransform.position)
//                 : exitTransform.position;

//             float optimalDist = Vector3.Distance(startPosition, exitPos);

//             pathEfficiency = (pathLength > 0.01f)
//                 ? Mathf.Clamp01(optimalDist / pathLength)
//                 : 1.0f;

//             successFlag = 1;
//             EndEpisodeSafely(true, 1.0f);
//         }
//     }

//     // ─────────────────────────────────────────
//     // WALL COLLISION — ENTER
//     // ─────────────────────────────────────────
//     private void OnCollisionEnter(Collision collision)
//     {
//         if (collision.collider.CompareTag("Wall"))
//         {
//             collisionCount++;
//             AddReward(-0.1f);
//         }
//     }

//     // ─────────────────────────────────────────
//     // WALL COLLISION — STAY
//     // ─────────────────────────────────────────
//     private void OnCollisionStay(Collision collision)
//     {
//         if (collision.collider.CompareTag("Wall"))
//         {
//             AddReward(-0.005f);
//         }
//     }

//     // ─────────────────────────────────────────
//     // FIXED UPDATE — physics settle + boundary check
//     // ─────────────────────────────────────────
//     private void FixedUpdate()
//     {
//         if (!episodeActive)
//         {
//             framesSinceEpisodeBegin++;
//             if (framesSinceEpisodeBegin >= PHYSICS_SETTLE_FRAMES)
//             {
//                 rb.isKinematic = false;
//                 episodeActive  = true;
//                 physicsSettled = true;
//             }
//             return;
//         }

//         Vector3 referencePos = Vector3.zero;
//         if (roomCentre != null)
//         {
//             referencePos = (transform.parent != null)
//                 ? transform.parent.InverseTransformPoint(roomCentre.position)
//                 : roomCentre.position;
//         }

//         Vector3 localPos         = transform.localPosition;
//         Vector3 offsetFromCentre = localPos - referencePos;
//         float   boundary         = (roomSize / 2f) + boundaryMargin;

//         if (Mathf.Abs(offsetFromCentre.x) > boundary ||
//             Mathf.Abs(offsetFromCentre.z) > boundary)
//         {
//             Debug.LogWarning($"[{gameObject.name}] Escaped room at step {stepCount}!");
//             EndEpisodeSafely(false, -1.0f);
//         }
//     }

//     // ─────────────────────────────────────────
//     // SAFE EPISODE END
//     // ─────────────────────────────────────────
//     private void EndEpisodeSafely(bool success, float reward)
//     {
//         if (episodeEnding) return;
//         episodeEnding  = true;
//         episodeActive  = false;
//         physicsSettled = false;

//         rb.isKinematic     = true;
//         rb.velocity        = Vector3.zero;
//         rb.angularVelocity = Vector3.zero;

//         if (!success)
//         {
//             successFlag    = 0;
//             pathEfficiency = 0f;
//         }

//         AddReward(reward);
//         LogMetrics();
//         EndEpisode();
//     }

//     // ─────────────────────────────────────────
//     // METRICS LOGGING
//     // ─────────────────────────────────────────
//     private void LogMetrics()
//     {
//         Academy.Instance.StatsRecorder.Add("Evac/Steps",          stepCount);
//         Academy.Instance.StatsRecorder.Add("Evac/PathEfficiency", pathEfficiency);
//         Academy.Instance.StatsRecorder.Add("Evac/Collisions",     collisionCount);
//         Academy.Instance.StatsRecorder.Add("Evac/Success",        successFlag);
//     }

//     // ─────────────────────────────────────────
//     // HEURISTIC (Manual WASD Testing)
//     // ─────────────────────────────────────────
//     public override void Heuristic(in ActionBuffers actionsOut)
//     {
//         var d = actionsOut.DiscreteActions;

//         d[0] = Input.GetKey(KeyCode.W) ? 1 : 0;

//         if      (Input.GetKey(KeyCode.A)) d[1] = 1;
//         else if (Input.GetKey(KeyCode.D)) d[1] = 2;
//         else                              d[1] = 0;
//     }

//     // ─────────────────────────────────────────
//     // DEBUG GIZMOS
//     // ─────────────────────────────────────────
//     private void OnDrawGizmos()
//     {
//         if (exitTransform == null || !Application.isPlaying) return;

//         Gizmos.color = Color.green;
//         Gizmos.DrawLine(transform.position, exitTransform.position);
//     }
// }





















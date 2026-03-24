# Intelligent Building Evacuation using Curriculum Reinforcement Learning

A Unity ML-Agents simulation that trains an intelligent evacuation agent using Proximal Policy Optimization (PPO) and compares three curriculum learning strategies for building evacuation scenarios.

---

## Project Overview

This project simulates a single agent navigating from a random spawn position to an exit in a 3D building environment. Three training strategies are compared:

| Strategy | Description |
|---|---|
| **Baseline** | Direct training on 20×20 room with 12 obstacles — no curriculum |
| **Structure A** | Size-first curriculum: room scales from 10×10 to 20×20 before obstacles introduced |
| **Structure B** | Obstacle-first curriculum: obstacles introduced early in small room, then scaled up |

---

## Results Summary

| Metric | Baseline | Structure B |
|---|---|---|
| Success Rate | 99.8% | 99.9% |
| Path Efficiency | 0.804 | 0.752 |
| Convergence to 0.8 reward | 125k steps | 40k steps |
| Stability (last 50k steps above 0.9) | 36.4% | 54.5% |

**Key Finding:** Structure B curriculum learning converged 3× faster than baseline and demonstrated superior training stability.

---

## Environment

- **Engine:** Unity 2021.3.45f2
- **RL Framework:** Unity ML-Agents 0.29.0
- **Algorithm:** Proximal Policy Optimization (PPO)
- **Python:** 3.9

---

## Agent Design

**Observations (5 continuous):**
- Direction to exit (2D normalized vector)
- Distance to exit (normalized by room diagonal)
- Agent forward direction (2D vector)
- Ray Perception Sensor 3D (5 rays, 90°, detects Wall and Exit tags)

**Actions (discrete):**
- Move forward / Stay
- Turn left / Turn right / No turn

**Reward Structure:**
- `+1.0` success reward on reaching exit
- `-0.001` step penalty per step
- `+0.01 × (distBefore - distNow)` progress reward
- `+0.002 × alignment` alignment reward (only when moving)
- `-0.1` wall collision penalty
- `-0.005` per step touching wall
- `-0.01` stuck penalty (when velocity < 0.5 for > 100 frames)

---

## Curriculum Stages (Structure B)

| Stage | Room Size | Obstacles | Threshold |
|---|---|---|---|
| Stage 0 | 10×10 | 0 | 0.85 |
| Stage 1 | 10×10 | 3 | 0.80 |
| Stage 2 | 15×15 | 7 | 0.78 |
| Stage 3 | 20×20 | 12 | — |

---

## Project Structure

```
My project/
├── Assets/
│   ├── Scripts/
│   │   ├── EvacAgent.cs         # Main agent script
│   │   ├── ObstacleSpawner.cs   # Dynamic obstacle spawning
│   │   └── RoomManager.cs       # Dynamic room scaling
│   ├── Prefabs/
│   │   ├── Pillar.prefab
│   │   └── Partition.prefab
│   └── Scenes/
│       └── TrainingScene_stage2.unity
├── config/
│   ├── baseline.yaml
│   ├── structure_a.yaml
│   └── structure_b.yaml
└── results/
    ├── baseline_v2/EvacAgent.onnx
    └── strb_v3/EvacAgent.onnx
```

---

## Setup & Installation

**1. Install Python dependencies:**
```bash
pip install mlagents==0.29.0
pip install torch==1.8.0
```

**2. Open project in Unity 2021.3.45f2**

**3. Open scene:**
```
Assets/Scenes/TrainingScene_stage2.unity
```

---

## Training

Run each strategy separately. Press Play in Unity after each command:

```bash
# Baseline — no curriculum
mlagents-learn config/baseline.yaml --run-id=baseline_v1

# Structure A — size first curriculum
mlagents-learn config/structure_a.yaml --run-id=structure_a_v1

# Structure B — obstacle first curriculum
mlagents-learn config/structure_b.yaml --run-id=structure_b_v1
```

**Resume a stopped run:**
```bash
mlagents-learn config/structure_b.yaml --run-id=structure_b_v1 --resume
```

---

## TensorBoard Visualization

```bash
tensorboard --logdir results
```

Open `http://localhost:6006` in browser.

---

## Inference (Testing trained model)

1. Open Unity scene
2. Click Agent in Hierarchy
3. In Behaviour Parameters → Model → drag `.onnx` file from `results/` folder
4. Press Play

---

## Hardware Used

- Laptop with 8GB RAM
- CPU training (no GPU)
- Training time: ~1.5 hours per run

---

## References

- Schulman et al. (2017) — Proximal Policy Optimization
- Bengio et al. (2009) — Curriculum Learning
- Unity ML-Agents Toolkit documentation

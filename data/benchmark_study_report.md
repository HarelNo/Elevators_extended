# Modern Elevator Benchmark & Heterogeneous Fleet Study

- **Standards:** ISO 8100-32:2020, CIBSE Guide D:2020, EN 81-20 (7-segment S-curve jerk `1.0 m/s³`, motor start delay `0.5 s`, safe unlocking-zone door pre-opening `-0.5 s`, infrared light-curtain dwell `1.0 s`, 15% faster alighting)
- **Seed:** `42`

## 1. EN 81-20 Door Pre-Opening (ADO) Impact

| Mode | Avg Wait | Avg Travel | Avg Total | P95 Total | Stops |
|---|---:|---:|---:|---:|---:|
| **ADO Enabled (-0.5 s)** | 82.32s | 82.82s | **165.14s** | 284.83s | 358 |
| **ADO Disabled (0.0 s)** | 87.73s | 87.01s | 174.74s | 304.83s | 355 |

## 2. Algorithm Performance by Fleet & Traffic Scenario (Avg Total Time / P95)

### 3 Standard (3x13 pax @ 2.6 m/s)

| Traffic Scenario | Rolling-Horizon MPC | Predictive / Stochastic | Exact Branch-and-Bound | Deep RL (Q-Network) | Hybrid Adaptive |
|---|---:|---:|---:|---:|---:|
| **ISO 8100-32 Morning Up-Peak** | 145.91s *(P95 234.5s)* | 149.87s *(P95 253.1s)* | 158.30s *(P95 267.5s)* | 151.04s *(P95 254.0s)* | 150.34s *(P95 269.2s)* |
| **ISO 8100-32 Midday Lunch Peak** | 142.95s *(P95 271.1s)* | 159.76s *(P95 275.9s)* | 158.44s *(P95 297.2s)* | 154.37s *(P95 290.6s)* | 143.37s *(P95 268.3s)* |
| **ISO 8100-32 Evening Down-Peak** | 175.99s *(P95 355.7s)* | 156.86s *(P95 304.0s)* | 180.90s *(P95 364.8s)* | 164.30s *(P95 325.6s)* | 159.55s *(P95 312.0s)* |
| **Siikonen Full-Day Office Curve** | 159.50s *(P95 306.1s)* | 148.76s *(P95 264.1s)* | 176.17s *(P95 313.6s)* | 173.49s *(P95 343.5s)* | 165.14s *(P95 284.8s)* |
| **CIBSE Heavy Interfloor** | 167.83s *(P95 321.1s)* | 160.02s *(P95 312.5s)* | 176.87s *(P95 347.4s)* | 159.98s *(P95 322.8s)* | 161.84s *(P95 322.5s)* |
| **Clustered Transit / Meeting Bursts** | 178.27s *(P95 317.8s)* | 196.87s *(P95 337.8s)* | 176.84s *(P95 313.3s)* | 200.92s *(P95 369.8s)* | 183.16s *(P95 326.4s)* |

### 2 Small Quick + 1 Large (2x8 @ 3.5 m/s + 1x21 @ 2.0 m/s)

| Traffic Scenario | Rolling-Horizon MPC | Predictive / Stochastic | Exact Branch-and-Bound | Deep RL (Q-Network) | Hybrid Adaptive |
|---|---:|---:|---:|---:|---:|
| **ISO 8100-32 Morning Up-Peak** | 128.39s *(P95 219.1s)* | 154.35s *(P95 287.9s)* | 140.79s *(P95 272.0s)* | 144.15s *(P95 246.3s)* | 147.72s *(P95 270.5s)* |
| **ISO 8100-32 Midday Lunch Peak** | 157.11s *(P95 327.5s)* | 161.07s *(P95 322.7s)* | 175.93s *(P95 370.4s)* | 161.93s *(P95 352.3s)* | 172.18s *(P95 341.5s)* |
| **ISO 8100-32 Evening Down-Peak** | 174.82s *(P95 321.4s)* | 176.68s *(P95 365.7s)* | 187.80s *(P95 493.4s)* | 174.17s *(P95 372.5s)* | 161.80s *(P95 358.6s)* |
| **Siikonen Full-Day Office Curve** | 183.49s *(P95 366.1s)* | 186.46s *(P95 355.2s)* | 190.29s *(P95 376.2s)* | 182.27s *(P95 363.0s)* | 167.24s *(P95 319.2s)* |
| **CIBSE Heavy Interfloor** | 171.66s *(P95 380.1s)* | 183.12s *(P95 389.1s)* | 185.59s *(P95 389.8s)* | 184.83s *(P95 390.3s)* | 178.83s *(P95 369.3s)* |
| **Clustered Transit / Meeting Bursts** | 192.14s *(P95 382.6s)* | 183.79s *(P95 345.8s)* | 179.91s *(P95 348.9s)* | 187.13s *(P95 401.2s)* | 196.03s *(P95 402.2s)* |

### 2 Standard + 1 High-Zone Express (Floors 0, 10-18)

| Traffic Scenario | Rolling-Horizon MPC | Predictive / Stochastic | Exact Branch-and-Bound | Deep RL (Q-Network) | Hybrid Adaptive |
|---|---:|---:|---:|---:|---:|
| **ISO 8100-32 Morning Up-Peak** | 133.22s *(P95 245.4s)* | 136.91s *(P95 257.0s)* | 134.33s *(P95 229.8s)* | 134.12s *(P95 246.3s)* | 133.66s *(P95 250.2s)* |
| **ISO 8100-32 Midday Lunch Peak** | 136.71s *(P95 252.2s)* | 135.65s *(P95 247.6s)* | 148.31s *(P95 263.7s)* | 142.28s *(P95 267.6s)* | 138.47s *(P95 252.2s)* |
| **ISO 8100-32 Evening Down-Peak** | 150.62s *(P95 293.7s)* | 168.31s *(P95 372.7s)* | 172.51s *(P95 336.5s)* | 164.73s *(P95 369.5s)* | 163.89s *(P95 360.0s)* |
| **Siikonen Full-Day Office Curve** | 160.79s *(P95 315.5s)* | 156.05s *(P95 305.7s)* | 163.73s *(P95 335.7s)* | 179.35s *(P95 360.2s)* | 172.83s *(P95 338.7s)* |
| **CIBSE Heavy Interfloor** | 180.33s *(P95 353.0s)* | 164.44s *(P95 337.1s)* | 174.75s *(P95 340.6s)* | 178.61s *(P95 385.5s)* | 168.26s *(P95 342.9s)* |
| **Clustered Transit / Meeting Bursts** | 171.26s *(P95 357.4s)* | 172.83s *(P95 302.3s)* | 180.93s *(P95 333.7s)* | 188.40s *(P95 370.1s)* | 180.06s *(P95 368.9s)* |


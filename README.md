# UR10 parcel sorting with CoppeliaSim and MATLAB

A vision sensor detects parcels on a conveyor. A six-axis UR10 uses a vacuum cup to sort blue parcels onto the Intercity pallet and red parcels onto the Local pallet. We follow the first blue parcel from the robot's joint angles to its picking position, then show the transfer.

## 1. Denavit–Hartenberg (DH) parameters

The UR10 has six revolute joints. Each row describes one step from the previous coordinate frame to the next. This approximate standard DH model uses the zero position of the CoppeliaSim scene. The angle used in each matrix is the recorded joint angle plus its offset.

| Joint | Link length a (m) | Twist α (°) | Offset d (m) | Joint angle θ |
|---|---:|---:|---:|---|
| 1 | 0 | −90 | 0.109000 | q₁ + 90° |
| 2 | 0.612098 | 0 | 0 | q₂ − 90° |
| 3 | 0.572202 | 0 | 0 | q₃ |
| 4 | 0 | 90 | 0.163891 | q₄ + 90° |
| 5 | 0 | −90 | 0.115700 | q₅ |
| 6 | 0 | 0 | 0.084696 | q₆ − 90° |

For example, at zero joint angles the second and third joint axes are at heights 0.128000 m and 0.740098 m. Their vertical separation gives **a₂ ≈ 0.740098 − 0.128000 = 0.612098 m**. The first offset is **d₁ = 0.128 − 0.019 = 0.109 m** above the chosen base.

## 2. Forward kinematics

**Where is the suction sensor at 15.60 s?** Start with the recorded joint angles in degrees.

| J1 | J2 | J3 | J4 | J5 | J6 |
|---:|---:|---:|---:|---:|---:|
| 101.369 | 0.296 | −108.702 | 18.398 | 90.000 | −1.591 |

For joint 1, θ₁ = 101.369° + 90° = 191.369°. For each joint, MATLAB multiplies four standard transformations in order.

```text
Aᵢ = RotZ(θᵢ) × TransZ(dᵢ) × TransX(aᵢ) × RotX(αᵢ)

A₁ ≈ [ -0.9804   0   0.1971   0     ]
     [ -0.1971   0  -0.9804   0     ]
     [  0       -1   0        0.109 ]
     [  0        0   0        1     ]
```

The base is aligned with the world axes at (−1.100, −0.225, 0.019) m. The final fixed transform takes the robot connection to the suction sensor. Both offsets are included in [UR10Simple.m](UR10Simple.m).

```text
T = T_world_base × A₁ × A₂ × A₃ × A₄ × A₅ × A₆ × T_connection_sensor

    [  0.2243  -0.9745  -0.0001  -0.42494 ]
  ≈ [ -0.9745  -0.2243   0.0000  -0.25635 ]
    [  0.0000   0.0001  -1.0000   0.39887 ]
    [  0        0        0        1       ]
```

The upper-left 3 × 3 block gives orientation. The last column gives the predicted sensor position **(−424.94, −256.35, 398.87) mm**.

## 3. Inverse kinematics

**Which angles reach the measured sensor pose?** MATLAB uses the full recorded position and orientation below. Translation is in metres.

```text
Target ≈ [  0.224213  -0.974540  -0.000437  -0.425593 ]
         [ -0.974540  -0.224213   0.000070  -0.256545 ]
         [ -0.000166   0.000410  -1.000000   0.398063 ]
         [  0          0          0          1        ]
```

The solver starts at **[100, 0, −105, 20, 90, 0]°** and converts the angles to radians. Each iteration computes the pose error e and estimates how each joint affects it. These changes form the Jacobian J. The damped least-squares update is

```text
(JᵀJ + 0.00001 I) Δq = −Jᵀe
q_next = q + Δq
```

The error combines the three position differences and nine rotation matrix differences weighted by 0.2 m. The solver stops when the error norm falls below 10⁻⁸ or reports failure after 60 iterations. A different starting pose may give another valid solution.


| Joint angles in degrees | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---:|---:|---:|---:|---:|---:|
| Recorded | 101.369 | 0.296 | -108.702 | 18.398 | 90.000 | -1.591 |
| Inverse solution | 101.362 | 0.329 | -108.816 | 18.464 | 90.009 | -1.594 |

| Sensor axis | MATLAB (mm) | CoppeliaSim (mm) | Absolute difference (mm) |
|---|---:|---:|---:|
| X | -424.94 | -425.59 | 0.653 |
| Y | -256.35 | -256.55 | 0.191 |
| Z | 398.87 | 398.06 | 0.811 |

The **1.059 mm** 3D difference measures model agreement at this pose. It does not establish physical robot accuracy or repeatability. The video is a separate run with the same first parcel colour and timing. Small pose differences between runs are possible.

## 4. Watch the blue parcel transfer

![UR10 picks a blue parcel from the conveyor and places it on the Intercity pallet](Demo.gif)

[Open the full-resolution MP4](BlueParcel.mp4) for playback controls. The clip begins at 8.00 s of simulation time. The pick appears **7.60 s into the clip** and placement at **13.95 s**. The transfer takes **21.95 − 15.60 = 6.35 s**.


| CoppeliaSim at 15.60 s | MATLAB at 15.60 s |
|---|---|
| ![Blue parcel under the suction cup](BluePick.png) | ![DH frame origins and suction sensor](MATLAB-Pick.png) |

The graph connects DH frame origins. Its orange point marks the sensor. The blue lines represent the arm, regardless of parcel colour.

## 5. Transfer times

| Parcel | Destination | Pick (s) | Place (s) | Transfer (s) |
|---|---|---:|---:|---:|
| Blue 1 | Intercity | 15.60 | 21.95 | 6.35 |
| Blue 2 | Intercity | 29.35 | 35.25 | 5.90 |
| Red 3 | Local | 42.90 | 49.15 | 6.25 |

The mean transfer took **6.17 seconds**. Times use the lowest sampled suction pad positions at the conveyor and pallets. They exclude the return trip and waiting time. A throughput estimate would require full cycles over a longer run.

## Run the project

1. Open [ParcelSorting.ttt](ParcelSorting.ttt) in CoppeliaSim Edu 4.11 and press Play. This demo converts the camera buffer to a string for pixel reading and starts with blue, blue, red. The remaining order varies. The [original scene](Original-Parcel-Sorting.ttt) preserves the randomized sequence and may require the buffer conversion in this version.
2. Upload [UR10Simple.m](UR10Simple.m) to MATLAB Online and press Run. The script contains recorded inputs and runs independently of CoppeliaSim. It prints the DH table, forward and inverse calculations, comparison and timing results. It also saves Results.txt and UR10Pick.png in a new folder.



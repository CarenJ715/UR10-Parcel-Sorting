![Group 7 UR10 automated parcel sorting](Banner.svg)

# Group 7 · UR10 automated parcel sorting

**A six-axis arm lifts boxes from a moving conveyor and sorts them onto two pallets.** Blue goes to Intercity. Red goes to Local.

**Group members:** Caren Jong Wan Wen · Muhammad Shahrul Haqimi Bin Shaifuzi · Muhammad Haziq Aiman Bin Mohd Hazarudin

**Course:** KKMM4833 Manufacturing Automation

**Lecturers:** Dr. Hawa Binti Hishamuddin · Prof. Madya Ir. Dr. Rizauddin Bin Ramli

| Correct pallet zones | Batch time | Output rate | Mean carrying time |
|:---:|:---:|:---:|:---:|
| **18 / 18** | **252.15 s** | **4.28 parcels/min** | **5.28 s** |

[Watch the full run](#full-batch) · [Performance](#performance) · [Calculations](#calculations) · [Project files](#project-files)

## Six views of one transfer

Follow the first blue box. The arm approaches from above, grips the box, lifts it clear of the belt, turns toward Intercity and lowers it into the first slot. The six views share the same simulation timeline, from **12.5 to 23.5 seconds**.

![Six synchronized views of the UR10 picking and placing the first blue box](Views.gif)

*The front view replays recorded joint angles and the active parcel position. The gripper view uses a magnified side view during pickup. The last panel shows the vision sensor image.*

![Sensor height over the first transfer](Lift.svg)

The shaded interval shows when the box is attached. The first transfer takes **21.80 − 15.40 = 6.40 s**. The sensor rises again after release as the arm returns for the next box.

## Full batch

**Watch all 18 parcels at 10× speed.** The left view shows the station. The right view shows the two 3 × 3 pallet grids filling up. The time counter is in simulation seconds.

![Accelerated full sorting run from two angles](Batch.gif)

## How the station works

![Conveyor, vision sensor, vacuum cup, then blue parcels to Intercity and red parcels to Local](Flow.svg)

This is **material handling and palletizing after packing** on a conveyor-based production line. A vision sensor checks colour and position. The controller holds the detected parcel for pickup while the conveyor continues running. A vacuum cup carries each box to its assigned slot.

**Why the UR10?** The six rotary joints allow the articulated arm to reach both pallets from one base while keeping the cup facing down. The [original UR10](https://www.universal-robots.com/media/50895/ur10_en.pdf) has a nominal reach of 1,300 mm and a rated payload of 10 kg. The simulation uses 220 mm boxes of 0.5 kg each. A physical installation must also account for tooling and load distribution.

## Robot choice

The International Federation of Robotics groups industrial robots by mechanical structure [3]. This table compares the main types for this parcel station.

| Robot type | How it moves | Typical work | Fit for this station |
|---|---|---|---|
| **Articulated** | Three or more rotary joints | Welding, handling, palletizing | **Chosen.** Reaches the belt and both pallets from one base |
| SCARA | Two parallel rotary joints and a vertical slide | Small parts assembly | Fast, but its vertical travel is usually short for stacking |
| Cartesian | Three straight axes | Gantry loading, palletizing | Suitable, but needs a frame around the pallets |
| Delta | Parallel arms from an overhead base | Fast picking of light items | Fast, but has a shallow workspace |
| Cylindrical | Rotating base with straight axes | Machine loading | Less able to approach from different angles |

## Manufacturing process

The station sits at the end of a **discrete production line**, where separate items are counted, packed and shipped.

**Packing → Conveyor → Colour sorting and palletizing → Pallet transfer → Dispatch**

This project simulates the conveyor, sorting and palletizing stages. Packing, pallet transfer and dispatch are outside the simulation.

**Type of automation.** The station uses **programmable automation**. The same arm follows a stored sequence, and the program can be changed for new pallet positions or routes. It also handles blue and red boxes in mixed order without stopping to change tools.

**Type of task.** The robot handles finished parcels and does not join parts together. It is a material handling station that supports the assembly line.

## Performance

![Transfer duration and sensor model differences across 18 parcels](Performance.svg)

B means blue and R means red in the parcel IDs. Beneath each bar, **A** and **R** mark the sensor model differences at attachment and release.

| Question | Finding |
|---|---|
| How efficiently was the arm used? | The cup carried a parcel for **37.72%** of the run. Startup, approach, return and waiting account for the rest. Logging those stages separately would help identify delays. |
| How fast was production? | **18 × 60 / 252.15 = 4.28 parcels/min** including startup and the final return. Consecutive releases averaged **13.36 s** apart. Carrying time alone would overestimate throughput. |
| How closely did the model match? | Across 36 attachment and release poses, the largest distance between the DH prediction and the simulated sensor was **1.127 mm**. This measures model agreement, not physical repeatability. |
| Was routing correct? | **9 blue** boxes reached Intercity and **9 red** reached Local. At release, each centre was within 0.35 m of the intended pallet centre along both horizontal axes. |

**Benefits and limitations.** One programmable arm serves two routes and removes a repetitive handling step. Both routes depend on that arm. The controller knows the assigned colour, simulates attachment and sets the final slot position directly. The next test should use independent colour checks, variable box sizes and failed pickups. No manual baseline was measured.

## Advantages and disadvantages

| Advantages | Disadvantages |
|---|---|
| One arm serves two destinations | If the arm stops, both routes stop |
| Takes over repetitive lifting | High starting cost for the robot, gripper and safety equipment |
| Places every box in a planned slot | Limited by the arm's reach and payload |
| Routes and slots can be reprogrammed | Needs trained staff and regular maintenance |
| Records data for every cycle | Suction can fail on damaged, dusty or uneven boxes |

**Before real use:**

**Safety.** A risk assessment is needed even for a collaborative robot, because the gripper, boxes and pallet area add their own hazards. ISO 10218-2:2025 covers robot applications and cells [4].

**Gripper.** A vacuum loss check would detect a dropped or missed box.

**Lighting.** The vision sensor should be tested under the warehouse's own lighting.

**Pallet changeover.** The arm must stop or work elsewhere while a full pallet is removed.

## Calculations

The main example uses the original first blue pick at **15.60 s**, during the grip. Its sensor coordinates come from an earlier run of the same scene. The batch graphs above use the newer attachment log. The original MATLAB script estimates three transfers from height minima, so its 6.17 s average covers a different sample and timing method.

<details>
<summary><strong>1 · Denavit–Hartenberg parameters and link dimensions</strong></summary>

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

</details>

<details>
<summary><strong>2 · Forward kinematics, A₁ to A₆ and the suction sensor coordinates</strong></summary>

**Where is the suction sensor at 15.60 s?** Start with the recorded joint angles in degrees.

| J1 | J2 | J3 | J4 | J5 | J6 |
|---:|---:|---:|---:|---:|---:|
| 101.369 | 0.296 | −108.702 | 18.398 | 90.000 | −1.591 |

#### General DH transformation

Each matrix Aᵢ describes frame i relative to frame i − 1. Multiply the four transformations in this order.

```text
Aᵢ = RotZ(θᵢ) × TransZ(dᵢ) × TransX(aᵢ) × RotX(αᵢ)

     [ cos θᵢ  −sin θᵢ cos αᵢ   sin θᵢ sin αᵢ   aᵢ cos θᵢ ]
   = [ sin θᵢ   cos θᵢ cos αᵢ  −cos θᵢ sin αᵢ   aᵢ sin θᵢ ]
     [   0          sin αᵢ          cos αᵢ          dᵢ     ]
     [   0             0               0             1     ]
```

#### Worked example for joint 1

For joint 1, θ₁ = 101.369° + 90° = 191.369°. The DH table gives α₁ = −90°, a₁ = 0 m and d₁ = 0.109 m.

- cos θ₁ ≈ −0.9804 and sin θ₁ ≈ −0.1971
- cos α₁ = 0 and sin α₁ = −1

For example, the top-right entry of the rotation block is sin θ₁ sin α₁ ≈ (−0.1971)(−1) = 0.1971. The last column is [0, 0, 0.109, 1]ᵀ because a₁ is zero.

#### Joint matrices at 15.60 s

The headings show the angles after applying the DH offsets. Translations are in metres. MATLAB uses the full joint angles before rounding the displayed entries.

**Joint 1 · θ₁ = 191.369° · α₁ = -90°**

```text
A₁ ≈ [  -0.980376          0   0.197135          0 ]
     [  -0.197135          0  -0.980376          0 ]
     [          0  -1.000000          0   0.109000 ]
     [          0          0          0   1.000000 ]
```

<details>
<summary>Show the remaining five matrices, A₂ through A₆</summary>

**Joint 2 · θ₂ = -89.704° · α₂ = 0°**

```text
A₂ ≈ [   0.005163   0.999987          0   0.003160 ]
     [  -0.999987   0.005163          0  -0.612090 ]
     [          0          0   1.000000          0 ]
     [          0          0          0   1.000000 ]
```

**Joint 3 · θ₃ = -108.702° · α₃ = 0°**

```text
A₃ ≈ [  -0.320639   0.947202          0  -0.183470 ]
     [  -0.947202  -0.320639          0  -0.541991 ]
     [          0          0   1.000000          0 ]
     [          0          0          0   1.000000 ]
```

**Joint 4 · θ₄ = 108.398° · α₄ = 90°**

```text
A₄ ≈ [  -0.315622          0   0.948885          0 ]
     [   0.948885          0   0.315622          0 ]
     [          0   1.000000          0   0.163891 ]
     [          0          0          0   1.000000 ]
```

**Joint 5 · θ₅ = 90.000° · α₅ = -90°**

```text
A₅ ≈ [          0          0  -1.000000          0 ]
     [   1.000000          0          0          0 ]
     [          0  -1.000000          0   0.115700 ]
     [          0          0          0   1.000000 ]
```

**Joint 6 · θ₆ = -91.591° · α₆ = 0°**

```text
A₆ ≈ [  -0.027771   0.999614          0          0 ]
     [  -0.999614  -0.027771          0          0 ]
     [          0          0   1.000000   0.084696 ]
     [          0          0          0   1.000000 ]
```

</details>

#### Combined forward transformation

The base is aligned with the world axes at (−1.100, −0.225, 0.019) m. The final fixed transform takes the robot connection to the suction sensor. Both offsets are included in [UR10Simple.m](UR10Simple.m).

```text
T = T_world_base × A₁ × A₂ × A₃ × A₄ × A₅ × A₆ × T_connection_sensor

    [  0.2243  -0.9745  -0.0001  -0.42494 ]
  ≈ [ -0.9745  -0.2243   0.0000  -0.25635 ]
    [  0.0000   0.0001  -1.0000   0.39887 ]
    [  0        0        0        1       ]
```

The upper-left 3 × 3 block gives orientation. The last column gives the predicted sensor position **(−424.94, −256.35, 398.87) mm**.

| Sensor axis | MATLAB (mm) | CoppeliaSim (mm) | Absolute difference (mm) |
|---|---:|---:|---:|
| X | -424.94 | -425.59 | 0.653 |
| Y | -256.35 | -256.55 | 0.191 |
| Z | 398.87 | 398.06 | 0.811 |

The Euclidean distance between the predicted and measured positions is **1.059 mm** at this pose.

![First pick in the MATLAB kinematic model](MATLAB-Pick.png)

#### How MATLAB draws the graph

For each joint, MATLAB multiplies the transforms from the world frame up to that joint and extracts the first three entries of column 4. Each point is therefore in the same world coordinate system. The final fixed tool offset gives the orange sensor point.

```matlab
position = T(1:3,4);     % X, Y, Z in metres
rotation = T(1:3,1:3);   % orientation used by inverse kinematics
```

The graph connects DH frame origins. Its orange point marks the sensor. The blue lines represent the arm, regardless of parcel colour.

</details>

<details>
<summary><strong>3 · Inverse kinematics and recorded joint angles</strong></summary>

**Which angles reach the measured sensor pose?** MATLAB uses the full recorded position and orientation below. Translation is in metres.

```text
Target ≈ [  0.224213  -0.974540  -0.000437  -0.425593 ]
         [ -0.974540  -0.224213   0.000070  -0.256545 ]
         [ -0.000166   0.000410  -1.000000   0.398063 ]
         [  0          0          0          1        ]
```

MATLAB starts from a manually chosen pose near the recorded configuration. It adjusts the six angles until forward kinematics reproduces the measured target. Different configurations can reach the same pose.

| Joint angles in degrees | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---:|---:|---:|---:|---:|---:|
| Recorded | 101.369 | 0.296 | -108.702 | 18.398 | 90.000 | -1.591 |
| Inverse solution | 101.362 | 0.329 | -108.816 | 18.464 | 90.009 | -1.594 |

<details>
<summary>How MATLAB calculates the inverse solution with damped least squares</summary>

The solver starts at **[100, 0, −105, 20, 90, 0]°** and converts the angles to radians. Each iteration computes the pose error e and estimates how each joint affects it. These changes form the Jacobian J. The damped least-squares update is

```text
(JᵀJ + 0.00001 I) Δq = −Jᵀe
q_next = q + Δq
```

The error combines the three position differences and nine rotation matrix differences weighted by 0.2 m. The solver stops when the error norm falls below 10⁻⁸ or reports failure after 60 iterations. A different starting pose may give another valid solution.

</details>

</details>

## Conclusion

The simulation shows one UR10 sorting a mixed line of parcels onto two pallets. It placed **18 of 18** boxes in the correct zones in **252.15 s**, or **4.28 parcels/min**. The MATLAB model agreed with the simulated sensor to within **1.127 mm** at every recorded pick and release.

The cup carried a parcel for only 37.72% of the run, so the approach, return and waiting stages offer the most room for improvement. The results describe a simulation. A real station would still need tests of the gripper, sensor, safety system and cycle time.

## References

[1] Universal Robots, [UR10 technical specifications](https://www.universal-robots.com/media/50895/ur10_en.pdf).

[2] Universal Robots, [DH parameters for calculations of kinematics and dynamics](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/).

[3] International Federation of Robotics, [World Robotics 2016, Industrial Robots, Chapter 1](https://ifr.org/img/office/Industrial_Robots_2016_Chapter_1_2.pdf).

[4] ISO, [ISO 10218-2:2025, Robotics, Safety requirements, Part 2: Industrial robot applications and robot cells](https://www.iso.org/standard/73934.html).

[5] Coppelia Robotics, [CoppeliaSim](https://www.coppeliarobotics.com/).

## AI assistance

Claude, an AI assistant by Anthropic, drew the cover banner and the process flow picture. It also drafted the sections on robot choice, manufacturing process, advantages and disadvantages, conclusion and references.

## Project files

- **[CoppeliaSim demo](ParcelSorting.ttt)** — open in CoppeliaSim Edu 4.11 and press Play. The first three boxes are blue, blue and red. Later colours can vary. The demo adapts the image buffer for pixel reading. [Original scene](Original-Parcel-Sorting.ttt)
- **[Motion data](Motion.csv)** — simulation seconds, six joint angles in radians, sensor and box coordinates in metres, attachment state, completion count and vision signal. Box coordinates are placeholders when no parcel is assigned.
- **[MATLAB verification](UR10Simple.m)** — run the whole file in MATLAB Online to reproduce the worked example. [DH reference from Universal Robots](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/)

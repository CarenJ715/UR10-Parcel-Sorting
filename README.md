# Automated parcel sorting with a UR10 robotic arm

**Conveyor-based material handling · CoppeliaSim Edu · MATLAB**

[Watch the transfer](#8-simulation-demonstration) · [See the results](#9-results-and-discussion) · [Run the project](#run-the-project) · [Open MATLAB code](UR10Simple.m)

## 1. Introduction

At the end of a production line, parcels must reach the right dispatch pallet. This project models a sorting station where a UR10 picks up a parcel from a conveyor and places it on either the Local or Intercity pallet. The first blue parcel provides a common example for the simulation and the mathematical analysis.

![UR10 vacuum cup over the first blue parcel on the conveyor](BluePick.png)

*The first blue pick at 15.60 s of simulation time. The vacuum cup approaches the flat top of the parcel.*

## 2. Project objectives

- Route red parcels to Local and blue parcels to Intercity using one robot.
- Calculate the suction sensor pose from the six recorded joint angles, then solve for angles that reach the measured pose.
- Measure transfer time, examine the interval between placements and quantify the difference between MATLAB and CoppeliaSim.

## 3. Why we selected the UR10

The robot must reach across the conveyor and serve two pallets from a fixed base. The UR10 is a **six-axis articulated collaborative robot**. Its shoulder and elbow position the tool over a parcel, while its wrist lets the suction cup face down during the lift and placement.

| UR10 feature | Why it matters at this station |
|---|---|
| Six rotary joints | The arm can change the tool position and orientation as it moves between destinations. |
| 1,300 mm reach | The pallet grid centres are approximately 700 mm horizontally from the base. The three recorded transfers demonstrate access to the sampled slots. Height and tool orientation also affect reach. |
| 10 kg rated payload | The controller assigns each parcel a mass of 0.5 kg. A physical installation would also need to account for the gripper, mounting hardware and load distribution. |
| ±0.1 mm specified repeatability | Repeated placement matters when filling pallet slots. The manufacturer's figure describes the physical robot under test conditions. This project checks a simulated pose separately. |

Specifications come from the [original UR10 technical sheet](https://www.universal-robots.com/media/50895/ur10_en.pdf). The simulated vacuum cup suits the flat faces of the modelled boxes.

## 4. Manufacturing process and assembly-line role

This station performs **automated material handling** after packing. The conveyor transports individual items, the sensor identifies their route, and the arm performs pick-and-place and palletizing. On an assembly line, this operation could move finished, boxed products from packing to dispatch. The simulation covers sorting and palletizing only.

## 5. Case study — two destinations on one conveyor

The scene controller generates 220 mm cubic parcels. A full batch is configured for nine red and nine blue parcels. The demonstration starts with blue, blue and red so the first example is easy to follow.

```mermaid
flowchart TD
    A[Conveyor feeds a parcel] --> B[Vision sensor checks colour and position]
    B --> C[Controller holds the centred parcel in the queue]
    C --> D[UR10 lowers the cup and lifts the parcel]
    D --> E{Assigned colour}
    E -->|Blue| F[Intercity pallet]
    E -->|Red| G[Local pallet]
    F --> H[Release in the next slot]
    G --> H
    H --> I[Return for the next parcel]
```

The conveyor continues running while the controller holds a detected parcel for pickup. The controller uses the colour assigned at spawning to match the detection to a parcel and command its route. The simulation models suction by attaching the parcel to a tool frame and detaching it at the destination. These simplifications matter when interpreting sorting performance.

## 6. Denavit–Hartenberg parameters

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

## 7. Kinematics of the first blue pick

### Forward kinematics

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

| CoppeliaSim at 15.60 s | MATLAB at 15.60 s |
|---|---|
| ![Blue parcel under the suction cup](BluePick.png) | ![DH frame origins and suction sensor](MATLAB-Pick.png) |

#### How MATLAB draws the graph

For each joint, MATLAB multiplies the transforms from the world frame up to that joint and extracts the first three entries of column 4. Each point is therefore in the same world coordinate system. The final fixed tool offset gives the orange sensor point.

```matlab
position = T(1:3,4);     % X, Y, Z in metres
rotation = T(1:3,1:3);   % orientation used by inverse kinematics
```

The graph connects DH frame origins. Its orange point marks the sensor. The blue lines represent the arm, regardless of parcel colour.

### Inverse kinematics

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

## 8. Simulation demonstration

![UR10 picks a blue parcel from the conveyor and places it on the Intercity pallet](Demo.gif)

[Open the full-resolution MP4](BlueParcel.mp4) for playback controls. The clip begins at 8.00 s of simulation time. The pick appears **7.60 s into the clip** and placement at **13.95 s**. The transfer takes **21.95 − 15.60 = 6.35 s**.

The clip is a separate run with the same first parcel colour and timing. Small pose differences between runs are possible.

## 9. Results and discussion

### Production speed and efficiency

| Parcel | Destination | Pick (s) | Place (s) | Transfer (s) |
|---|---|---:|---:|---:|
| Blue 1 | Intercity | 15.60 | 21.95 | 6.35 |
| Blue 2 | Intercity | 29.35 | 35.25 | 5.90 |
| Red 3 | Local | 42.90 | 49.15 | 6.25 |

The mean transfer took **6.17 seconds**. Times use the lowest sampled suction pad positions at the conveyor and pallets. They exclude the return trip and waiting time. A throughput estimate would require full cycles over a longer run.

**How much time falls outside the transfer?** The first two placements were 35.25 − 21.95 = 13.30 s apart. The next two were 49.15 − 35.25 = 13.90 s apart. The average interval was **13.60 s**, equivalent to **4.41 placements per minute** over those two intervals. This short observation cannot establish a sustained production rate.

The second and third transfers occupied 5.90 + 6.25 = 12.15 s of the 27.20 s between the first and third placements, or **44.7%**. The remaining 15.05 s includes return, approach and any waiting. Logging these stages separately would show where time could be saved. There is no manual benchmark for a percentage improvement.

### Position comparison at the first pick

| Sensor axis | MATLAB (mm) | CoppeliaSim (mm) | Absolute difference (mm) |
|---|---:|---:|---:|
| X | -424.94 | -425.59 | 0.653 |
| Y | -256.35 | -256.55 | 0.191 |
| Z | 398.87 | 398.06 | 0.811 |

Using the unrounded coordinates, the 3D distance is approximately √(0.6528² + 0.1905² + 0.8112²) = **1.059 mm**. This measures agreement between two models at a single sensor pose. Measuring physical repeatability would require repeated trials at the same target.

## 10. Advantages and disadvantages

| Benefit | Trade-off |
|---|---|
| One arm serves both destinations. | The pallets share one robot, so a delay affects both routes. |
| The controller assigns the next slot automatically. | A change in parcel dimensions may require new spacing and approach heights. |
| A vacuum cup can lift the modelled boxes from above. | Damaged or porous surfaces may prevent a reliable seal. |

## 11. Limitations and improvements

- **Sorting reliability.** Test all 18 parcels and independently compare detected colours and final destinations. The current controller also knows each parcel's assigned colour.
- **Gripping and motion.** Test moving pickups, variable parcel sizes and failed vacuum seals. The present model holds parcels still for pickup and places them directly into slots.
- **Deployment.** Assess pinch points, dropped loads and access to the moving conveyor before physical trials. A collaborative arm is only one component of the station.

## 12. Conclusion

The UR10 transferred parcels to both destinations. Three sampled transfers averaged **6.17 s**, and the first pick gave a **1.059 mm** difference between the calculated and recorded sensor positions. The longer placement interval shows why evaluating the entire cycle matters when estimating production speed.

## Run the project

1. Open [ParcelSorting.ttt](ParcelSorting.ttt) in CoppeliaSim Edu 4.11 and press Play. This demo converts the camera buffer to a string for pixel reading and starts with blue, blue, red. The remaining order varies. The [original scene](Original-Parcel-Sorting.ttt) preserves the randomized sequence and may require the buffer conversion in this version.
2. Upload [UR10Simple.m](UR10Simple.m) to MATLAB Online and press Run. The script contains recorded inputs and runs independently of CoppeliaSim. Run the entire file. The Command Window shows the DH table with angle offsets, the general formula, a worked A1 entry, A1 through A6, the base and tool transforms, the combined matrix and the eight graph coordinates. It then reports the IK solution, FK comparison and three transfer times. It also saves Results.txt and UR10Pick.png in a new folder.

## 13. References and team contributions

- Universal Robots, [UR10 technical specifications](https://www.universal-robots.com/media/50895/ur10_en.pdf).
- Universal Robots, [DH parameters for kinematics and dynamics](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/). The calculations above use the scene's reference frames and angular offsets.
- Project evidence includes the [original CoppeliaSim scene](Original-Parcel-Sorting.ttt), [demonstration scene](ParcelSorting.ttt), [MATLAB calculations](UR10Simple.m) and [recorded transfer](BlueParcel.mp4).

| Team responsibility | Contribution |
|---|---|
| CoppeliaSim development | Conveyor, vision sensor, sorting controller and robot movement |
| MATLAB analysis | DH model, forward and inverse kinematics, sensor comparison and timing analysis |


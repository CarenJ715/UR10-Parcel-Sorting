# UR10 parcel sorting with CoppeliaSim and MATLAB

A vision sensor detects parcels on a conveyor. A six-axis UR10 uses a vacuum cup to move blue parcels to the Intercity pallet and red parcels to the Local pallet.

**[Watch or download the captioned demonstration (MP4, 16 seconds)](BlueParcel.mp4)**

The clip begins 8 seconds into the simulation. Pause at 00:07.60 in the video to compare the blue parcel pick with the MATLAB model below. The arm places the parcel at 00:13.95.

| CoppeliaSim at 15.60 s | MATLAB at 15.60 s |
|---|---|
| ![Blue parcel under the suction cup](BluePick.png) | ![DH frame origins and suction sensor](MATLAB-Pick.png) |

The graph connects DH frame origins. Its orange point marks the sensor. The blue lines represent the arm, regardless of parcel colour.

## Run the project

1. Open [ParcelSorting.ttt](ParcelSorting.ttt) in CoppeliaSim Edu 4.11 and press Play. This demo converts the camera buffer to a string for pixel reading and starts with blue, blue, red. The remaining order varies. The [original scene](Original-Parcel-Sorting.ttt) preserves the randomized sequence and may require the buffer conversion in this version.
2. Upload [UR10Simple.m](UR10Simple.m) to MATLAB Online and press Run. The script contains recorded inputs and runs independently of CoppeliaSim. It prints the DH table, forward and inverse calculations, comparison and timing results. It also saves Results.txt and UR10Pick.png in a new folder.

## How closely does the model match the first pick?

Forward kinematics multiplies six standard DH transforms and applies the base and sensor offsets. Inverse kinematics starts near the recorded configuration and adjusts the six angles to fit the measured sensor pose.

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

## Transfer times

| Parcel | Destination | Pick (s) | Place (s) | Transfer (s) |
|---|---|---:|---:|---:|
| Blue 1 | Intercity | 15.60 | 21.95 | 6.35 |
| Blue 2 | Intercity | 29.35 | 35.25 | 5.90 |
| Red 3 | Local | 42.90 | 49.15 | 6.25 |

The mean transfer took **6.17 seconds**. Times use the lowest sampled suction pad positions at the conveyor and pallets. They exclude the return trip and waiting time. A throughput estimate would require full cycles over a longer run.

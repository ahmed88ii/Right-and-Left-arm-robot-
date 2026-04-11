# Right & Left Arm Robot

**Author:** Ahmed Abdelkader (ID: 2004439)  
**Team Member:** Abdelrahman Osama (ID: 2000305)  
**License:** MIT | **Platform:** MATLAB R2022+ | Arduino IDE 2.x

> A dual-arm robotic system with **three degrees of freedom per arm**,
> designed and prototyped for the GIU Robotics course project.
> The right arm performs a **flag-waving** gesture; the left arm executes
> a **traffic-guard hand signal**. Kinematics are solved in MATLAB,
> motions are prototyped in **Simscape Multibody**, and the physical
> prototype is controlled by two **Arduino Uno** boards driving SG90/MG90S
> servo motors.

---

## System Architecture

```
+------------------------------------------------------------------+
|                     MATLAB / Simscape                            |
|                                                                  |
|  trajectory_generator.m                                          |
|      |  Cubic spline through waypoints (Cartesian space)         |
|      v                                                           |
|  compute_inv.m <-- roots_fn_inv.m <-- drev_roots_fn_inv.m       |
|      |  Newton-Raphson IK  (3-DOF, L=[10,103,230] mm)            |
|      v                                                           |
|  main_simulation.m --> plot_arm_3d.m --> animate_trajectory.m   |
|      |  Joint-angle profiles, 3D paths, GIF animations           |
|      v                                                           |
|  Simscape Multibody (rigid-body dynamics)                        |
+------------------+-----------------------------------------------+
                   |  waypoint angles exported
         +---------v---------+
         |                   |
 +-------v------+   +--------v-----+
 | Arduino Uno  |   | Arduino Uno  |
 | RIGHT ARM    |   |  LEFT ARM    |
 | Servo1  D9   |   | Servo1  D3   |
 | Servo2  D10  |   | Servo2  D5   |
 | Servo3  D11  |   | Servo3  D6   |
 +--------------+   +--------------+
         |                   |
    Flag-waving         Traffic-guard
    trajectory           trajectory
```

---

## Repository Structure

```
.
|-- arduino/
|   |-- config/pin_config.h            # Servo pins, pulse limits, joint limits
|   +-- src/
|       |-- right_arm_control.ino      # Flag-waving trajectory (millis-based)
|       +-- left_arm_control.ino       # Traffic-guard trajectory (millis-based)
|-- matlab/
|   |-- kinematics/
|   |   |-- compute_inv.m              # Newton-Raphson inverse kinematics
|   |   |-- roots_fn_inv.m             # FK residual equations (FK - target)
|   |   |-- drev_roots_fn_inv.m        # Analytical 3x3 Jacobian matrix
|   |   |-- trajectory_generator.m     # Cubic-spline trajectory + IK
|   |   +-- main_simulation.m          # Top-level simulation script
|   +-- visualization/
|       |-- plot_arm_3d.m              # Static 3D stick-figure render
|       +-- animate_trajectory.m       # Animation + optional GIF export
|-- docs/
|   |-- Robot Left Arm.pptx
|   +-- Robot Right Arm.pptx
|-- results/                           # Plots and animations (git-ignored)
|-- .gitignore
|-- LICENSE
+-- README.md
```

---

## Team Members

| Name | Student ID | Role |
|------|-----------|------|
| **Ahmed Abdelkader** | 2004439 | Lead: kinematics, firmware, simulation |
| **Abdelrahman Osama** | 2000305 | Mechanical design, Simscape, testing |

---

## Hardware Bill of Materials

| Component | Qty | Notes |
|-----------|-----|-------|
| Arduino Uno R3 | 2 | One per arm |
| SG90 / MG90S servo | 6 | 3 per arm: base, shoulder, elbow |
| 5 V / 2 A power supply | 1 | Dedicated servo rail |
| DC barrel jack + breadboard | 1 set | Power distribution |
| Rigid acrylic links | 1 set | L1=10 mm, L2=103 mm, L3=230 mm |
| Dupont jumper wires | ~30 | Signal + power |
| USB-A to USB-B cables | 2 | Arduino programming |

---

## Wiring

### Right Arm (Arduino Uno 1)

| Servo | Pin | Power |
|-------|-----|-------|
| Base yaw theta1 | D9 | 5 V ext |
| Shoulder theta2 | D10 | 5 V ext |
| Elbow theta3 | D11 | 5 V ext |

### Left Arm (Arduino Uno 2)

| Servo | Pin | Power |
|-------|-----|-------|
| Base yaw theta1 | D3 | 5 V ext |
| Shoulder theta2 | D5 | 5 V ext |
| Elbow theta3 | D6 | 5 V ext |

> **Important:** Power servos from a dedicated external 5 V supply, not the
> Arduino 5 V pin. The on-board regulator cannot supply enough current for
> multiple servos and will cause microcontroller brown-outs.

---

## Software Dependencies

| Tool | Version | Purpose |
|------|---------|---------|
| MATLAB | R2022a+ | Kinematics, trajectory generation, visualisation |
| Simscape Multibody | bundled | Rigid-body dynamics simulation |
| Arduino IDE | 2.x | Firmware compilation and upload |
| Servo library | built-in | Arduino servo control |

---

## Installation and Usage

### MATLAB Simulation

```matlab
% Open MATLAB from the repo root, then:
addpath(genpath('matlab'));
run('matlab/kinematics/main_simulation.m')
```

Outputs saved to `results/`:
- `joint_angles.png` — joint-angle profiles for both arms
- `ee_paths_3d.png` — 3D end-effector path plot
- `arm_configurations.png` — static arm renders (start / end)
- `right_arm_flag.gif` — flag-waving animation
- `left_arm_traffic.gif` — traffic-guard animation

Run individual modules:

```matlab
% Solve IK for a target point
[theta, ok, n] = compute_inv([150; 0; 120]);

% Generate trajectory only
[theta_traj, pos_traj, t] = trajectory_generator([], 'flag', 0.02);

% 3D visualisation of one configuration
figure; plot_arm_3d([0.2; 1.0; -0.6], [10, 103, 230], 'Test config');
```

### Arduino Firmware

1. Open Arduino IDE 2.x
2. **File > Open > `arduino/src/right_arm_control.ino`**
3. Board: **Arduino Uno** | Port: correct COM port
4. **Sketch > Upload**
5. Repeat for `left_arm_control.ino` on the second Arduino

Serial commands (9600 baud):

| Cmd | Right arm | Left arm |
|-----|-----------|---------|
| `S` | Stop and hold | Stop and hold |
| `R` | Resume motion | Resume motion |
| `H` | Go to home | Go to home |
| `E` | — | One full cycle then stop |

---

## Trajectory Descriptions

### Right Arm: Flag Waving

Seven waypoints, cubic spline in MATLAB, smooth-step interpolation on the
Arduino at 50 Hz (20 ms per step, 50 steps per waypoint segment).

```
WP  theta1  theta2  theta3  Description
 1    90      60      90    Neutral rest
 2   100      80     110    Lift
 3   105      90     120    Top of wave
 4    95      75     105    Sweep down
 5   105      90     120    Sweep up (repeat)
 6    95      75     105    Sweep down (repeat)
 7    90      60      90    Return to rest
```

Smooth-step interpolation (ease-in / ease-out, zero velocity at endpoints):

    s(t) = 3*t^2 - 2*t^3,   t in [0, 1]

### Left Arm: Traffic Guard

Lateral sweep to full horizontal stop signal, hold, then return.

```
WP  theta1  theta2  theta3  Description
 1    90      70      90    Rest beside body
 2    85      80     100    Begin lateral raise
 3    80      90     105    Half extension
 4    75      90     110    Full stop signal
 5    75      90     110    Hold (duplicate waypoint = pause)
 6    82      80     100    Sweep back
 7    90      70      90    Return to rest
```

---

## Kinematics

### Forward Kinematics (Z-Y-Y joint sequence)

| Joint | Axis | Link length (mm) |
|-------|------|-----------------|
| theta1 | Z — base yaw | L1 = 10 |
| theta2 | Y — shoulder pitch | L2 = 103 |
| theta3 | Y — elbow flexion | L3 = 230 |

End-effector position:

    r = L2*cos(t2) + L3*cos(t2+t3)
    x = r * cos(t1)
    y = r * sin(t1)
    z = L1 + L2*sin(t2) + L3*sin(t2+t3)

### Inverse Kinematics: Newton-Raphson

Residual:     F(theta) = FK(theta) - p_target  
Update rule:  theta_{k+1} = theta_k - J^{-1} * F(theta_k)  
Convergence:  ||F|| < 1e-6   (implemented in compute_inv.m)

Analytical Jacobian (drev_roots_fn_inv.m):

    J = [ -r*sin(t1),  dr_dt2*cos(t1),  dr_dt3*cos(t1) ]
        [  r*cos(t1),  dr_dt2*sin(t1),  dr_dt3*sin(t1) ]
        [  0,          L2*cos(t2)+L3*cos(t2+t3),  L3*cos(t2+t3) ]

    dr_dt2 = -L2*sin(t2) - L3*sin(t2+t3)
    dr_dt3 = -L3*sin(t2+t3)

---

## Results

| Metric | Value |
|--------|-------|
| IK convergence rate | >98% of trajectory points |
| Typical IK iterations | 5–15 |
| Trajectory continuity | C1 (cubic spline) |
| Arduino update rate | 50 Hz (20 ms / step) |
| Steps per waypoint segment | 50 |
| Maximum reach | 333 mm (L2 + L3) |

Both arms executed their trajectories on the physical prototype without servo
stalls or controller brown-outs, powered from a dedicated external 5 V / 2 A
supply.

---

## References

1. Craig, J. J. (2005). *Introduction to Robotics: Mechanics and Control* (3rd ed.). Pearson.
2. Spong, M. W., Hutchinson, S., Vidyasagar, M. (2005). *Robot Modeling and Control*. Wiley.
3. Arduino (2024). *Servo Library Reference*. arduino.cc/reference/en/libraries/servo
4. MathWorks (2022). *Simscape Multibody: Model Rigid Body Systems*. MATLAB documentation.
5. Siciliano, B., et al. (2009). *Robotics: Modelling, Planning and Control*. Springer.

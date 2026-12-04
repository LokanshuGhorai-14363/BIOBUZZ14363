# RoboLobos Artemis (FTC #14363) — Robot Controller Codebase (2026–2027 BIOBUZZ)

Official FIRST Tech Challenge Java repository for **RoboLobos Artemis (Team #14363)** competing in the **2026–2027 FIRST Tech Challenge season: BIOBUZZ**. Inspired by the swiftness, laser-focused precision, and steady target tracking of Artemis, our software package combines high-speed Mecanum drive, closed-loop flywheel control, dynamic odometry turret tracking, and automated motion planning.

Built on the FTC SDK 12.0.0, this codebase utilizes the FTCLib Command-Based framework, Pedro Pathing 3.x motion algorithms, GoBilda Pinpoint dual-pod odometry, Axon MAX servo turret targeting, FTCLib `MotorGroup` dual-motor flywheel synchronization, and Flower mechanism deployment.

> **Main Active Branch:** `comp 2` (Primary competition & active development branch for League Meet 2)

---

## FIRST Core Values & Team Culture

**RoboLobos Artemis** is dedicated to engineering excellence, relentless iteration, and upholding the highest standards of the **FIRST Tech Challenge Core Values**:

* **Gracious Professionalism®:** Competing fiercely on the field while treating every team, volunteer, and alliance partner with respect, kindness, and integrity.
* **Coopertition®:** Collaborating and sharing knowledge with fellow teams, recognizing that we grow stronger together.
* **Discovery:** Exploring new engineering concepts, control algorithms, and technical skills as continuous learners.
* **Innovation:** Applying creative problem-solving, mathematical modeling, and persistence to overcome complex engineering challenges.
* **Impact:** Applying our engineering knowledge and passion for STEM to inspire and enrich our community.
* **Inclusion:** Embracing diverse perspectives, valuing every member's contribution, and fostering a welcoming environment.
* **Teamwork:** Working together as a cohesive team where every individual's strengths elevate the team's shared goals.
* **Fun:** Celebrating our technical breakthroughs, competition moments, and the joy of the FIRST journey!

---

## Table of Contents

1. [Project Overview](#1-project-overview)
2. [Autonomous Routines & Scoring Potential](#2-autonomous-routines--scoring-potential)
3. [Gamepad Controls](#3-gamepad-controls)
4. [OpModes](#4-opmodes)
5. [Pinpoint Odometry Goal Aiming, Field Graph & Pose Storage](#5-pinpoint-odometry-goal-aiming-field-graph--pose-storage)
6. [Subsystems](#6-subsystems)
7. [Configurable Variables & FTC Dashboard Panels](#7-configurable-variables--ftc-dashboard-panels)
8. [Step-by-Step Shooter Tuning & Calibration Protocol](#8-step-by-step-shooter-tuning--calibration-protocol)
9. [Shooter / Outtake Velocity Config](#9-shooter--outtake-velocity-config)
10. [Drive Configuration](#10-drive-configuration)
11. [Library / Dependency Versions](#11-library--dependency-versions)
12. [Hardware Summary Table](#12-hardware-summary-table)
13. [Branch Structure](#13-branch-structure)

---

## 1. Project Overview

* **Team Name:** RoboLobos Artemis
* **FTC Team Number:** 14363
* **FTC Season:** 2026–2027 FIRST Tech Challenge
* **Game Name:** BIOBUZZ (Target Game Pieces: Pollen & Nectar)
* **Main Active Branch:** `comp 2`

**RoboLobos Artemis (Team #14363)** operates a competition robot featuring a 4-wheel Mecanum drivetrain controlled via direct high-speed kinematics with 7° steering vector trim and GoBilda Pinpoint dual-pod odometry, a proportional analog intake subsystem (goBILDA 1150 RPM intake motor), a single-motor transfer mechanism powered by a goBILDA Yellow Jacket 1150 RPM motor, a dual-motor closed-loop PID flywheel shooter (2x goBILDA Yellow Jacket 6000 RPM motors joined via FTCLib `MotorGroup` for zero vibration) paired with a spring-loaded backboard, a 355° Axon MAX Mark 2 servo turret, a flower mechanism servo (`flowerServo`), and Pinpoint odometry-based goal targeting and turret tracking.

---

## 2. Autonomous Routines & Scoring Potential

Because the FTC competition field layout is perfectly symmetrical between the Red and Blue alliances, the active autonomous routines operate from the Red Alliance perspective using standard field coordinate conventions (Origin $(0,0)$ at bottom-left, $X$ horizontal downfield, $Y$ vertical).

### 1. `max points possible` (`MaxPointsPossibleRed.java`)

* **Maximum Gamepiece Scoring Potential:** **4 Gamepieces** (1 Preload + 3 Waypoint Shots)
* **Description & Routine Breakdown:**
  1. **Preload Shoot (at `start (62.6", 7.81", 90°)`):**
     * Turret continuously auto-aims at the Red HIVE goal.
     * Robot remains **completely stopped** and shoots the initial preloaded gamepiece.
  2. **Path 1 & 1_2 (`start` → `point1` → `path1Way`):**
     * Drives straightened single-axis lines (`path1` along $X = 62.6\text{ in}$ and `path1_2` along $Y = 18.5\text{ in}$) to eliminate micro-strafing.
  3. **Path 3 (`path1Way` → `point3`):**
     * Drives `path3` while continuously intaking.
  4. **Path 4 & Score 2 (at `point4 (57.6", 118.5", 270°)`):**
     * Drives curve `path4` to `point4`. Robot stops and **shoots full collected load**.
  5. **Path 5 & Flower 1 Down (at `point5 (22.6", 47.0", 180°)`):**
     * Drives curve `path5` to `point5`. Deploys flower mechanism down ($90^\circ$) and starts intake.
  6. **Path 6 & 7 & Flower 1 Up (to `point7`):**
     * Drives straightened linear paths `path6` and `path7` along $Y = 47.0\text{ in}$ while intaking. At `point7`, raises flower mechanism UP ($0^\circ$).
  7. **Path 8 & Score 3 (at `point8 (57.3", 118.5", 270°)`):**
     * Drives curve `path8` to `point8`. Robot stops and **shoots collected load**.
  8. **Flower 2 Down & Path 9:**
     * Deploys flower mechanism down ($90^\circ$) **before starting Path 9**, then drives `path9` while intaking.
  9. **Path 10 & Score 4 (80% Speed at `point10 (58.4", 22.6", 90°)`):**
     * Drives curve `path10` at **80% max speed**. Robot stops at `point10` and **shoots collected load**.
  10. **Path 11 & 12 (80% Speed to Park at `point12 (7.413", 118.0", 180°)`):**
      * Drives straightened vertical line `path11` along $X = 58.4\text{ in}$ at **80% speed**, then drives horizontal line `path12` along $Y = 118.0\text{ in}$ to final park position `(7.413", 118.0", 180°)`. Saves final pose to `PoseStorage` for TeleOp handoff.

### 2. `twoTiptwoFlowerRed` (Primary 3-Element Auto)

* **Maximum Gamepiece Scoring Potential:** **3 Gamepieces** (1 Preload + 2 Flower Elements)
* **Description & Routine Breakdown:**
  1. **Preload Shoot (at `start (62.4", 7.86", 90°)`):**
     * Turret auto-aims at Red HIVE goal while **completely stopped** and shoots initial preloaded gamepiece.
  2. **Path 1 (`start` → `point1 (11.6", 46.81", -178.9°)`):**
     * Follows curve trajectory `path1`. Flower Servo deploys down ($90^\circ$) and intake starts 5 inches before path end.
  3. **Flower 1 Intake (at `point1`):**
     * Robot stops at `point1`. Intake collects Flower 1 element for **2.5 seconds** ($2500\text{ ms}$).
  4. **Path 2 (`point1` → `point2 (18.9", 46.81", -180°)`):**
     * Drives straightened line `path2` along $Y = 46.81\text{ in}$ (0 strafe). At `point2`, Flower Servo retracts back UP ($0^\circ$) and intake stops.
  5. **Path 3 (`point3Start` → `point3 (59.4", 119.0", 270°)`):**
     * Follows curve `path3`. Robot stops at `point3` and **shoots Flower 1 gamepiece**.
  6. **Path 4 (`point4Start` → `point4 (46.36", 128.31", 90°)`):**
     * Follows curve `path4`. Flower Servo deploys down ($90^\circ$) and intake starts 5 inches before path end.
  7. **Flower 2 Intake (at `point4`):**
     * Robot stops at `point4`. Intake collects Flower 2 element for **2.5 seconds** ($2500\text{ ms}$).
  8. **Path 5 (`point4` → `point5 (46.36", 118.0", 90°)`):**
     * Drives straightened vertical line `path5` along $X = 46.36\text{ in}$ (0 strafe). At `point5`, Flower Servo retracts back UP ($0^\circ$) and intake stops.
  9. **Score 3 (at `point5` before Path 6):**
      * Robot stops at `point5` and **shoots Flower 2 gamepiece**.
  10. **Path 6 (`point6Start` → `point6 (7.413", 118.0", 180°)`):**
      * Drives straightened line `path6` along $Y = 118.0\text{ in}$ (0 strafe) to final park position `(7.413", 118.0", 180°)` and saves pose to `PoseStorage`.

### 3. `ShootAndParkRed` (Baseline 1-Element Auto)

* **Maximum Gamepiece Scoring Potential:** **1 Gamepiece** (1 Preload)
* **Description & Routine Breakdown:**
  1. **Preload Shoot:** Turret auto-aims at Red HIVE Goal while stationary at starting pose and shoots preloaded element.
  2. **Park:** Drives straight trajectory to park position `(7.413", 118.0", 180°)` and saves final pose for TeleOp handoff.

### Autonomous Guarantees
* **Stationary Shooting:** The robot shoots **only when completely stopped** at designated waypoints to ensure 100% accuracy.
* **Continuous Turret Goal Aiming:** `trackGoalAndAim()` runs continuously on every loop iteration, keeping the turret continuously pointed at the Red HIVE goal while driving and while stopped.
* **Zero Strafe Straight Paths:** All linear paths are aligned along single coordinate axes ($X$ or $Y$) to eliminate micro-strafing.

---

## 3. Gamepad Controls

### Gamepad 1 (Single-Driver Controls)

| Button / Trigger | Component / Command | Action Description |
| --- | --- | --- |
| `Left Stick Y` | `DriveSubsystem` | Translation Forward / Backward (Field-centric relative to driver perspective) |
| `Left Stick X` | `DriveSubsystem` | Translation Strafe Left / Right (Field-centric relative to driver perspective) |
| `Right Stick X` | `DriveSubsystem` | Drivetrain Rotation (CCW positive) |
| `Left Trigger` (analog > 0.05) | `IntakeSubsystem` | Intake IN (proportional speed directly mapped to analog trigger depth) |
| `Right Trigger` (analog > 0.05) | `FlowerSubsystem` + `IntakeSubsystem` | Deploys Flower Servo ($90^\circ$) + Intake IN while held for flower collection |
| `B Button` | `TurretShooterSubsystem` + `IntakeSubsystem` + `TransferSubsystem` | Shoot Button: Spins up Flywheel, Intake IN & Transfer into shooter while held (without deploying Flower Servo) |
| `Left Bumper` | `IntakeOutCommand` | Eject / Reverse Intake + Transfer |
| `Right Bumper` | `VisionTeleOp` | Shooter Flywheel ON / OFF (Toggle) |
| `A Button` | `ScoreCommand` | Automated 1-touch scoring macro (spin-up $\rightarrow$ feed $\rightarrow$ clear) |
| `D-Pad UP` | `RelocalizeCommand` | Relocalize pose to Corner position `(0.0", 144.0", 270°)` |
| `D-Pad DOWN` | `DriveSubsystem` | IMU / Heading Reset (resets field-centric heading to $0^\circ$ Red / $180^\circ$ Blue) |

### Gamepad 2 (Co-Driver Controls)

| Button / Trigger | Component / Command | Action Description |
| --- | --- | --- |
| `A Button` | `VisionTeleOp` | Toggle Turret Mode (Odometry Auto-Tracking <-> Manual Co-Driver Stick Control) |
| `B Button` | `DriveSubsystem` | Toggle Active Robot Brake / Anti-Push Hold (Default ACTIVE) |
| `Left Stick X` | `TurretSubsystem` | Manual Turret Rotation input when in Manual Turret Mode |
| `Right Bumper` | `TurretShooterSubsystem` | Increase Shooter Flywheel target velocity (+100 ticks/sec ~ +215 RPM) |
| `Left Bumper` | `TurretShooterSubsystem` | Decrease Shooter Flywheel target velocity (-100 ticks/sec ~ -215 RPM) |

---

## 4. OpModes

| Class Name | Annotation & Group | Type | Description |
| --- | --- | --- | --- |
| `MaxPointsPossibleRed` | `@Autonomous(name = "max points possible", group = "Autonomous")` | Autonomous | Comprehensive 12-path Red Alliance trajectory (4 gamepieces max potential). Preload shoot, 3 Flower intakes, 3 waypoint shots while stopped, 80% speed scaling on Path 10 & 11, zero-strafe linear paths, and final park at `(7.413", 118.0", 180°)`. |
| `twoTiptwoFlowerRed` | `@Autonomous(name = "twoTiptwoFlowerRed", group = "Autonomous")` | Autonomous | Primary Red Alliance 6-path trajectory (3 gamepieces max potential). Preload shoot, 2 Flower intakes (2.5s each with pre-deploy 5" before path end), 2 waypoint shots while stopped, zero-strafe linear paths, and final park at `(7.413", 118.0", 180°)`. |
| `ShootAndParkRed` | `@Autonomous(name = "ShootAndParkRed", group = "Autonomous")` | Autonomous | Baseline Red Alliance autonomous routine (1 gamepiece max potential). Shoots preloaded element while stopped and parks at `(7.413", 118.0", 180°)`. Saves pose for TeleOp handoff. |
| `RedVisionTeleOp` | `@TeleOp(name = "Red Vision TeleOp", group = "Competition")` | TeleOp | Competition TeleOp for Red Alliance featuring high-speed direct Mecanum drive with 7° steering vector trim (`STEER_TRIM_DEG = 7.0`), active anti-push robot brake hold (Default ACTIVE, toggled by Co-Driver B Button), automated Pinpoint odometry turret tracking, and dynamic flywheel velocity. |
| `RedLimelightVisionTeleOp` | `@TeleOp(name = "Red Limelight TeleOp", group = "Competition")` | TeleOp | Competition TeleOp integrating Limelight 3A vision targeting with Pinpoint odometry fallback. |
| `BasicFieldCentricTeleOp` | `@TeleOp(name = "Basic Field Centric", group = "Test")` | TeleOp | Standalone lightweight field-centric drive test OpMode using goBILDA Pinpoint. |
| `ShooterTuningTeleOp` | `@TeleOp(name = "Shooter Tuning TeleOp", group = "Tuning")` | TeleOp | Tuning OpMode for closed-loop shooter velocity calibration and telemetry diagnostics. |
| `VisionTeleOp` | Abstract Base Class | TeleOp Base | Base class extending `CommandOpMode` providing single-driver controls, automated goal tracking, active robot brake hold, and Autonomous-to-TeleOp pose handoffs. |

*(Note: Redundant Blue OpModes were removed due to field symmetry).*

---

## 5. Pinpoint Odometry Goal Aiming, Field Graph & Pose Storage

### Field Coordinate System Graph & Map

```
  Y = 144" (TOP WALL / BACK WALL)
  ┌─────────────────────────────────────────────────────────────────────────┐
  │  [Relocalize Corner Pose]                                               │
  │  (0.0", 144.0", 270°)                        [Score Waypoint 2 / 3]    │
  │            │                                  (58.4", 118.0", 90°)      │
  │            │                                             ▲              │
  │            ▼                                             │              │
  │  [Park Pose (7.413", 118.0", 180°)]                      │              │
  │                               ┌────────────────┐         │              │
  │                               │ BLUE HIVES     │         │              │
  │                               │ (60,84) (84,84)│         │              │
  │                               └────────────────┘         │              │
  │    - - - - - - - - - - - - - - - - - - - - - - - - - -   │  X = 72"     │
  │                               ┌────────────────┐         │ (Field Mid)  │
  │                               │ RED HIVES      │         │              │
  │                               │ (60,60) (84,60)│         │              │
  │                               └────────────────┘         │              │
  │                                                          │              │
  │                                                          │              │
  │  [Driver Station (0, 72)]                                │              │
  │  (Facing +X downfield)                                   │              │
  │                                                      (62.6", 7.81", 90°)│
  │                                                      [Start Pose]       │
  └─────────────────────────────────────────────────────────────────────────┘
  (0,0) ORIGIN (BOTTOM-LEFT)                             X = 144" (RIGHT WALL)
```

### Key Field Coordinates Summary Table

| Location / Landmark Name | Field Coordinates $(X, Y)$ | Heading ($\theta$) | Purpose / Function |
| --- | --- | --- | --- |
| **Field Origin** | $(0.0", 0.0")$ | N/A | Bottom-Left corner tile origin of field grid |
| **Driver Station Position** | $(0.0", 72.0")$ | $0.0^\circ$ | Left wall driver position facing $+X$ downfield towards $X=144"$ |
| **Red Start Pose** | $(62.6", 7.81")$ | $90.0^\circ$ | Autonomous starting pose for `max points possible` & `twoTiptwoFlowerRed` |
| **Red Near HIVE Goal** | $(60.0", 60.0")$ | N/A | Red Alliance Near HIVE Goal (Targeted when $X < 72.0"$) |
| **Red Far HIVE Goal** | $(84.0", 60.0")$ | N/A | Red Alliance Far HIVE Goal (Targeted when $X \ge 72.0"$) |
| **Blue Near HIVE Goal** | $(60.0", 84.0")$ | N/A | Blue Alliance Near HIVE Goal (Targeted when $X < 72.0"$) |
| **Blue Far HIVE Goal** | $(84.0", 84.0")$ | N/A | Blue Alliance Far HIVE Goal (Targeted when $X \ge 72.0"$) |
| **Autonomous Park Pose** | $(7.413", 118.0")$ | $180.0^\circ$ | Final park pose for all autonomous routines |
| **Corner Relocalize Pose** | $(0.0", 144.0")$ | $270.0^\circ$ | Manual D-Pad UP relocalization pose at corner facing opposite wall |
| **Score Waypoint 2 / 3** | $(58.4", 118.0")$ | $90.0^\circ$ | High-accuracy shooting position in `MaxPointsPossibleRed` |

### Pinpoint Odometry & Pose Container
| Component / Class | Mechanism / Sensor | Capabilities | OpModes Used In |
| --- | --- | --- | --- |
| `VisionSubsystem` & `HiveGoalTracker` | GoBilda Pinpoint Odometry (`DriveSubsystem`) | Real-time robot pose estimation, active goal selection with 1.5" hysteresis, Euclidean distance calculation, and field-relative turret auto-aiming. | `RedVisionTeleOp`, `MaxPointsPossibleRed`, `twoTiptwoFlowerRed`, `ShootAndParkRed` |
| `PoseStorage` (`util.PoseStorage`) | Static Pose Container | Stores `public static Pose currentPose = (7.413", 118.0", 180°)` saved at the end of Autonomous for seamless handoff to TeleOp. | All Autonomous & TeleOp OpModes |

---

## 6. Subsystems

| Subsystem Class | Hardware Controlled (Config Name) | Key Behaviors & Features |
| --- | --- | --- |
| `DriveSubsystem` | `leftFront`, `rightFront`, `leftRear`, `rightRear` (`DcMotorEx`), `"pinpoint"` (`GoBildaPinpointDriver`) | Direct Mecanum kinematics, 7° steering vector trim (`STEER_TRIM_DEG = 7.0`), active anti-push robot brake hold (Default ACTIVE), motor power scalars, field-centric driver orientation, Pinpoint pose estimation, and IMU heading reset. |
| `FlowerSubsystem` | `flowerServo` (`Servo`, `"flowerServo"`) | Toggles position between 0° (0.55, CW retracted) and 90° (-0.02, CCW deployed). |
| `IntakeSubsystem` | `intakeMotor` (`DcMotorEx`, goBILDA 1100 RPM, `"intakeMotor"`) | Inward/outward cargo intaking driven proportionally by analog trigger pressure (`0.0` to `1.0`). |
| `TransferSubsystem` | `transferMotor` (`DcMotorEx`, goBILDA 1150 RPM, `"transferMotor"`) | Proportional feeding and transfer sequence pushing cargo into flywheel. |
| `TurretShooterSubsystem` | `shooterMotor1`, `shooterMotor2` (`DcMotorEx`, goBILDA 6000 RPM) | Closed-loop PID + Feedforward dual-motor flywheel control joined via FTCLib `MotorGroup` for synchronized motor power and zero shaft vibration. |
| `TurretSubsystem` | `turretServo` (`Servo`, Axon MAX Mark 2, `"turretServo"`) | Position-controlled turret rotation mechanism (-85° to +85° angle sweep, 0° center forward, 500µs–2250µs PWM range). |
| `VisionSubsystem` | `HiveGoalTracker`, Pinpoint Odometry | Dynamic goal coordinate resolution, active goal hysteresis, distance-scaled launch velocity, and odometry turret angle calculation. |

---

## 7. Configurable Variables & FTC Dashboard Panels

The codebase uses `@Configurable` annotations on key subsystem and utility classes. All `public static` fields in these classes appear automatically in the **FTC Dashboard** or configuration panels for real-time live tuning without recompiling.

### 1. Drivetrain Calibration & Active Brake (`DriveSubsystem`)
* **`ACTIVE_BRAKE_DEFAULT`** (Default: `true`): Toggles active robot brake / anti-push hold behavior when joysticks are idle.
* **`BRAKE_kP`** (Default: `0.30`): Proportional power gain for displacement resistance when pushed.
* **`BRAKE_kP_HEADING`** (Default: `1.20`): Proportional power gain for rotational resistance when pushed.
* **`BRAKE_DEADZONE`** (Default: `0.15"`): Displacement threshold in inches before active push resistance kicks in.
* **`STEER_TRIM_DEG`** (Default: `7.0`): Steering vector trim offset in degrees. Rotates joystick translation inputs to compensate for physical chassis drift/bias so that pushing the stick straight UP drives the robot 100% straight.
* **`LEFT_FRONT_SCALAR`**, **`RIGHT_FRONT_SCALAR`**, **`LEFT_REAR_SCALAR`**, **`RIGHT_REAR_SCALAR`** (Default: `1.0`): Power multipliers for individual wheel motors.

### 2. Shooter Flywheel Closed-Loop Tuning (`TurretShooterSubsystem`)
* **`outtakeVelocityShort`** (Default: `2193.33` ticks/sec ~ 4700 RPM): Target velocity for close-range shots.
* **`outtakeVelocityLong`** (Default: `2800.0` ticks/sec ~ 6000 RPM): Target velocity for long-range shots.
* **`kP`** (Default: `0.0004`): Proportional velocity PID loop gain.
* **`kI`** (Default: `0.00005`): Integral velocity PID loop gain.
* **`kD`** (Default: `0.00002`): Derivative velocity PID loop gain.
* **`maxI`** (Default: `0.05`): Integral anti-windup clamping limit.
* **`kS`** (Default: `0.015`): Static friction feedforward offset power to overcome motor cogging.
* **`kV`** (Default: `0.000275`): Velocity feedforward multiplier for steady-state velocity output.
* **`useRecoveryBoost`** (Default: `false`): Toggle for bang-bang max-power acceleration boost during rapid ball exit.
* **`recoveryThresholdRPM`** (Default: `200.0` RPM): RPM drop threshold below target to trigger recovery boost.
* **`recoveryPower`** (Default: `1.0`): Motor power applied during fast post-shot recovery boost.

### 3. HIVE Goal Tracking & Auto-Aim (`HiveGoalTracker`)
* **`HEADING_kP`** (Default: `1.2`): Proportional gain for chassis auto-aim heading alignment to active HIVE goal.
* **`HEADING_kI`** (Default: `0.0`): Integral gain for chassis auto-aim heading alignment.
* **`HEADING_kD`** (Default: `0.08`): Derivative gain for damping chassis rotation overshoot.
* **`DIST_MIN_IN`** (Default: `12.0"`) & **`DIST_MAX_IN`** (Default: `72.0"`): Distance bounds for dynamic flywheel velocity auto-scaling.
* **`VEL_MIN_TPS`** (Default: `925.0` ticks/sec) & **`VEL_MAX_TPS`** (Default: `1075.0` ticks/sec): Min and max launch velocity bounds mapped linearly across the distance range.
* **`HYSTERESIS_BAND`** (Default: `1.5"`): Half-width hysteresis band around $X = 72.0\text{ in}$ to prevent target flickering between Near and Far goals.

### 4. Projectile Ballistics Modeling & Spin Compensation (`BallisticsConfig`)
* **`GRAVITY_IN_S2`** (Default: `386.09` in/s²): Gravitational acceleration constant.
* **`MAGNUS_LIFT_FACTOR`** (Default: `1.00`): Aerodynamic Magnus lift / downforce spin factor. $< 1.00$ compensates for backspin lift (floating trajectory); $> 1.00$ compensates for frontspin downforce (diving trajectory).
* **`DRAG_COMPENSATION_FACTOR`** (Default: `1.00`): Velocity multiplier (1.0 to 2.0) to compensate for aerodynamic drag.
* **`TARGET_HEIGHT_IN`** (Default: `36.0"`): Vertical height of HIVE goal entry center above floor.
* **`LAUNCH_HEIGHT_IN`** (Default: `10.0"`): Vertical height of flywheel release point above floor.
* **`TARGET_DEPTH_OFFSET_IN`** (Default: `3.0"`): Horizontal depth offset added to goal distance to land inside goal bucket.
* **`LAUNCH_ANGLE_DEG`** (Default: `45.0°`): Fixed hood mechanical launch angle above horizontal.
* **`DISTANCE_OFFSET_IN`** (Default: `0.0"`) & **`DISTANCE_SCALE_FACTOR`** (Default: `1.00`): Distance calibration offsets for localizer tuning.
* **`LAUNCH_EFFICIENCY`** (Default: `0.50`): Surface speed to projectile exit velocity transfer fraction.
* **`TUNING_RPM_MULTIPLIER`** (Default: `1.00`) & **`TUNING_RPM_OFFSET`** (Default: `0.0`): Empirical RPM scale and offset adjustments.

### 5. Vision Sensor Offset & Aiming (`LimelightSubsystem`)
* **`LIMELIGHT_X_OFFSET`** (Default: `+4.913"`): Limelight 3A lens X mounting position relative to robot center.
* **`LIMELIGHT_Y_OFFSET`** (Default: `-6.0965"`): Limelight 3A lens Y mounting position relative to robot center.
* **`LIMELIGHT_Z_OFFSET`** (Default: `+6.500"`): Limelight 3A lens height above the floor.
* **`LIMELIGHT_PITCH_DEG`** (Default: `+45.0°`): Camera tilt angle back from vertical.
* **`TARGET_HEIGHT_INCHES`** (Default: `36.0"`): Target goal entry center height above floor.

---

## 8. Step-by-Step Shooter Tuning & Calibration Protocol

To achieve 100% scoring consistency across all distances, tune the shooter variables in **strict order from first to last** using [`ShooterTuningTeleOp`](file:///C:/Users/lokan/Documents/GitHub/BIOBUZZ14363/TeamCode/src/main/java/opMode/ShooterTuningTeleOp.java) and the **FTC Dashboard** live tuning panel:

```
  ┌─────────────────────────────────────────────────────────────────┐
  │ STEP 1: Closed-Loop Motor Velocity Tuning (kV -> kS -> kP -> kD) │
  └─────────────────────────────────┬───────────────────────────────┘
                                    │
                                    ▼
  ┌─────────────────────────────────────────────────────────────────┐
  │ STEP 2: Physical Geometry Setup (Heights, Angle, Wheel Size)    │
  └─────────────────────────────────┬───────────────────────────────┘
                                    │
                                    ▼
  ┌─────────────────────────────────────────────────────────────────┐
  │ STEP 3: Mid-Range Efficiency Calibration (LAUNCH_EFFICIENCY)    │
  └─────────────────────────────────┬───────────────────────────────┘
                                    │
                                    ▼
  ┌─────────────────────────────────────────────────────────────────┐
  │ STEP 4: Aerodynamic & Spin Tuning (MAGNUS_LIFT_FACTOR & DRAG)   │
  └─────────────────────────────────┬───────────────────────────────┘
                                    │
                                    ▼
  ┌─────────────────────────────────────────────────────────────────┐
  │ STEP 5: Final Scale & Offset Fine-Tuning (MULTIPLIER & OFFSET) │
  └─────────────────────────────────────────────────────────────────┘
```

### Phase 1: Closed-Loop Motor Velocity Tuning (FIRST)
*Class: `TurretShooterSubsystem`*

> **Goal:** Ensure the dual flywheel motors reach and hold target RPM rapidly and stably before tuning projectile physics.

1. **`kV` (Velocity Feedforward Multiplier) — EDIT FIRST**:
   * Set `kP = 0`, `kI = 0`, `kD = 0`, `kS = 0`.
   * Command a fixed target speed (e.g. 4700 RPM).
   * Increase `kV` until measured RPM matches target RPM at steady state (`kV ≈ 0.000275`).
2. **`kS` (Static Friction Offset)**:
   * Increase `kS` slightly (`0.01`–`0.02`) so the wheel overcomes static cogging torque immediately upon spinning up.
3. **`kP` (Proportional Gain)**:
   * Increase `kP` (`0.0002`–`0.0008`) to minimize spin-up time and recover quickly when game pieces pass through the wheel.
4. **`kD` (Derivative Gain)**:
   * Add small `kD` (`0.00001`–`0.00005`) to dampen overshoot during spin-up.
5. **`kI` & `maxI` (Integral Gain & Anti-Windup)**:
   * Set small `kI` (`0.00005`) with `maxI` (`0.05`) to eliminate tiny steady-state RPM errors.

---

### Phase 2: Physical Geometry Measurements (SECOND)
*Class: `BallisticsConfig`*

> **Goal:** Input exact physical dimensions into the physics model.

1. **`TARGET_HEIGHT_IN`**: Measure height from tile floor to HIVE goal opening center ($36.0\text{ in}$).
2. **`LAUNCH_HEIGHT_IN`**: Measure height from tile floor to flywheel release point ($10.0\text{ in}$).
3. **`LAUNCH_ANGLE_DEG`**: Measure fixed hood exit angle above horizontal ($45.0^\circ$).
4. **`WHEEL_CIRCUMFERENCE_IN`**: Calculate outer circumference of compliant flywheel ($\pi \times \text{diameter} \approx 8.639\text{ in}$).
5. **`ENCODER_TICKS_PER_REV`**: Set encoder CPR ($28.0$ for goBILDA 6000 RPM motor).

---

### Phase 3: Mid-Range Efficiency Calibration (THIRD)
*Class: `BallisticsConfig`*

> **Goal:** Calibrate energy transfer efficiency at a baseline mid-field distance.

1. Place the robot at a known mid-range distance ($60.0\text{ inches}$).
2. Run `ShooterTuningTeleOp` and trigger a test shot.
3. Adjust **`LAUNCH_EFFICIENCY`** (Default: `0.50` / 50%) until shots land dead center inside the goal bucket:
   * **Shots SHORT**: Decrease `LAUNCH_EFFICIENCY` (e.g., `0.45` $\rightarrow$ increases required flywheel RPM).
   * **Shots LONG**: Increase `LAUNCH_EFFICIENCY` (e.g., `0.55` $\rightarrow$ decreases required flywheel RPM).

---

### Phase 4: Aerodynamic Drag & Spin Lift Calibration (FOURTH)
*Class: `BallisticsConfig`*

> **Goal:** Correct for Magnus spin lift/downforce and air resistance across short and long ranges.

1. Move robot to short range ($36.0\text{ in}$) and long range ($84.0\text{ in} - 108.0\text{ in}$).
2. **`MAGNUS_LIFT_FACTOR` (Spin Effect)**:
   * **If long shots float / overshoot high** (backspin lift): Lower `MAGNUS_LIFT_FACTOR` ($< 1.00$, e.g., `0.85`–`0.92`).
   * **If long shots dive / drop early** (frontspin downforce): Increase `MAGNUS_LIFT_FACTOR` ($> 1.00$, e.g., `1.10`–`1.15`).
3. **`DRAG_COMPENSATION_FACTOR` (Air Resistance)**:
   * Increase `DRAG_COMPENSATION_FACTOR` ($1.02$–$1.10$) if long-range shots drop short due to air resistance.

---

### Phase 5: Empirical Scale & Offset Fine-Tuning (LAST)
*Class: `BallisticsConfig`*

> **Goal:** Apply final empirical scale corrections across all distances.

1. Test shots across all distance intervals (36", 60", 84", 108").
2. **`TUNING_RPM_MULTIPLIER`**: Adjust multiplier (e.g., `1.02` for +2% global boost) to scale the entire curve.
3. **`TUNING_RPM_OFFSET`**: Adjust additive offset (e.g., `+50.0` RPM) to fine-tune short-range baseline.

---

## 9. Shooter / Outtake Velocity Config

| Parameter | Value | Specification / Description |
| --- | --- | --- |
| Motor Model | 2x goBILDA Yellow Jacket 6000 RPM (SKU 5202-0002-0051) | Dual flywheel motors on opposite ends of shared shaft |
| Synchronization | FTCLib `MotorGroup` (`shooterMotorGroup`) | Both motors joined into unified motor cluster for zero time skew & vibration elimination |
| Encoder Resolution | 28.0 CPR | Ticks per revolution at output shaft |
| Max Motor Speed | 6000.0 RPM / 3500.0 Ticks/sec max | Rated maximum motor velocity |
| Short Range Velocity | 2193.33 Ticks/sec (~4700 RPM) | Standard target velocity for close outtake shots |
| Long Range Velocity | 2800.0 Ticks/sec (~6000 RPM) | Standard target velocity for long outtake shots |
| Target RPM Tolerance | ±50.0 RPM | Allowable error range for `AT_SPEED` state classification |
| Proportional Gain (`kP`) | `0.0004` | Flywheel velocity PID proportional term |
| Integral Gain (`kI`) | `0.00005` | Flywheel velocity PID integral term |
| Derivative Gain (`kD`) | `0.00002` | Flywheel velocity PID derivative term |
| Anti-Windup Limit (`maxI`) | `0.05` | Integral term clamping limit |
| Static Friction (`kS`) | `0.015` | Feedforward static friction offset |
| Velocity Constant (`kV`) | `0.000275` | Feedforward velocity multiplier |

---

## 10. Drive Configuration

| Parameter | Configuration Value | Details |
| --- | --- | --- |
| Drivetrain Type | Mecanum Drivetrain | 4 independent Mecanum wheels for omnidirectional translation |
| Drivetrain Motors | goBILDA Yellow Jacket 425 RPM (`DcMotorEx`) | `leftFront` (REVERSE), `leftRear` (REVERSE), `rightFront` (FORWARD), `rightRear` (FORWARD) |
| Brake Mode | `DcMotor.ZeroPowerBehavior.BRAKE` | Motors set to `BRAKE` when zero power is applied |
| Active Anti-Push Brake | `ACTIVE_BRAKE_DEFAULT = true` | Actively applies counter-drive power when joysticks are idle if pushed beyond `BRAKE_DEADZONE` (`0.15"`) |
| Steering Vector Trim | `STEER_TRIM_DEG = 7.0` | Automatically rotates translation vector by 7.0° so pushing stick straight moves 100% straight |
| Motor Power Scalars | `LEFT_FRONT_SCALAR`, `RIGHT_FRONT_SCALAR`, `LEFT_REAR_SCALAR`, `RIGHT_REAR_SCALAR` = `1.0` | `@Configurable` per-wheel power multipliers for build tolerance compensation |
| Localizer Hardware | GoBilda Pinpoint Driver (`"pinpoint"`) | Hardware odometry localizer with 2-wheel 4-bar odometry pods |
| Pinpoint Pod Offsets | X-Pod = +7.34 in, Y-Pod = +2.64 in | Physical pod offset coordinates relative to robot center |
| Pod Encoder Direction | `FORWARD` (X-Pod & Y-Pod) | Encoder rotation orientation |
| Motion Engine | Pedro Pathing 3.0.2 | Motion algorithm using `Follower`, `Mecanum`, and `Foresight` |

---

## 11. Library / Dependency Versions

| Library / Framework | Dependency Group & Artifact | Version | Notes |
| --- | --- | --- | --- |
| FTC SDK | `org.firstinspires.ftc:*` | `12.0.0` | Official FIRST Tech Challenge SDK |
| FTCLib Core | `org.ftclib.ftclib:core` | `2.1.1` | Command-based framework for FTC |
| Pedro Pathing Core | `com.pedropathing:core` | `3.0.2` | Advanced pathing & motion algorithm |
| AndroidX AppCompat | `androidx.appcompat:appcompat` | `1.2.0` | Android UI compatibility library |
| Android Gradle Plugin | `com.android.application` | `8.13.2` | AGP build system engine |

---

## 12. Hardware Summary Table

| Device Name (HardwareMap Config) | Device Type / Class | Subsystem / Function |
| --- | --- | --- |
| `"leftFront"` | `DcMotorEx` (goBILDA 425 RPM) | `DriveSubsystem` — Drivetrain Front Left |
| `"leftRear"` | `DcMotorEx` (goBILDA 425 RPM) | `DriveSubsystem` — Drivetrain Rear Left |
| `"rightFront"` | `DcMotorEx` (goBILDA 425 RPM) | `DriveSubsystem` — Drivetrain Front Right |
| `"rightRear"` | `DcMotorEx` (goBILDA 425 RPM) | `DriveSubsystem` — Drivetrain Rear Right |
| `"pinpoint"` | `GoBildaPinpointDriver` | `DriveSubsystem` — GoBilda Pinpoint Odometry Localizer |
| `"intakeMotor"` | `DcMotorEx` (goBILDA 1100 RPM) | `IntakeSubsystem` — Intake Motor |
| `"transferMotor"` | `DcMotorEx` (goBILDA 1150 RPM) | `TransferSubsystem` & `IntakeSubsystem` — Transfer Mechanism |
| `"shooterMotor1"` / `"shooterMotor"` | `DcMotorEx` (goBILDA 6000 RPM) | `TurretShooterSubsystem` — Dual Flywheel Primary Shooter Motor |
| `"shooterMotor2"` | `DcMotorEx` (goBILDA 6000 RPM) | `TurretShooterSubsystem` — Dual Flywheel Secondary Shooter Motor |
| `"turretServo"` | `Servo` (Axon MAX Mark 2) | `TurretSubsystem` — Rotating Turret Mechanism |
| `"flowerServo"` | `Servo` | `FlowerSubsystem` — Flower Servo Mechanism (0° <-> 90°) |

---

## 13. Branch Structure

- **`comp 2`** (**Main Active Branch**): Primary competition branch created for **League Meet 2**. It branches directly off `comp 1` and builds upon its existing features with refactored high-speed field-centric drive, 7° steering vector trim, FTCLib `MotorGroup` dual-motor flywheel synchronization, 3-element autonomous routine (`twoTiptwoFlowerRed`), and streamlined single-perspective TeleOp.
- **`comp 1`**: Baseline competition codebase used for **League Meet 1**. Serves as the foundation branch from which `comp 2` originated.
- **`master`**: Production release branch.
- **`odod-turret-detached`**: Development branch combining Pinpoint odometry localizer, turret subsystem tracking, and detached architecture.
- **`moving-turret`**: Feature branch for dynamic on-the-fly turret goal tracking while driving.
- **`straight-transfer`**: Subsystem branch for the straight-line single-motor transfer mechanism.
- **`detached`**: Experimental branch isolating turret and vision subsystems from drivetrain dependencies.

---

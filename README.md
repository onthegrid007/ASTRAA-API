# ASTRAA API

Single-header WPILib C++ client for ASTRAA protocol 1.0.0
Copyright (c) 2026, Peter Ferranti. BSD 3-Clause License (see LICENSE).

Copy ASTRAA.hpp into the robot project's include folder. Use a C++20 WPILib
robot project with the standard frc geometry and networktables headers.
No server sources, web credentials or additional submodules are needed.

~~~cpp
#include "ASTRAA.hpp"

// Use ServerUUID from astraa.config
ASTRAA::Client vision{12345};

// Inside Periodic
if (auto pose = vision.getRobotPose2d()) {
    const auto x = pose->X();
    const auto heading = pose->Rotation();
}
~~~

Keep one client alive per server. getRobotPose() returns the full estimate
with frc::Pose3d pose, typed velocity and reliability information.
Check hasEstimate, reliable and age before relying on it. getRobotPose2d()
filters unreliable or stale estimates. getCamera() returns a robotToCamera
transform. Field axes are +X forward, +Y left and +Z up.

## Drivetrain

See [Drivetrain.cpp](examples/Drivetrain.cpp). Keep your existing estimator and
update it once per loop. If your drivetrain already calls Update, insert just
the vision portion afterwards. Use one cursor per estimator. Only accepted
vision observations belong in AddVisionMeasurement, not the propagated pose.
The example assumes standard WPILib FPGA time. With a custom estimator clock,
pass that clock's current time to captureTimestamp instead. Neither server
uptime nor a raw Network Table timestamp is the robot capture time.

The estimated age includes server processing and Network Table delay, not
necessarily sensor exposure or USB buffering. Use the same field origin and
calibrate your own noise parameters. The quality gates are examples, not
measured covariance. Never add old measurements again during a dropout.

## Discovery and controls

```cpp
auto cameras = vision.cameraNames();
auto pipelines = vision.pipelineNames();        // Saved files
auto loaded = vision.loadedPipelineNames();     // Already loaded detectors
auto profiles = vision.optimizationNames();
auto tags = vision.visibleTags();                // Family:ID

// Examples for an actual connected camera and existing configuration:
vision.setCameraPipeline("front", "robotics");
vision.setLimitFPS("front", 15);
vision.useInGlobalPoseEstimate("front", true);
vision.setCameraPose("front", frc::Transform3d{
    frc::Translation3d{units::meter_t{0.3}, units::meter_t{0}, units::meter_t{0.4}},
    frc::Rotation3d{}});
vision.setTargetTagFlashIntervalMS("robotics", 100);
```

Pipeline settings can be edited when the detector is loaded. Selecting a saved
pipeline loads it through the server's existing camera logic.
`getCamera()` gives the camera's configured position/rotation relative to the
robot, not its field pose. `getCameraFieldPose()` gives a recent independent
field-space measurement if that camera participates in localization.
`getTag(family,id)` returns a recent detection in the existing tag table.
Its legacy relativePosition is a display value, not a standardized position
in meters (USB and DAI may use different units). Same-ID tags from different
families are distinct. The merged tag table reports one latest observation
per family and ID; it is not a per-camera detection history.

## Calibration

```cpp
// The reference camera's configured pose anchors the robot coordinate frame.
vision.startCalibration(ASTRAA::CalibrationMode::Automatic, "", "front");

// Calibrate one camera relative to an already measured reference:
vision.startCalibration(ASTRAA::CalibrationMode::Reference, "left", "front");

// Or anchor using a measured field pose; keep robot at that pose for anchoring:
vision.startCalibration(ASTRAA::CalibrationMode::KnownPose, "", "front",
                        frc::Pose3d{
                            frc::Translation3d{units::meter_t{2}, units::meter_t{3}, units::meter_t{0}},
                            frc::Rotation3d{units::degree_t{0}, units::degree_t{0}, units::degree_t{90}}});

auto status = vision.getCalibrationStatus();
auto samples = vision.calibrationSamples("front");
// vision.cancelCalibration();
// vision.revertCalibration();
```

These are separate examples, not commands to run consecutively during one
calibration. Intrinsics remain manually triggered via `calibrateIntrinsics()`.
Calibration saves successful extrinsics automatically; revert restores the
previous saved poses. Flat-ground driving alone cannot recover the arbitrary
robot origin/yaw from visual observations; supply a known reference or measured
robot field pose. The existing solver determines when enough samples were
collected.

All command methods return whether local NT writes succeeded, NOT whether the
server accepted or completed the operation. Use status entries and readback.
Do not issue overlapping multi-entry commands (calibration start, optimization
manual apply, target selection); NT topics are asynchronous and each command
should be issued only on demand. The existing Glass controls remain available.
Use one controlling client at a time.

## Protocol

The five roots remain `ASTRAA-GLOBALS-TABLE#UUID`,
`ASTRAA-CAMERA-TABLE#UUID`, `ASTRAA-PIPELINE-TABLE#UUID`,
`ASTRAA-POSE-TABLE#UUID` and `ASTRAA-TAG-TABLE#UUID`.
ASTRAA::Protocol contains the major, minor and patch constants. The client
checks the major and packet size before decoding. Breaking layout changes need
a new major. Additive topics use a minor bump and fixes use patch. Use matching
release tags such as v1.0.0 when publishing the API. The server build version
is independent. serverVersion() reads the advertised protocol string.


| Table | Topic | Meaning |
|---|---|---|
| Globals | apiVersion | Protocol major, 1 |
| Globals | apiVersionMinor / apiVersionPatch | Numeric minor and patch |
| Globals | apiVersionString | 1.0.0 |
| Globals | serverHeartbeatMS | Changing ADVClock process-relative timestamp |
| Globals | cameraNames | Connected camera names |
| Globals | pipelineNames / loadedPipelineNames | Saved / instantiated pipeline names |
| Globals | optimizationNames | Existing optimization profiles |
| Globals | visibleTagKeys | Current family:ID keys |
| Pose | poseSnapshot | Atomic numeric pose packet, schema below |
| Pose | visionMeasurement | New accepted vision-only packet, before IMU propagation |
| Pose | contributingCameras / contributingTags | Current visual contributors, separate diagnostic topics |
| Pose | imuCamera | Selected IMU camera |
| Pose | timestampMS / lastVisionTimestampMS | Explicitly millisecond timestamps |
| Pose | calibrationCommandStatus | Accepted or Rejected (not completion) |
| Camera/name | fieldPoseSnapshot | Atomic visual field pose for this camera |
| Camera/name | type | USBCAM or DAICAM |
| Camera/name | pipelineStatus / optimizationStatus | Existing switch command result |
| Tag/family/id | visible / tagSnapshot | Current detection and atomic display packet |

Arrays in order:
- poseSnapshot (26): version, sequence, hasEstimate, reliable, source
  (0 none,1 vision,2 vision+imu,3 imu,4 prediction,5 calibrating),
  timestampMS, lastVisionTimestampMS, poseAgeMS, visionAgeMS,
  x,y,z,roll,pitch,yaw,qw,qx,qy,qz,vx,vy,vz,uncertaintyM,uncertaintyDeg,
  cameraCount,tagCount.
- visionMeasurement (20): version,sessionHigh,sessionLow,sequence,timestampMS,
  ageMSAtPublication,x,y,z,roll,pitch,yaw,qw,qx,qy,qz,uncertaintyM,uncertaintyDeg,
  cameraCount,tagCount. An empty array indicates unavailable/expired.
- fieldPoseSnapshot (14): version,timestampMS,ageMS,x,y,z,roll,pitch,yaw,
  qw,qx,qy,qz,tagCount.
- tagSnapshot (22): version,timestampMS,accuracy,hamming,poseValid,poseError,
  relativeX,relativeY,relativeZ,approxRoll,approxPitch,approxYaw,centerX,centerY,
  perimeterX0,perimeterY0,...,perimeterX3,perimeterY3.

An empty fieldPoseSnapshot or tagSnapshot means unavailable. Individual legacy
topics and contributor lists are asynchronous diagnostics, not atomic with the
pose packet. Discovery and status topics are server-owned by convention;
NetworkTables itself does not enforce application-level read-only permission.

Use the table accessors for the existing detector parameters, crosshair
coordinates, optimization snapshots (configured/effective/best) and status
fields if more direct control is needed. No robot-side repository or
dependency modifications are required beyond adding the header.

## Mesh and SDK selection

The header selects wpi/nt and wpi/math when both are available. Define
ASTRAA_USE_2026_SDK before including it to force the official 2026 layout.
The drivetrain example takes a Rotation2d and four module positions in
FL, FR, RL, RR order. No IMU manufacturer library is required.

getRobotPose() reads the selected node's global output; check meshStatus(),
coordinator(), reliability and age. getNewVisionMeasurement() remains **local
vision only**. Do not feed predicted poses back to an odometry estimator.
When telemetry is disabled, heartbeat-gated getters are unavailable; sendRobotMotion
and raw table writes still work with a known server ID and camera name.

## Field heading

Enable UseExternalHeading on the server to accept one finite heading in
degrees per update, counterclockwise from field +X. Keep the sensor or
pose estimator aligned with the field. This is separate from the optional
robotMotion packet. Use one publisher and one source of heading.

~~~cpp
vision.sendHeading(GetPoseEstimate().Rotation().Degrees().value());
~~~

## Crosshair offsets

~~~cpp
auto nearest = vision.getCrosshairOffset("Front", "180", "Center");
auto target = vision.getCrosshairOffset("Front", "180", "Center", "TAG36H11", 4);
if (target) {
    const double right = target->dx;
    const double down = target->dy;
}
~~~

The server sends matching tag centers and resolved crosshair points in a
single aimSnapshot. The client computes tag minus crosshair in displayed
pixels. Omitting the ID selects the nearest center, optionally within one
family. Supply both family and ID for exact selection. A disabled detector,
wrong pipeline, missing crosshair, stale publication or no match returns
an empty optional. The default 250 ms age checks NT publication, not camera
exposure. Use a fresh heartbeat and account for transport and frame latency
before using a measurement to drive actuators. Hidden crosshairs still work.

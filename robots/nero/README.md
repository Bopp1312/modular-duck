# Nero

Nero is a two-wheel balancing robot with one DYNAMIXEL XL430 per wheel.
The first task is to stay upright at rest, then follow two continuous commands simultaneously.

| Command in policy order | Unit | Positive direction |
| --- | --- | --- |
| `vx` | m/s | Forward along the robot's heading on the ground |
| `yaw_rate` | rad/s | Left turn about vertical +Z |

Both commands are rates. Holding a turn command should produce a sustained turn.
At zero commands the controller still moves the wheels to catch a fall.

## Mechanical draft

[robot.urdf](robot.urdf) is a kinematic sketch for checking the layout. The
`base_link` origin sits halfway between the wheel centers. +Y points left and
+Z points up when upright. Both joint axes use +Y, so positive wheel rotation
means forward rolling on either side. Map the mirrored motor signs separately.

For this sketch the electronics face points forward. Both wheels have a confirmed
**67 mm diameter** (0.0335 m radius) and **17 mm width**. Estimated wheel center spacing is **120–125 mm**.
The URDF uses the midpoint, 122.5 mm (±61.25 mm from the centerline).
The plastic plate is 150 mm tall and 100 mm wide. Thickness is estimated at 5 mm.
The plastic type and density are unknown. Weigh the finished plate to account for
mounting holes and any infill.

Nero uses a Raspberry Pi 5 and a battery pack built from multiple 18650 cells.
The URDF models each as a single box with provisional dimensions and placement.
Record the finished pack’s mass and center of mass relative to the wheel axle
for the balance model.

Before training, replace the placeholders with CAD dimensions and measure the axle offset, assembled
chassis mass, center of mass relative to the axle, inertia tensor, wheel masses and
inertias, and IMU mounting transform. Include the fixed servo housings in the chassis.
The URDF omits inertial elements until those data are available. Do not use automatic
mass estimates from these boxes to tune balance.

### Check the draft locally

Run the geometry checks from the repository root with Python 3. No hardware or
simulator is required.

```bash
python3 robots/nero/test_urdf.py
```

These checks cover the wheel joints, dimensions and clearance of the simplified
component boxes. They cannot validate the physical robot or its balance dynamics.

## Proposed training task

Start with a floating body and a ground plane. Train balance at zero command
from small pitch disturbances, then add smooth speed ramps, turns in place and
combined arcs. Include stops and direction changes. Evaluate on held-out command
sequences using time upright, forward speed error, yaw rate error and drift at rest.
Measure speed at the axle midpoint projected onto the horizontal heading.

For a first velocity-control experiment, use body gyro (3), projected gravity (3),
left and right wheel rates (2), previous actions (2) and commands (2). These 12
inputs omit accumulated wheel angles. The two outputs would be left and right
wheel speed requests in rad/s.

ROBOTIS documents velocity control (mode 1) for the
[XL430-W250-T](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/).
Confirm the suffix on Nero’s units and verify the configured operating mode before
testing. The driver must map wheel speeds to each motor’s signed command units.

For wheel radius r and track width b, the no-slip reference at steady speed is
`left = (vx - yaw_rate * b/2) / r` and `right = (vx + yaw_rate * b/2) / r` in rad/s.
Use this to check signs. Balancing requires additional wheel motion.

## Integration status

The current [profile](../../duck-control/src/profile.rs) builds home-relative
position targets and the [I/O interface](../../duck-control/src/io.rs) writes angles.
Nero needs a wheel-specific observation and action path before velocity policies
can run. The four-joint example describes a separate position-control exercise.

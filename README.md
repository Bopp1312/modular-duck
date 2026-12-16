# Modular Duck

**Build a robot with a different body and reuse Microduck’s control software.**

Modular Duck is a fork of [Pollen Robotics’ Microduck](https://github.com/pollen-robotics/microduck).
Our first demonstrator is [Nero](robots/nero/README.md), a two-wheel robot designed
to balance while tracking forward speed and yaw rate. Its [draft URDF](robots/nero/robot.urdf)
shows the mechanical layout. Wheel control and training are planned work.

Start with a **URDF** describing the links, joints and geometry of your robot.
For position-controlled robots, use the same joint names in a **TOML profile** to tell the Rust control library
which motors to address and how to map sensor readings and policy outputs.
Today you carry those names and limits over manually.

[Design your robot](docs/robot/onboard-custom-robot.md) · [Example profile](deploy/profiles/four-joint.example.toml) · [Docs](docs/README.md) · [Contribute](CONTRIBUTING.md)

## What changes in this fork?

| | Microduck reference robot | Modular Duck additions |
|---|---|---|
| Body | 15 actuators in a fixed layout | Choose the actuator count in Rust and map the joints in TOML |
| Policy | The original policy takes 61 inputs and returns 14 actions | Derive input and action counts from the profile |
| Joint order | Built into the robot model | List joints in training order, even when the hardware order differs |
| Testing | Run the duck in MuJoCo | Exercise other joint counts with fake hardware and a simulator connection |
| Deployment | The existing daemon runs Microduck | Custom bodies work at the library level today |

**Can I run my own robot yet?** You can validate a profile and use it in Rust.
The shipped `robotd` still runs the Microduck layout. A custom robot needs its own
training task, hardware drivers and daemon integration. See the
[control library design](docs/design/robotd-design.md#library-support-for-other-morphologies)
for the exact boundary.

## Try a four-joint robot profile

This separate example exercises position control with four joints.

With the [build prerequisites](CONTRIBUTING.md#building-and-testing) installed,
run this from the repository root. It reads a local file without opening a motor bus.

```bash
cargo run -p duck-control --example check-profile -- deploy/profiles/four-joint.example.toml
```

```text
four-joint-example: 4 joints, 21 observations, 4 actions
```

Try swapping two names in a copy of the example’s `policy.joints` list. The counts
stay the same, but the two policy outputs now drive different joints. That’s why the
training environment and the runtime need to agree on ordering as well as dimensions.

## Take a design from CAD to control

1. **Model the body.** Follow the [custom robot guide](docs/robot/onboard-custom-robot.md)
   to export a URDF from CAD and build a MuJoCo model from it. The guide uses a proposed Raspberry Pi 5,
   U2D2 and four Dynamixel XL430s as a worked example.
2. **Define the policy inputs and outputs.** Copy the [example profile](deploy/profiles/four-joint.example.toml)
   and [check the mapping](docs/robot/onboard-custom-robot.md#5-write-the-robot-profile-and-check-the-mapping).
   The example angles and IDs are placeholders.
3. **Train and compare.** Adapt the separate [microduck_rl](https://github.com/pollen-robotics/microduck_rl)
   training code for your model, then [compare exported ONNX actions](docs/robot/onboard-custom-robot.md#7-export-and-validate-the-policy)
   with the training actor.
4. **Plan hardware integration.** Review the [remaining deployment work](docs/robot/onboard-custom-robot.md#9-integrate-rehearse-and-deploy--pending-implementation)
   before connecting a custom body.

## Microduck reference robot

The original robot remains the working example for the complete stack. The videos
and operating guides below cover Microduck hardware.

<details>
<summary>Watch the original Microduck walk, roll, pick things up and recover from a fall</summary>

<table>
<tr>
<td width="50%">
  <video src="https://github.com/user-attachments/assets/356a6011-8e0d-4b28-bda9-da78646583a3" controls width="100%"></video>
</td>
<td width="50%">
  <video src="https://github.com/user-attachments/assets/abfbf250-1b1c-42cb-8430-00267e2b148a" controls width="100%"></video>

</td>
</tr>
<tr>
<td><b>It walks.</b> Pick up a gamepad and drive.</td>
<td><b>It rolls.</b> Put wheels on, ask for roller mode, and it loads the other brain.</td>
</tr>
<tr>
<td width="50%">
  <video src="https://github.com/user-attachments/assets/7e70c1da-e120-428f-ae0b-f4de62f25984" controls width="100%"></video>
</td>
<td width="50%">
  <video src="https://github.com/user-attachments/assets/3eef63a5-6f84-47cf-90de-e717e6d7f8f0" controls width="100%"></video>
</td>
</tr>
<tr>
<td><b>It picks things up.</b> Beak to the floor, one button.</td>
<td><b>It gets back up.</b> Knock it over and it stands itself up.</td>
</tr>
</table>

It also sits, kicks a ball, rolls forward on command, and quacks in a voice that is its own.

</details>

### Operate Microduck

| | |
|---|---|
| [Cheat sheet](docs/robot/cheatsheet.md) | Every `robotctl` command: drive, configure, voice, chorale, theremin, wifi, updates, logs. Start here. |
| [Gamepad](docs/robot/cheatsheet.md#gamepad-configd) | The full button mapping, and pairing a pad — [once per pad](docs/robot/pair-a-gamepad.md), plus what to do when it will not bond. |
| [`duckctl`](docs/robot/duckctl.md) | The robot from a laptop over Bluetooth, with no network and no ssh. |
| [Updates](docs/robot/cheatsheet.md#updates-updaterd) | Install, roll back, pin. Every update is verified, health-gated and reversible. |

### Develop on Microduck

| | |
|---|---|
| [microduck_rl](https://github.com/pollen-robotics/microduck_rl) | Where the policies come from: MuJoCo, PPO, domain randomisation, and the ONNX export this repo loads. |
| [How it works](docs/design/architecture.md) | The whole system on one page — the daemons, the bus, how an update reaches a robot — then a page per part. |
| [Set up a dev board](docs/robot/install-dev.md) | From a blank board to a robot that takes branch builds. |
| [Dev cheat sheet](docs/robot/cheatsheet-dev.md) | Branch builds, release candidates, driving from a laptop, and the restart traps after an update. |
| [Push your branch](docs/robot/dev-push.md) | Build on your machine, install over ssh, about a minute. |
| [The simulated duck](docs/robot/simulation.md) | No robot on the desk? `scripts/duck-sim` runs the real daemons against a body in MuJoCo — one duck in a window, or four as machines you log into. |
| [Onboard a custom robot](docs/robot/onboard-custom-robot.md) | CAD to a MuJoCo model, training task and ONNX policy, with a Pi 5/four-XL430 example and the remaining integration work. |
| [CONTRIBUTING.md](CONTRIBUTING.md) | Building, testing, layout, conventions, releasing. |
| [Docs index](docs/README.md) | Everything, including the design pages and the open problems. |

### Under the hood

Rust, no framework, one workspace. `robotd` owns the control loop and the motor bus; `updaterd`
installs signed releases and rolls them back when a robot comes up unhealthy; `configd` owns wifi
and identity; `btd` is the Bluetooth path a phone uses; `padd` reads the gamepad; `mediad` streams
the camera over WebRTC; `tofd` serves the depth sensor. They talk over one JSON-RPC contract on
Unix sockets, and every client — the app, the console, the gamepad, your script — sends exactly the
same calls.

The interesting decisions are written down: [`docs/design/`](docs/design/) is why things are the
way they are, and [`docs/project/`](docs/project/) is what has gone wrong and what would close it.

## Credits and license

Modular Duck builds on [Microduck](https://github.com/pollen-robotics/microduck)
by Pollen Robotics and its contributors. The code is distributed under the
[Apache License 2.0](LICENSE).

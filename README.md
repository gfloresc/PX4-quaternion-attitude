<div align="center">

# PX4 with Lipschitz Quaternion Attitude Control

PX4 v1.17.0 plus the attitude controller of *Fast Without Chattering: Lipschitz Quaternion Feedback for
Exponential Attitude Regulation and Tracking Under Disturbances* (G. Flores and J. Torres, under review).

<a href="https://youtu.be/No3JCPQHRS4"><img src="https://raw.githubusercontent.com/gfloresc/quaternion-attitude-sitl/main/docs/media/video_thumbnail.jpg" width="720" alt="Watch the video"></a>

**[Video](https://youtu.be/No3JCPQHRS4)** &nbsp;·&nbsp;
**[Simulations, results and instructions](https://github.com/gfloresc/quaternion-attitude-sitl)** &nbsp;·&nbsp;
**[Guide for a real vehicle](https://github.com/gfloresc/quaternion-attitude-sitl/blob/main/docs/HARDWARE.md)**

</div>

```bash
git clone --recursive https://github.com/gfloresc/PX4-quaternion-attitude.git
cd PX4-quaternion-attitude
make px4_sitl gz_x500                  # simulation, with QGroundControl open
# in the PX4 console:  commander takeoff  ->  param set MC_ATT_CTRL_SEL 1
make px4_fmu-v6x_quatatt               # firmware for the Pixhawk 6X (px4_fmu-v6c_quatatt for the 6C)
```

| `MC_ATT_CTRL_SEL` | Attitude controller | Code |
|:---:|---|---|
| 0 | PX4 attitude and rate loops (default) | `src/modules/mc_att_control`, `mc_rate_control` |
| **1** | **Lipschitz quaternion feedback (proposed)** | [`src/modules/mc_quat_lipschitz_att`](src/modules/mc_quat_lipschitz_att) |
| 2 | Quaternion PD | [`src/modules/mc_quat_pd_att`](src/modules/mc_quat_pd_att) |
| 3 | Fixed-time sliding mode, for simulation only | [`src/modules/mc_quat_ftsmc_att`](src/modules/mc_quat_ftsmc_att) |

The control laws are in [`src/lib/quat_attitude_control`](src/lib/quat_attitude_control).

> [!WARNING]
> Validated in simulation. The firmware compiles for the Pixhawk 6X and 6C but has not been flown on a real vehicle.
> The default parameters are those of the simulated x500: read the guide before flying another one.

This repository starts from an unmodified snapshot of [PX4 v1.17.0](https://github.com/PX4/PX4-Autopilot/tree/v1.17.0),
without its history. It is not an official PX4 release. The original README follows.

---

# PX4 Drone Autopilot

[![Releases](https://img.shields.io/github/release/PX4/PX4-Autopilot.svg)](https://github.com/PX4/PX4-Autopilot/releases) [![DOI](https://zenodo.org/badge/22634/PX4/PX4-Autopilot.svg)](https://zenodo.org/badge/latestdoi/22634/PX4/PX4-Autopilot)

[![Build Targets](https://github.com/PX4/PX4-Autopilot/actions/workflows/build_all_targets.yml/badge.svg?branch=main)](https://github.com/PX4/PX4-Autopilot/actions/workflows/build_all_targets.yml) [![SITL Tests](https://github.com/PX4/PX4-Autopilot/workflows/SITL%20Tests/badge.svg?branch=master)](https://github.com/PX4/PX4-Autopilot/actions?query=workflow%3A%22SITL+Tests%22)

[![Discord Shield](https://discordapp.com/api/guilds/1022170275984457759/widget.png?style=shield)](https://discord.gg/dronecode)

This repository holds the [PX4](http://px4.io) flight control solution for drones, with the main applications located in the [src/modules](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules) directory. It also contains the PX4 Drone Middleware Platform, which provides drivers and middleware to run drones.

PX4 is highly portable, OS-independent and supports Linux, NuttX and MacOS out of the box.

* Official Website: http://px4.io (License: BSD 3-clause, [LICENSE](https://github.com/PX4/PX4-Autopilot/blob/main/LICENSE))
* [Supported airframes](https://docs.px4.io/main/en/airframes/airframe_reference.html) ([portfolio](https://px4.io/ecosystem/commercial-systems/)):
  * [Multicopters](https://docs.px4.io/main/en/frames_multicopter/)
  * [Fixed wing](https://docs.px4.io/main/en/frames_plane/)
  * [VTOL](https://docs.px4.io/main/en/frames_vtol/)
  * [Autogyro](https://docs.px4.io/main/en/frames_autogyro/)
  * [Rover](https://docs.px4.io/main/en/frames_rover/)
  * many more experimental types (Blimps, Boats, Submarines, High Altitude Balloons, Spacecraft, etc)
* Releases: [Downloads](https://github.com/PX4/PX4-Autopilot/releases)

## Releases

Release notes and supporting information for PX4 releases can be found on the [Developer Guide](https://docs.px4.io/main/en/releases/).

## Building a PX4 based drone, rover, boat or robot

The [PX4 User Guide](https://docs.px4.io/main/en/) explains how to assemble [supported vehicles](https://docs.px4.io/main/en/airframes/airframe_reference.html) and fly drones with PX4. See the [forum and chat](https://docs.px4.io/main/en/#getting-help) if you need help!


## Changing Code and Contributing

This [Developer Guide](https://docs.px4.io/main/en/development/development.html) is for software developers who want to modify the flight stack and middleware (e.g. to add new flight modes), hardware integrators who want to support new flight controller boards and peripherals, and anyone who wants to get PX4 working on a new (unsupported) airframe/vehicle.

Developers should read the [Guide for Contributions](https://docs.px4.io/main/en/contribute/).
See the [forum and chat](https://docs.px4.io/main/en/#getting-help) if you need help!


## Weekly Dev Call

The PX4 Dev Team syncs up on a [weekly dev call](https://docs.px4.io/main/en/contribute/).

> **Note** The dev call is open to all interested developers (not just the core dev team). This is a great opportunity to meet the team and contribute to the ongoing development of the platform. It includes a QA session for newcomers. All regular calls are listed in the [Dronecode calendar](https://www.dronecode.org/calendar/).


## Maintenance Team

See the latest list of maintainers on [MAINTAINERS](MAINTAINERS.md) file at the root of the project.

For the latest stats on contributors please see the latest stats for the Dronecode ecosystem in our project dashboard under [LFX Insights](https://insights.lfx.linuxfoundation.org/foundation/dronecode). For information on how to update your profile and affiliations please see the following support link on how to [Complete Your LFX Profile](https://docs.linuxfoundation.org/lfx/my-profile/complete-your-lfx-profile). Dronecode publishes a yearly snapshot of contributions and achievements on its [website under the Reports section](https://dronecode.org).

## Supported Hardware

For the most up to date information, please visit [PX4 User Guide > Autopilot Hardware](https://docs.px4.io/main/en/flight_controller/).

## Project Governance

The PX4 Autopilot project including all of its trademarks is hosted under [Dronecode](https://www.dronecode.org/), part of the Linux Foundation.

<a href="https://www.dronecode.org/" style="padding:20px" ><img src="https://dronecode.org/wp-content/uploads/sites/24/2020/08/dronecode_logo_default-1.png" alt="Dronecode Logo" width="110px"/></a>
<div style="padding:10px">&nbsp;</div>

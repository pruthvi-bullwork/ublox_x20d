# ublox_x20d – ZED-X20D GPS node

ROS 2 node for the u-blox ZED-X20D dual-antenna GPS. It replaces the old X20P base/rover
nodes and publishes on the same topics, so the EKF and the rest of the robot work unchanged.

## What it gives

- Position: about 12–16 cm accuracy using Galileo HAS (no NTRIP needed)
- Heading: about 0.5° from the two antennas
- Update rate: 1 Hz
- Signals: GPS (incl. L5), Galileo, BeiDou, GLONASS, NavIC, with GAGAN as backup

## Setup

- X20D connected to the Jetson over USB
- Antenna 1 in the old base antenna position, antenna 2 in the old rover position (~1 m apart)
- On start-up the node configures the receiver automatically, then publishes data

## Topics

- `/gps/fix`, `/gps/info`, `/gps/nav_pvt`, `/gps/ubx_nav_pvt` – antenna 1 position
- `/rover/fix`, `/rover/nav_pvt`, `/rover/ubx_nav_pvt` – antenna 2 position
- `/rover/ubx_nav_rel_pos_ned` – heading and baseline between the antennas

## Running

```bash
source /opt/ros/humble/setup.bash && source ~/acu_platform/install/setup.bash
python3 x20d_node.py                       # from the repo
x20d_gps                                   # after installing the .deb
```

## Development

```bash
python3 -m pytest -q --cov=x20d_node       # unit tests (no ROS or hardware needed)
flake8 .                                   # must print nothing
./build_deb.sh                             # -> build/ublox-x20d_<version>_all.deb
```

Bump `Version:` in `packaging/DEBIAN/control` before building a new package.

## Notes

- After power-on, accuracy improves over a few minutes as corrections converge.
- Heading works at 1 Hz only; faster rates need a setting from u-blox support.
- Do not run the old X20P GPS nodes at the same time.

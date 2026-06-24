# Design and Development of a Collaborative Robot

A 4-DOF collaborative robot (cobot) prototype with intuitive teach-and-repeat programming. The operator physically guides the arm along a desired path; the robot records the joint encoder positions at each pose and replays them on demand. No specialized programming language required.

Capstone project, B.Tech Mechanical Engineering with Robotics and Automation, Department of Mechanical Engineering, Dr. Vishwanath Karad MIT World Peace University, Pune. Academic year 2024 to 2025.

![Assembled cobot](media/cobot.jpg)

## Demo

https://www.dropbox.com/scl/fi/unizqoi1108wzchy9idsu/VID-20241118-WA0003.mp4?rlkey=63t9h2y4n7t5omo26v4kyzb3l&st=sz6b9kqs&dl=0

If the player above does not load, download the clip directly: [media/demo.mp4](media/demo.mp4).

## Project Report

Full report covering design, hardware, software, and testing: [Project Report (PDF)](docs/cobot-report.pdf).

## Team

* Ashish P. Kale
* Dhruv N. Karnik
* Atharva K. Kulkarni
* Yash S. Agnihotri

Guide: Prof. Gautam J. Narwade, Department of Mechanical Engineering, MIT-WPU.

## Concept

Industrial robots typically require specialized programming languages and trained operators. Cobots open the door to a much wider user base because they can be programmed by physically guiding them through a task. This project demonstrates that workflow end to end on a low cost prototype:

1. The joints are switched to a free state so the operator can back drive them by hand.
2. At each desired point in the path the operator presses a key to record the current joint angles.
3. In replay mode the cobot revisits the recorded poses in order.
4. The end effector is interchangeable, so the same arm can be repurposed for any path tracing task by swapping the tool and the recorded path.

For the demonstration build the end effector holds a glue stick, but a pen, brush, gripper, or probe will work just as well.

## Hardware

| Joint | ID | Motor | Torque | Role |
|------|----|-------|--------|------|
| 1 (Base) | 1 | Waveshare ST3215 | 30 kg-cm | Yaw at base, perpendicular shaft |
| 2 (Shoulder) | 2 | Waveshare ST3025 | 40 kg-cm | Main load bearing joint |
| 3 (Arm) | 4 | Waveshare ST3215 | 30 kg-cm | Mid-arm pitch |
| End effector | 3 | Waveshare SC15 | 17 kg-cm | Tool orientation |

Every servo runs on the STS serial bus protocol at 1 Mbps, daisy chained on a single bus and controlled through an ESP32 connected over USB-C. The arm uses three 3D printed PLA links of 150 mm, 120 mm, and 100 mm, plus a custom end effector. The base sits in a mild steel holder for stability.

Calculated maximum payload at full reach (370 mm) is approximately 1 kg, derived from the 40 kg-cm shoulder torque rating.

## Software

The code is built on the Waveshare STServo SDK (`STservo_sdk`), which exposes the STS protocol functions: `WritePosEx` for position commands with speed and acceleration, `GroupSyncRead` for reading encoder feedback, and `WheelMode` for switching between position and continuous rotation modes.

The single controller script, `cobot_teach_and_repeat.py`, provides a keyboard driven interface for the full teach-and-repeat workflow:

| Key | Action |
|-----|--------|
| `f` | Free all joints for hand guiding (teach mode) |
| `e` | Engage and hold the current pose |
| `r` | Record the current pose |
| `t` | Run the taught sequence |
| `d` | Run a predefined demo path |
| `h` | Move to home position |
| `p` | Print recorded poses |
| `c` | Clear recorded poses |
| ESC | Exit |

## Repeatability

Iterative testing showed the cobot reaches setpoints with accuracy of approximately 0.5 mm and repeatability of 0.1 mm.

## Running the Code

Prerequisites:

* Python 3.7 or newer
* Waveshare STServo SDK on the Python path (`STservo_sdk`)
* All four servos powered (6 to 12.6 V DC supply) and connected to the same bus

Configure the serial port at the top of the script:

```python
DEVICENAME = 'COM7'        # Windows
# DEVICENAME = '/dev/ttyUSB0'   # Linux
# DEVICENAME = '/dev/tty.usbserial-*'  # macOS
```

Then run:

```bash
python cobot_teach_and_repeat.py
```

Typical teach-and-repeat session:

1. Press `f` to free the joints.
2. Move the arm to your first pose by hand, press `r`.
3. Repeat for each waypoint in the path.
4. Press `e` to re-engage the motors.
5. Press `t` to replay the path.

## Repository Contents

```
design-development-cobot/
├── README.md
├── cobot_teach_and_repeat.py    Main controller
├── docs/
│   └── cobot-report.docx        Full project report
└── media/
    ├── cobot.jpg                Photo of the assembled cobot
    └── demo.mp4                 Demonstration video
```

## References

Key references that informed the design (full list in the report):

1. Patil, S., Vasu, V. and Srinadh, K.V.S. *Advances and perspectives in collaborative robotics: a review of key technologies and emerging trends.* Discover Mechanical Engineering 2:13, 2023.
2. Lee, J.H. et al. *Design of the Joint Motor for an Articulated Robot Considering Joint Load Characteristics.* Energies 14, 6690, 2021.
3. Kruthika, K., Kiran Kumar, B.M., Lakshminarayanan, S. *Design and development of a robotic arm.* I4C, Bangalore, 2016.

## License

Academic project. Released for educational and reference use.

---

Maintained by [Ashish Kale](https://github.com/AshishKale1234). For more projects see [ashishkale1234.github.io](https://ashishkale1234.github.io).

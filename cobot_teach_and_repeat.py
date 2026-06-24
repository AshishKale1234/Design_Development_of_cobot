#!/usr/bin/env python
# =============================================================================
#  Design and Development of a Collaborative Robot (COBOT)
#  Dr. Vishwanath Karad MIT World Peace University, Pune  [2024-25]
#  Karnik  |  Kulkarni  |  Agnihotri  |  Kale
#
#  Main control program: TEACH-AND-REPEAT
#  ---------------------------------------
#  The operator physically guides the arm (teaching by demonstration). The
#  magnetic encoders inside each serial-bus servo report the joint positions,
#  which are recorded as poses. In RUN mode the cobot replays the stored poses
#  in sequence, so anyone can program a path without a robot programming
#  language.
#
#  HARDWARE (all Waveshare serial-bus servos, STS protocol, one bus, 1 Mbps)
#  ------------------------------------------------------------------------
#    ID 1  -> Joint 1 / Base        Waveshare ST3215  (30 kg-cm)
#    ID 2  -> Joint 2 / Shoulder    Waveshare ST3025  (40 kg-cm)
#    ID 4  -> Joint 3 / Arm         Waveshare ST3215  (30 kg-cm)
#    ID 3  -> End effector          Waveshare SC15    (17 kg-cm)  holds glue stick
#
#  The three articulated joints (IDs 1, 2, 4) trace the taught path. The SC15
#  end effector (ID 3) stays fixed while path-tracing, so it is freed for manual
#  handling but is not part of the recorded motion. Change MOTION_IDS / ALL_IDS
#  below if your build moves the end effector too.
#
#  Bus runs through an ESP32 / URT over USB-C and appears as a COM/tty port.
# =============================================================================

import sys
import os
import time

# -----------------------------------------------------------------------------
# Cross-platform single-keypress reader (no Enter needed)
# -----------------------------------------------------------------------------
if os.name == 'nt':
    import msvcrt

    def getch():
        return msvcrt.getch().decode()
else:
    import sys, tty, termios

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)

    def getch():
        try:
            tty.setraw(sys.stdin.fileno())
            ch = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        return ch

sys.path.append("..")
from STservo_sdk import *  # Waveshare / Feetech STServo SDK

# -----------------------------------------------------------------------------
# Configuration
# -----------------------------------------------------------------------------
DEVICENAME = 'COM7'        # Windows: 'COM7'  |  Linux: '/dev/ttyUSB0'  |  Mac: '/dev/tty.usbserial-*'
BAUDRATE   = 1000000       # STServo default

MOTION_IDS = [1, 2, 4]     # Articulated joints that are recorded and replayed
ALL_IDS    = [1, 2, 3, 4]  # Every servo on the bus (freed during teaching)

servo_params = {
    'MIN_POSITION': 100,
    'MAX_POSITION': 3500,
    'MOVING_SPEED': 100,   # ticks/s for replay
    'MOVING_ACC':   40,
}

# Home pose (encoder counts) for MOTION_IDS, in the same order as MOTION_IDS
HOME_POSITION = (3134, 1203, 3521)

# Predefined demonstration path (optional 'd' mode), one tuple per MOTION_IDS
DEMO_POINTS = [
    (4065,  671, 3523),
    (3976,  670, 3200),
    (4019, 1464, 3303),
    (   0, 1469, 3714),
    (3845, 1461, 3465),
]

POSITION_TOLERANCE = 10    # counts; how close counts as "arrived"
DWELL_SECONDS      = 1.0   # pause at each pose during replay

# In-memory list of taught poses; each entry is a tuple aligned to MOTION_IDS
recorded_positions = []

# =============================================================================
# Port / bus setup
# =============================================================================
portHandler   = PortHandler(DEVICENAME)
packetHandler = sts(portHandler)


def open_bus():
    if portHandler.openPort():
        print("Succeeded to open the port")
    else:
        print("Failed to open the port")
        print("Press any key to terminate...")
        getch()
        quit()

    if portHandler.setBaudRate(BAUDRATE):
        print("Succeeded to change the baudrate")
    else:
        print("Failed to change the baudrate")
        print("Press any key to terminate...")
        getch()
        quit()


# =============================================================================
# Low-level helpers
# =============================================================================
def read_position(servo_id):
    """Read a single servo's present position via GroupSyncRead. Returns int or None."""
    groupSyncRead = GroupSyncRead(packetHandler, STS_PRESENT_POSITION_L, 4)
    groupSyncRead.clearParam()
    groupSyncRead.addParam(servo_id)

    if groupSyncRead.txRxPacket() != COMM_SUCCESS:
        print(f"Failed to read from motor {servo_id}")
        return None

    available, _ = groupSyncRead.isAvailable(servo_id, STS_PRESENT_POSITION_L, 4)
    if not available:
        print(f"Failed to get data for motor {servo_id}")
        return None

    return groupSyncRead.getData(servo_id, STS_PRESENT_POSITION_L, 2)  # 2-byte position


def write_position(servo_id, target_pos):
    """Command one servo to a target position (position/servo mode)."""
    comm, err = packetHandler.WritePosEx(
        servo_id, target_pos,
        servo_params['MOVING_SPEED'], servo_params['MOVING_ACC'])
    if comm != COMM_SUCCESS:
        print(f"Motor {servo_id}: {packetHandler.getTxRxResult(comm)}")
        return False
    if err != 0:
        print(f"Motor {servo_id}: {packetHandler.getRxPacketError(err)}")
        return False
    return True


# =============================================================================
# Teaching (free) and holding (engage) modes
# =============================================================================
def free_for_teaching():
    """
    Put every servo into Wheel (speed) mode with zero speed/acceleration so the
    joints go limp and can be back-driven by hand. This is the teaching state:
    physically move the arm, then press 'r' to record each pose.
    (Mirrors lock.py.)
    """
    print("Freeing all joints for hand guiding...")
    for sid in ALL_IDS:
        comm, err = packetHandler.WheelMode(sid)
        if comm != COMM_SUCCESS:
            print(f"WheelMode failed on {sid}: {packetHandler.getTxRxResult(comm)}")
        elif err != 0:
            print(f"WheelMode error on {sid}: {packetHandler.getRxPacketError(err)}")
        # Zero speed/acc command so the motor exerts no drive torque
        packetHandler.WriteSpec(sid, 0, 0)
    print("Joints are free. Move the arm by hand, press 'r' at each pose.")


def engage_and_hold():
    """
    Leave teaching mode: re-engage position control on the motion joints and hold
    wherever the arm currently is. Read present positions, then command them back,
    which returns the servos to position/servo mode and locks the pose.
    """
    print("Engaging position hold on motion joints...")
    current = []
    for sid in MOTION_IDS:
        pos = read_position(sid)
        current.append(pos if pos is not None else 0)
    for sid, pos in zip(MOTION_IDS, current):
        write_position(sid, pos)
    print(f"Holding at {tuple(current)}")


# =============================================================================
# Record / verify / replay
# =============================================================================
def record_pose():
    """Read present positions of all motion joints and return them as a tuple."""
    positions = []
    for sid in MOTION_IDS:
        pos = read_position(sid)
        if pos is not None:
            positions.append(pos)
        else:
            positions.append(0)
    print(f"Recorded pose: {tuple(positions)}")
    return tuple(positions)


def wait_until_arrived(target_positions):
    """
    Block until every motion joint is within POSITION_TOLERANCE of its target.
    (From cobot1.py: ensures synchronized arrival before the dwell.)
    """
    all_at_target = False
    while not all_at_target:
        all_at_target = True
        for i, sid in enumerate(MOTION_IDS):
            current = read_position(sid)
            if current is None:
                continue
            if abs(current - target_positions[i]) > POSITION_TOLERANCE:
                all_at_target = False
                print(f"Motor {sid} moving. Current: {current}, Target: {target_positions[i]}")
        if not all_at_target:
            time.sleep(0.1)


def move_to_pose(target_positions):
    """Command all motion joints toward a pose (near-simultaneously), then verify arrival."""
    for i, sid in enumerate(MOTION_IDS):
        write_position(sid, target_positions[i])
    wait_until_arrived(target_positions)


def run_taught_sequence():
    """Replay every recorded pose in order, with a dwell at each."""
    if not recorded_positions:
        print("No poses recorded. Press 'r' to teach first.")
        return
    print("Running taught sequence...")
    for pose in recorded_positions:
        print(f"Moving to {pose}...")
        move_to_pose(pose)
        print(f"Arrived. Dwelling {DWELL_SECONDS:.0f}s...")
        time.sleep(DWELL_SECONDS)
    print("Sequence complete.")


def go_home():
    print(f"Moving to home {HOME_POSITION}...")
    move_to_pose(HOME_POSITION)
    print("At home.")


def run_demo_path():
    """Optional fixed demonstration: home -> each point -> back to home (from robot1.py)."""
    print("Running predefined demo path...")
    go_home()
    time.sleep(DWELL_SECONDS)
    for point in DEMO_POINTS:
        print(f"To point {point}...")
        move_to_pose(point)
        time.sleep(DWELL_SECONDS)
        print("Returning home...")
        move_to_pose(HOME_POSITION)
        time.sleep(DWELL_SECONDS)
    print("Demo complete.")


# =============================================================================
# Main control loop
# =============================================================================
MENU = (
    "\n----------------------------------------\n"
    " COBOT teach-and-repeat\n"
    "  f : free joints for hand guiding (teach)\n"
    "  e : engage / hold current pose\n"
    "  r : record current pose\n"
    "  t : run the taught sequence\n"
    "  d : run predefined demo path\n"
    "  h : go to home position\n"
    "  p : print recorded poses\n"
    "  c : clear recorded poses\n"
    "  ESC : quit\n"
    "----------------------------------------"
)


def main():
    open_bus()
    try:
        while True:
            print(MENU)
            key = getch()

            if key == 'f':
                free_for_teaching()
            elif key == 'e':
                engage_and_hold()
            elif key == 'r':
                recorded_positions.append(record_pose())
                print(f"Total poses: {len(recorded_positions)}")
            elif key == 't':
                run_taught_sequence()
            elif key == 'd':
                run_demo_path()
            elif key == 'h':
                go_home()
            elif key == 'p':
                if recorded_positions:
                    for idx, pose in enumerate(recorded_positions):
                        print(f"  [{idx}] {pose}")
                else:
                    print("No poses recorded.")
            elif key == 'c':
                recorded_positions.clear()
                print("Recorded poses cleared.")
            elif key == chr(0x1b):  # ESC
                break
    finally:
        portHandler.closePort()
        print("Port closed. Bye.")


if __name__ == "__main__":
    main()

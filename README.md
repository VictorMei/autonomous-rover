



# Autonomous Mecanum Rover — UCLA ENGR 96A

**1st place out of all teams in a 40-student class (Fall 2026).** Our team of 3 built the fastest rover to autonomously clear the obstacle course, find the target cylinder, pick it up with a claw, and deliver it to the drop zone.

<!-- Add a photo or video here: drag an image into the GitHub editor and it will insert the link -->
<div align="center">

https://github.com/user-attachments/assets/f3047ae6-a7f6-4655-8c69-41ec5eb0e811

</div>

<div align="center">
<img width="384" height="512" alt="IMG_5303" src="https://github.com/user-attachments/assets/65d0875d-67e8-4034-88e5-33bb11930a74" />
</div>

## The challenge

- A 13 ft × 45 in straightaway with obstacles on four lines (x = 48, 84, 120, 156 in), each with a gap to fit through
- A 45 in × 93 in search area at the end, with a 3 in × 6 in cylinder somewhere in it
- Find the cylinder, grab it, and drop it inside a 2 ft circle — with no human input after power-up

## Hardware

| Part | Purpose |
|---|---|
| Arduino Mega 2560 | Main controller |
| 4 × DC motors + mecanum wheels | Drivetrain |
| 2 × L298N motor drivers | Motor control (PWM speed + direction) |
| 6 × HC-SR04 ultrasonic sensors | Front-left, front-right, left, right, back-left, back-right |
| MPU-6050 IMU (gyro) | Heading for straight driving and accurate turns |
| MG995 servo + claw | Grabbing the cylinder |
| L7805 regulator + 1000 µF capacitor + heatsink | Separate 5 V rail for the servo |
| Battery pack | Motors and servo; Arduino logic on its own 5 V |

### Power

The servo draws large current spikes, so it runs from its own L7805-regulated 5 V rail (with a 1000 µF bulk capacitor and heatsink) fed from the battery. The ultrasonic sensors and IMU run from the Arduino's 5 V. All grounds are common, but the two + rails are never connected, so actuator noise can't reset the Arduino or corrupt sensor readings.

### Wiring

**Motors (L298N)**

| Motor | EN (PWM) | IN1 | IN2 |
|---|---|---|---|
| M1 Front-Right | 2 | 7 | 8 |
| M2 Front-Left | 3 | 9 | 10 |
| M3 Back-Right | 4 | 11 | 12 |
| M4 Back-Left | 5 | 13 | 14 |

**Ultrasonic sensors (HC-SR04)**

| Sensor | TRIG | ECHO |
|---|---|---|
| Back-Left | 16 | 15 |
| Left | 18 | 17 |
| Front-Left | 22 | 19 |
| Back-Right | 24 | 23 |
| Front-Right | 27 | 25 |
| Right | 29 | 28 |

**Other**

| Device | Pins |
|---|---|
| MPU-6050 | SDA 20, SCL 21 (I²C address 0x68) |
| Claw servo signal | 30 |
| SD card module (optional, for logs) | CS 53, MOSI 51, MISO 50, SCK 52 |

## How the code works (`rover_course`)

**1. Straightaway.** The rover holds its heading with the gyro and stays centered in the lane using the side sensors. When the front sensors see an obstacle, it squares up, then sidesteps in small measured steps — checking after each step whether the gap ahead is wide enough for its body (with wheel clearance) — and switches sides if it runs out of room. It never squeezes through a gap that's too narrow.

**2. Position tracking.** Position is estimated from gyro heading and drive time, then corrected whenever a wall gives a reliable reading: side walls fix the lateral position, the start wall (back sensors) and the far wall (front sensors) fix the distance along the course. Readings are median-filtered, and impossible readings (the sensor seeing the rover itself, dropped echoes) are rejected.

**3. Entering the search area.** The straightaway ends when both side sensors see the lane walls disappear. The rover then drives to the exact center of the search area, measured against the far wall, before searching.

**4. Finding the cylinder.** The rover sweeps the front sensors across the area and looks for "dips" — readings much closer than the wall expected at that angle. Dips in the cylinder zone are merged into objects; walls are rejected by comparing each reading against the known course geometry. If nothing is found, it moves to other search spots and keeps searching.

**5. Approach and grab.** It turns toward the target, re-centers using both front sensors, and closes in with short forward pulses, correcting its aim each time. Near the cylinder (where ultrasonic sensors lose it) it finishes with counted pulses, opens and closes the claw, and checks that the cylinder came with it.

**6. Delivery.** While carrying, it ignores the cylinder in front of its own sensors. It drives to the drop zone using wall distances (far wall, then left wall), re-measuring and correcting after each stop, then releases.

## Sketches

| Folder | What it does |
|---|---|
| `rover_course/` | Full competition run (the main code) |
| `rover_troubleshoot/` | Serial-menu test tool: run each motor, read live sensor values, check the gyro |
| `claw_grab_test/` | Finds a cylinder in front of the rover, lines up, grabs it, and drags it (no gyro needed) |
| `powerbank_test/` | Runs the motors on battery alone and records in EEPROM whether the Arduino browned out |

## Running it

1. Install the [Arduino IDE](https://www.arduino.cc/en/software). Board: **Arduino Mega or Mega 2560**.
2. Open `rover_course/rover_course.ino` and upload.
3. Set the drop zone at the top of the file (`DROP_FROM_FAR_WALL`, `DROP_FROM_LEFT_WALL`: tape-measured inches to the circle's center).
4. Place the rover at the start, keep it still for gyro calibration, and power on. It runs on its own; logs appear on the Serial Monitor at 115200 baud (or on the SD card).

Useful flags at the top of `rover_course.ino`:

- `START_IN_SEARCH` — skip the straightaway and start in the search area (for practicing pickup and drop-off)
- `TEST_TARGET_ONLY` — find and approach the cylinder only
- `DIRECTION_CHECK` — turns right 30° at startup to confirm motor and gyro directions

## Team

Victor Mei, Kavish Shah, Ayush Parekh — UCLA ENGR 96A, Fall 2026

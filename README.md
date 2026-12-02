# EEEE1027 Line-Following Robot

University of Nottingham Malaysia

EEEE1027 — Applied Electrical and Electronic Engineering Construction Project

## Project aim

A four-wheel robot for following a black line, built around an Arduino UNO, a motor driver and infrared sensors.

## Current status

Week 1 covered the chassis, H-bridge and LCD, followed by fixed-PWM drive tests. One run stopped after 10 seconds with a slight left drift. The group recorded straight travel at a different PWM setting.

In Week 2 the group tested a breadboard infrared prototype and transferred it to Veroboard. Separate measurements on the soldered board are still pending.

The single-sensor setup was dropped after repeated overshoot at sharp bends. The group then fitted three sensors and logged full laps of 32 s, 27 s and 19.1 s. The settings for the 19.1 s run still need confirmation.

## Project records

- [Hardware and wiring](hardware/wiring.md)
- [Work breakdown and scheduling](docs/project-plan.md)
- [Verification plan](docs/verification-plan.md)
- [Progress record](logbook/progress-record.md)

## Firmware

Open the sketch you want to run in Arduino IDE, select **Arduino Uno**, and install the **LiquidCrystal** library if needed.

| Sketch | Function |
| --- | --- |
| [Line_Following_1](src/Line_Following_1/Line_Following_1.ino) | Earlier three-sensor build with PWM steering, estimated distance and an 18-second finish detection delay. |
| [Line_Following_2](src/Line_Following_2/Line_Following_2.ino) | Three-sensor line following with digital motor control and a 13-second finish detection delay. |
| [Line_Following_3_avoid](src/Line_Following_3_avoid/Line_Following_3_avoid.ino) | Standalone line following and timed ultrasonic obstacle avoidance. The avoidance manoeuvre starts at 20 cm. Use SELECT to start or stop a run. |
| [Line_Following_4_Combine v1.1](src/Line_Following_4_Combine/Line_Following_4_Combine.ino) | Integrated sketch with automatic line following, ultrasonic avoidance and eight-direction Bluetooth gamepad control. |
| [Project Week 3 · Task 1](src/Line_Following_5_MPU_Task1/Line_Following_5_MPU_Task1.ino) | Detects the foot of the descent with the MPU-6050, brakes after an estimated 35 cm, waits 3 s and resumes line following. |
| [Project Week 3 · Task 2](src/Line_Following_5_MPU_Task2/Line_Following_5_MPU_Task2.ino) | Detects the ramp crest and uses gyro feedback for a programmed 360° turn. |

### Standalone and integrated wiring

| Signal | `Line_Following_3_avoid` | `Line_Following_4_Combine` v1.1 |
| --- | --- | --- |
| Left IR | D2 | D2 |
| Centre IR | A5 | D13 |
| Right IR | D12 | D12 |
| L298N IN1 | A4 | D3 |
| L298N IN2 | A3 | A3 |
| L298N IN3 | A2 | A2 |
| L298N IN4 | A1 | A1 |

Both sketches tie L298N ENA and ENB to logic 5 V and use a common ground. The HC-SR04 uses D11 for both signals. Connect TRIG directly and ECHO through a 2.2 kΩ resistor.

For the integrated sketch, connect HC-05 TX to Uno D0 (RX). The hardware serial port runs at 9600 baud. Leave HC-05 RX and Uno D1 disconnected. Disconnect the D0 signal wire before uploading over USB and reconnect it afterward.

### Integrated controls

In Aero Gamepad mode, Cross (`BTN_A`) starts automatic line following. Circle (`BTN_B`) brakes and returns to manual control. The left stick sends `JOY` commands and returning the stick to centre stops the car. The firmware ignores right-stick `RS` messages.

Finish detection arms 13 seconds after an automatic run starts. After it arms, all three IR sensors must read black continuously for 15 ms to end the run.

The integrated sketch samples for obstacles at 65 ms intervals. Three consecutive readings at or below 30 cm trigger automatic avoidance or block forward and diagonal-forward motion in manual mode. Manual forward motion remains blocked until three consecutive samples report at least 33 cm or no echo. After a blockage cancels a forward command, a new command is required to move forward again. During automatic avoidance, two consecutive readings at or below 15 cm trigger an abort once the first pivot is complete.

Both obstacle-avoidance sketches compile for Arduino Uno. The recorded 19.1-second run predates these builds. The final Bluetooth wiring and physical stopping distance still need testing.

## Evidence and assessment

Record actual laboratory dates, team responsibilities, settings, measurements and observations. Keep proposed changes separate from tested results. Each laboratory logbook entry must include its date, objectives, procedure, results, conclusions and reflection.

The schedule must eventually include tasks, durations and actual calendar dates. Check the Moodle assessment rubric to establish whether a Microsoft Project `.mpp` submission is required.

## Project tracking

- [WBS and work packages](https://github.com/users/uim-g/projects/3/views/1)
- [Kanban board](https://github.com/users/uim-g/projects/3/views/2)
- [Roadmap by Project Week](https://github.com/users/uim-g/projects/3/views/4)
- [Repository issues](https://github.com/uim-g/EEEE1027-Line-Following-Robot/issues)

Project Week identifies the course period. The Roadmap shows the start dates, finish dates and durations entered so far.

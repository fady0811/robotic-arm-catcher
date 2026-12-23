# robotic-arm-catcher
# 2-DOF Robotic Arm with Object Catcher

Project for ENGN101 - Sensors & Metrology.

Two potentiometers move the arm joints. An ultrasonic
sensor detects an object closer than 8 cm and closes
the catcher automatically.

## Parts
- Arduino Uno
- 2x MG996R servos (joints)
- 1x SG90 servo (catcher)
- HC-SR04 ultrasonic sensor
- 2x 10k potentiometers
- External 5V 5A supply and custom PCB

## Pins
- A0, A1: potentiometers
- D9, D10: joint servos
- D11: catcher servo
- D13: TRIG
- D12: ECHO

Connect the supply GND to the Arduino GND.

## Team
- Yahia Ali
- Omar Yahia 

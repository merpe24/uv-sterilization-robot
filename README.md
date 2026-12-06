# UV Sterilization Robot

A WiFi-controlled rover that carries a UV light to sterilize indoor floors. You drive it from a phone or laptop browser, or switch it to autonomous mode and it avoids obstacles on its own.

Course project for Sensors, Signaling, and Actuators for Robotics Projects, International School of Engineering, Chulalongkorn University.

<p align="center">
  <img src="IMG_3509.png" height="400" alt="The UV sterilization robot">
  &nbsp;
  <img src="ROBO%20UV.gif.gif" height="400" alt="The robot driving and avoiding obstacles">
</p>

**Demo video:** [YouTube](https://youtu.be/0Mvx4flVzoA)

## How it works

1. The ESP32 creates its own WiFi network (`UVRobot-AP`) and serves a control page at `192.168.4.1`, so no app is needed.
2. **Manual mode:** direction buttons and a speed setting on the page drive two stepper motors through DRV8825 drivers.
3. **Autonomous mode:** the robot polls a front ultrasonic sensor and two side proximity sensors. When anything comes within 20 cm, it stops and turns toward the side with more room. The manual buttons are disabled while this mode is on, so the two modes can't conflict.
4. **Replay mode:** record a path while driving, and the robot repeats it.
5. The UV module turns on during operation to sterilize the floor. In this prototype, blue LEDs stand in for UV-C.

## Parts

| Function | Components |
|---|---|
| Control, WiFi and web server | ESP32 |
| Drive | 2 stepper motors, 2 DRV8825 drivers |
| Obstacle sensing | HC-SR04 ultrasonic sensor (front), 2 VCNL4040 proximity sensors (left and right) |
| Sterilization | UV module, simulated with blue LEDs |
| Body and mounts | Designed in Fusion 360 |

Software: C++ on the ESP32 Arduino framework, with an HTML/CSS/JavaScript control page.

## Next steps

- Replace the blue LEDs with a real 12 V UV-C light
- Replace rule-based obstacle avoidance with full-coverage path planning using ROS 2 and SLAM

## Team

Group 7, a team of 6. Pannavit Hurattanapirom designed the 3D CAD for the body and component mounts.

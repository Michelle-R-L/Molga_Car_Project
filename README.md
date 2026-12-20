# Molga_Car_Project
we made a car! lots of wiring

Our project consists of a car powered by power supply, ultrasound sensors to prevent collision, and a remote controller Arduino powered by a laptop.
The remote contains a "joystick" Arduino that takes in user input in the form of joystick position (2 potentiometers). The remote uses an RF transmitter to send this information onto an “high-level” controller Arduino onboard the car with an RF Receiver.
The receiving "sensor" Arduino on the car, which also processes ultrasound sensor information, and sends the processed two right and left wheel velocities to a lower-processing "motor" Arduino using I2C. The job of the sensor Arduino is to receive commands, and based on the measurements from the ultrasound sensor, decide whether the commands need to be edited before being sent. The edits involve slowing the car down, stopping the car completely, and forcing the car to turn a bit for the purpose of avoiding collision. The car has four ultrasonic sensors mounted to it that sense obstacles in the car’s vicinity. The sensor Arduino onboard the car takes in the ultrasound sensor data and creates a “Danger Zone” that affects normal velocity control of the wheels. For example, if the car is driving directly forwards or backwards and encounters an obstacle in front of its driving direction, the PID will slow the car down. When too close to the obstacle, the car will enter the "Stop Zone," and the car will not resume driving until it’s out of the "Release Zone." Ultrasound sensors on the car’s left and right help redirect the car from turning into nearby walls by forcing the car to turn away slightly.
This motor Arduino uses almost all of its pins to control the four encoder servomotors that make up the four-wheel drive. Due to lacking pins, we were only able to have one encoder input per motor. The job of the motor Arduino is to run PID loops on each wheel to ensure that they are spinning at the desired speed. This Arduino uses two H-bridges so that the direction of the wheels can be reversed if necessary. 

Joystick Arduino: Remote controller circuit
  The remote controller circuit consists of an RFM69W RF Transceiver connected in SPI mode to the Arduino, and a two-potentiometer joystick giving y-axis and x-axis readings.
<img width="616" height="484" alt="image" src="https://github.com/user-attachments/assets/77f20552-dd18-4601-afd3-f502552920c2" />

Sensor Arduino: High-level controller (ultrasonic sensors + path planning)
  The high level controller integrates the measurements from four ultrasonic PING sensors, one on either side of the car, and the used commands received from the joystick via an RF Transceiver and outputs the the right and left wheel commanded velocities to the low-lever controller via I2C protocol. The ground, SDA, and SCL pins are tied to the low-level controller board, as tagged on the schematic (SDA_LLC, SCL_LLC, GND_LLC respectively).
<img width="617" height="465" alt="image" src="https://github.com/user-attachments/assets/48026e27-c346-4edd-8fd8-c68f41042b9f" />

Motor Arduino: Low-level controller (wheel driving)
  The low-level controller receives I2C communication from the high-level controller (as indicated by the SDA_LLC, SCL_LLC, and GND_LLC labels). The I2C package includes two float values, the commanded right-wheels velocity and the commanded left-wheels velocity. 
	The low level controller then implements PID control on each wheel to reach target spin velocity. The wheels are controlled via two L293D H-bridge chips. The top H-bridge drives the front two wheels, while the bottom chip drives the back wheels. Both chips’ grounds are tied to both the arduino and the 12V battery used to power the motors. The chip logic VCC1 is supplied by the Arduino 5V output, and the motor power VCC2 is provided by the battery. Input 1 and 2 for the front right wheel are tied to the input 1 and 2 for the back right wheel. The same is implemented for the left wheels. This way the right wheels share the same spin direction, and the left wheels also share the same wheel direction. This coupling requires only two Arduino pin outputs to control the direction of the wheels on one side, so four direction control pins total. If we wanted to decouple wheel directions, which is what would be required for mecanum wheel driving that would require 8 pins total.
	Each wheel gets its own enable pin tied to a pwm capable arduino pin to implement the PID velocity control loop. Each motor has an encoder. The motors’ power and directions are controlled through the H-bridge outputs. The encoder logic is supplied by the Arduino 5V. For each wheel we then read its encoder A through an interrupt pin in order to resolve the current wheel spin velocity in the PID control loop. Since we set the direction of the wheels, we only require one encoder in order to resolve spin velocity. Since the Arduino only has two interrupt pins 2 and 3, we use an external PinChangeInterrupt library to convert A0 and A1 pins into interrupt capable pins.
<img width="608" height="682" alt="image" src="https://github.com/user-attachments/assets/a5a956d2-a9e4-4c17-9db4-b50dab70eb1e" />

State Diagram of the Sensor Arduino
<img width="773" height="396" alt="image" src="https://github.com/user-attachments/assets/12d114c2-3eea-4b54-8b99-aad58d468a7a" />

Images of car:
<img width="800" height="634" alt="image" src="https://github.com/user-attachments/assets/6b6a7f88-fe6e-4634-9d75-c68e5362e9cb" />

All materials used came from the lab or was designed and 3D printed by us! Effectively free, but would cost $350 to recreate using the same materials from scratch. But we would recommend using more dedicated (as well as cheaper options for some of the) materials.

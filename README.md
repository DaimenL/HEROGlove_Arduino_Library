# Hand Extension Robot Orthosis (HERO) Glove Library

HERO Glove Library is a collection of files required to use and develop the HERO Glove platform and its various versions.

The goal of the HERO Glove, and by extension this library, is to assist those with functional impairments and provide a pathway to independence. The HERO Glove is designed to be a wearable, soft, hand exoskeleton which can open the wearer's hand and stretch the tendons in the forearm and close the wearer's hand around an object. 

The HERO Glove Insight takes that functionality and adds to it by including more functionality such as the ability to control the grip force exerted by the HERO Glove. This is accomplished through the inclusion of 3 novel modes:
* Force Control
  * Using a force sensor and PID controller, the HERO Glove Insight will grab objects with a specific force, ideally with no input from the wearer.
* Current Control
  * Using s current sensor, force sensor, and PID controller, the HERO Glove Insight will provide a user defined proportion of the required gripping force of the object. The wearer attempts to provide the rest.
* Progressive Overload
  * Using a current sensor, force sensor, and PID controller, the HERO Glove Insight provides assistance inversely proportional to the effort of the wearer. That is to say, the more the wearer is trying to grab the object, the less force the HERO Glove Insight will provide.

The computer-vision element of the HERO Glove Insight assigns a setpoint to objects which are classified (recognized) by the YOLOV3 algorithm.

## Installation
Run the following in your command window to install this library:
```bash
git clone https://github.com/DaimenL/HEROGlove_Arduino_Library
```

The code and research paper for YOLOV3 pretrained model can be found at:
https://pjreddie.com/darknet/yolo/ 

## Usage
To use the code, download the correct code for your version of the HERO Glove and compile and upload the main Arduino sketch.

For the HERO Grip Glove, you only need the original code upload.

For the HERO Glove Insight, you need the full library and the computer vision code running on a computer or raspberry pi. You will also need to calibrate the transfer functions for the **force sensor reading to actual force** and **current sensor reading to actual force**. For this, there are some additional files which run you through how to setup and execute the experiment, and how to use the data you collected to calibrate your sensors and get those transfer functions.


## Hardware

The HERO Grip glove (Intel Currie variant) uses:
* Intel Currie Microcontroller
* Actuonix L12-R Micro Linear Servos for RC & Arduino 50mm 100:1 6 volts
* 9V Battery Pack (High current capacity battery)

The HERO Grip glove (Arduino Nano variant) uses:
* Arduino Nano BLE Sense Rev 2 Microcontroller
* Actuonix L12-I Micro Linear Actuator with Internal Controller 50mm 210:1 6 volts
* 9V Battery Pack (High current capacity battery)
* Tekscan FlexiForce A101 Sensor
* INA219 Breakout Board
* 63.70mm x 94.00mm Proto Board
* Any Webcam

Alternatively, you can use the custom PCB for the Arduino Nano variants which includes the current sensor and electrical filters and has easy wiring:
LINK TO BOARD 

You will also need the files needed to make the custom manufactured fixtures for making your HERO Glove variant and the instructions for assembling your HERO Glove. I have included both the STL files and the CAD files in the event that you want to make modifications for personalization.

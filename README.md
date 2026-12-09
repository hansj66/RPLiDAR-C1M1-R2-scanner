# Lidar + IMU test

This projects contains the following hardware components:

1. A C1M1-R2 lidar. The manual is available here: [C1M1-R2 manual](https://bucket-download.slamtec.com/d8f3a6cc7e9bfebf07669172d1122043f8a12dc4/SLAMTEC_rplidarkit_usermanual_C1_v1.2_en.pdf)
2. A BNO055 9 axis IMU. A data sheet is available from here: [https://no.mouser.com/datasheet/3/1046/1/bst_bno055_ds000.pdf](https://no.mouser.com/datasheet/3/1046/1/bst_bno055_ds000.pdf). There also exist multiple open source drivers for this
3. A ESP32 S3 Devkit

# Conections

## IMU-ESP32 devkit connections
|ESP32 pin| IMU pin|
|-|-|
|8|SDA|
|9|SCL|
|10|RST|
|3V3|3V3|
|GND|GND|

## Laptop connections

The Lidar is connected to the laptop USB (serial?)
The ESP32 devkit UART port is connected to USB

# What we want to do

The lidar is a 2.5D lidar. It gives one height at a given angle. We want to combine this with the IMU orientation to be able to map out a room. This should be implemented in Go using the [ebiten](https://ebitengine.org/) engine. I suggest we use Borud's [point cloud engine](https://github.com/borud/pointcloud) to do the visualisation.

I want the room to be painted in realtime. I want to be able to switch between two views in realtime by pressing the space key on the keyboard. The views I want are an isometric 3d view and a top down view.

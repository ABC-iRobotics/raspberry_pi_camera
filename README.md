# ROS package for controlling Raspberry camera

This ROS package implements a ROS Action Server, which uses the `RaspberryPiCamera.action` Action Message.

The camera control ROS package is responsible for taking photos with the camera upon request. The image request is a simple empty message, but in the future, this can be expanded with certain requested parameters for an image, such as white balance levels, resolution, etc.

The Action Message goal of the `RaspberryPiCamera.action` is an empty message. The result is the follow:
- `sensor_msgs/Image image` - the output image

The **raspberry_pi_camera_server.launch** file is located in **launch** folder. It defines and launches the `raspberry_pi_camera` ROS node. This node can send an image from Raspberry camera. The **laser_and_camera.launch** launches both the camera and the laser node.

The **raspberry_pi_camera_server.py** in the **scripts** folder implements the expected functionality. With the help of the **test_client.py** you can test the server.

## Acknowledgement
The development of this software carried out between 2021 and August 2024 was implemented within project no. 2019-1.3.1-KK-2019-00007 (Cyber-Medical Competence Centre, KIKOK), with the support provided from the National Research, Development and Innovation Fund of Hungary, financed under the 2019-1.3.1-KK funding scheme.

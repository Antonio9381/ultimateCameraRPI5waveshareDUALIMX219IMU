# To do

## Now: settle the plan

- [ ] Answer the open questions in `action.md`
- [ ] Confirm the camera model and the OS / ROS 2 version
- [ ] Approve or edit the four steps

## Step 1: both cameras in ROS 2

- [ ] Install the OS and ROS 2 on the Pi
- [ ] Install Raspberry Pi's libcamera fork and `camera_ros`
- [ ] See a picture from each camera
- [ ] Publish left and right images in ROS 2
- [ ] Measure the time offset between the two cameras
- [ ] Calibrate the pair and save the result

## Step 2: configurable core

- [ ] Define the config file format
- [ ] Write the camera profile for the Waveshare dual IMX219
- [ ] Define the feature plugin interface
- [ ] Launch the enabled features with one command

## Step 3: first features

- [ ] Depth map
- [ ] Object tracking with a selectable target
- [ ] Record speed and CPU use for each on the Pi

## Step 4: remaining features and release

- [ ] SLAM
- [ ] Gesture recognition
- [ ] Face recognition
- [ ] Table of features that can run together
- [ ] Install script
- [ ] README and setup guide

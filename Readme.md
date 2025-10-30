rostopic pub /uav0/command std_msgs/Int32 "data: 1"


rosrun camera_calibration cameracalibrator.py --size 4x6 --square 0.041 image:=/usb_cam/image_raw camera:=/usb_cam  --no-service-check

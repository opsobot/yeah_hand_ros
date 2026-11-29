# yeah_hand_hardware_interface

   The example shows how to implement robot hardware with separate communication to each actuator.

Find the documentation in [doc/userdoc.rst](doc/userdoc.rst) or on [control.ros.org](https://control.ros.org/master/doc/ros2_control_demos/example_6/doc/userdoc.html).


# Set up bluetooth pairing and device file

sudo rfcomm bind 0 94:51:DC:2C:3E:72 1
rfcomm -a
ls -l /dev/rfcomm0
sudo chmod 666 /dev/rfcomm0

# Hand password (firmware v2.0)

The hand refuses every command until the driver authenticates. The driver reads the
password from the environment variable `YEAH_HAND_PASSWORD`:

export YEAH_HAND_PASSWORD=<password of the hand>
ros2 launch yeah_hand_hardware yeah_hand_controllers.launch.py

At activation the driver sends `AUTH`; if the hand is not calibrated it also sends
`CALIBRATE`, so the fingers move.

# Debug output

By default the driver prints only hand messages and errors. To also print the telemetry
and the commands of every cycle (debug level for the driver only):

ros2 launch yeah_hand_hardware yeah_hand_controllers.launch.py log_level:=debug

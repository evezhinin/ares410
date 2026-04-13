Use `install_multi_lidar_udev_rules.sh` once on the robot to bind each lidar to
its physical USB port instead of whatever `/dev/ttyUSB*` number Linux happens to
assign at boot.

Example:

```bash
cd ~/ros2_ws/src/ares_bringup/scripts
./install_multi_lidar_udev_rules.sh \
  --center-id-path "platform-3610000.xhci-usb-0:2.1:1.0" \
  --front-id-path "platform-3610000.xhci-usb-0:2.2:1.0" \
  --rear-id-path "platform-3610000.xhci-usb-0:2.3:1.0"
```

You can discover each `ID_PATH` with:

```bash
udevadm info -q property -n /dev/ttyUSB0 | grep '^ID_PATH='
```

After the rule is installed, the bringup launch files default to:

- `/dev/center_rplidar`
- `/dev/front_rplidar`
- `/dev/rear_rplidar`

That means the launch no longer depends on the order in which the lidars were
plugged in.

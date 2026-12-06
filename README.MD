ESP32 drone flight controller firmware  
Supports phone web remote control, the CHERGLOW RC1 open-source remote, CRSF (ELRS)/SBUS RC transmitters, and MAVLink remote control.

# Hardware

## Supported hardware
ESP32/ESP32-S3 supported  
Supports 6500/9250 IMU sensors

## Official hardware
Fully compatible with the CHERGLOW E1 series drones

### CHERGLOW E1_MINI open-source drone
Project docs https://oshwhub.com/songge8/project_qqqyfdkm  
Buy the kit https://item.taobao.com/item.htm?ft=t&id=1098812979567  
Supports the official expansion module for altitude hold and hovering.

### CHERGLOW E1_Nano ultra-small drone
Project docs https://oshwhub.com/songge8/project_fnvbukbz  
Buy the kit https://item.taobao.com/item.htm?ft=t&id=1099763930032

### CHERGLOW RC1 open-source remote
Open-source hardware; flight controller adaptation code coming soon, try it with the official firmware  
Project docs https://oshwhub.com/songge8/project_wajhbuzm

# Changelog

## 20260718
Improved parameter storage

## 20260624
Improved configuration categories

## 20260618
Improved web remote prompts, etc.

## 20260617
* Improved IMU fault handling

## 20260521
* Improved attitude control

## 20260520
* Tuned PWM frequency to reduce MOSFET stress

## 20260515
* Improved voltage measurement accuracy
* More reasonable low-battery protection thresholds

## 20260430
* Improved battery alarm logic: low battery blocks arming, auto-disarms, and auto-lands
* Improved throttle thrust control; added thrust limit parameters MOT_THR_MIN and MOT_THR_MAX
* Improved web remote UI

## 20260428
* Added ESP32-S3 support

## 20260417
* Fixed a bug where debug logs were shown incompletely; improved command hint display

## 20260416
* Reduced the print rate of routine RC debug logs
* The server cannot measure network signal quality accurately, and the frontend already does; removed server-side network monitoring

## 20260415
* Added LED status indication: the board status LED blinks slowly when armed and quickly for warnings such as low battery or signal loss
* Motor pins are now parameters, settable via the debug console
* WiFi SSID and password are now parameters, settable via the debug console
* Fixed a network latency calculation error
* Raised the web remote packet rate to 20Hz; to avoid hurting performance, do not exceed 20Hz
* Updated some general features

## 20260328
* Refactored the web remote's underlying logic
* Removed redundant web remote server code

## 20260327
* Major web remote improvements
* Added web remote debug features
* Added inversion protection: a drone inverted for a long time is treated as a fault and stopped to limit damage
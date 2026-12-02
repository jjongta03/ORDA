@echo off
wsl -d Ubuntu-24.04 --cd "%~dp0." -- bash -c "source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp && exec python3 detection_viewer.py"
if errorlevel 1 pause
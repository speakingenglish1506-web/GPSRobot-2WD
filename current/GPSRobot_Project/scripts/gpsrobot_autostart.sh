#!/usr/bin/env bash
sleep 20
mkdir -p "$HOME/GPSRobot_Project/logs"
exec "$HOME/GPSRobot_Project/scripts/start_gpsrobot.sh" >> "$HOME/GPSRobot_Project/logs/autostart.log" 2>&1

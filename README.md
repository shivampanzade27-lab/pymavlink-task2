# Task 2: Talk MAVLink

Python (`pymavlink`) script that connects to ArduPilot Copter SITL via MAVLink, reads live telemetry (mode, armed state, attitude, GPS, battery), switches to `GUIDED`, arms, and takes off to 10 m.

## Run
Forward MAVLink from Mission Planner to UDP `14551` (or match `CONNECTION_STRING` in `script.py`), then run:
```bash
python script.py

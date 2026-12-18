FROM ubuntu:22.04

RUN apt-get update && \
    apt-get install -y --no-install-recommends curl ca-certificates && \
    curl -fsSL https://firmware.ardupilot.org/Copter/stable/SITL_x86_64_linux_gnu/arducopter -o /usr/local/bin/arducopter && \
    curl -fsSL https://firmware.ardupilot.org/Rover/stable/SITL_x86_64_linux_gnu/ardurover -o /usr/local/bin/ardurover && \
    curl -fsSL https://raw.githubusercontent.com/ArduPilot/ardupilot/master/Tools/autotest/default_params/copter.parm -o /usr/local/etc/copter.parm && \
    curl -fsSL https://raw.githubusercontent.com/ArduPilot/ardupilot/master/Tools/autotest/default_params/rover.parm -o /usr/local/etc/rover.parm && \
    chmod +x /usr/local/bin/arducopter /usr/local/bin/ardurover && \
    rm -rf /var/lib/apt/lists/*

WORKDIR /sitl
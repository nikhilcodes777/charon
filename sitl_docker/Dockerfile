FROM ubuntu:22.04
ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    git sudo lsb-release ca-certificates python3 python3-pip \
    build-essential ccache gawk g++ \
    && rm -rf /var/lib/apt/lists/*

# Non-root user with passwordless sudo
RUN useradd -m -s /bin/bash ardupilot \
    && echo "ardupilot ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/ardupilot \
    && chmod 0440 /etc/sudoers.d/ardupilot

USER ardupilot
ENV USER=ardupilot
WORKDIR /home/ardupilot

# Clone as the new user, so no expensive chown layer is needed
RUN git clone --recurse-submodules --depth 1 \
    https://github.com/ArduPilot/ardupilot.git ardupilot
WORKDIR /home/ardupilot/ardupilot

RUN SKIP_AP_EXT_ENV=1 SKIP_AP_GRAPHIC_ENV=1 SKIP_AP_COV_ENV=1 SKIP_AP_GIT_CHECK=1 \
    Tools/environment_install/install-prereqs-ubuntu.sh -y

ENV PATH="/home/ardupilot/ardupilot/Tools/autotest:/home/ardupilot/.local/bin:${PATH}"
RUN ./waf configure --board sitl && ./waf copter

RUN sudo apt-get update && sudo apt-get install -y --no-install-recommends iproute2 can-utils \
    && sudo rm -rf /var/lib/apt/lists/*

RUN mkdir -p /home/ardupilot/sitl-run
COPY --chown=ardupilot:ardupilot dronecan.parm /home/ardupilot/dronecan.parm
COPY --chown=ardupilot:ardupilot entrypoint.sh /home/ardupilot/entrypoint.sh
RUN chmod +x /home/ardupilot/entrypoint.sh


WORKDIR /home/ardupilot/sitl-run
EXPOSE 5760
ENTRYPOINT ["/home/ardupilot/entrypoint.sh"]

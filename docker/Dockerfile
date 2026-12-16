# Default distro, can be overridden with --build-arg ROS_DISTRO=...
ARG ROS_DISTRO=lyrical
FROM ros:${ROS_DISTRO}

# ARGs declared before FROM are not visible after FROM, so redeclare it
ARG ROS_DISTRO

LABEL maintainer="alexander.tiderko@fkie.fraunhofer.de"

ARG ROS_PATH=/opt/ros/${ROS_DISTRO}
ARG ROS_WS=/ros
ARG USE_PROXY=false
ARG HTTP_PROXY=""
ARG HTTPS_PROXY=""
ENV http_proxy=${HTTP_PROXY} \
    https_proxy=${HTTPS_PROXY} \
    HTTP_PROXY=${HTTP_PROXY} \
    HTTPS_PROXY=${HTTPS_PROXY}

ENV ROS_DISTRO=${ROS_DISTRO}
ENV ROS_PATH=${ROS_PATH}
ENV ELECTRON_GET_USE_PROXY=${USE_PROXY}
ENV GLOBAL_AGENT_HTTPS_PROXY=${HTTPS_PROXY}

RUN apt-get update && apt-get install --no-install-recommends -y \
    bash-completion \
    build-essential cmake libjson-c-dev libwebsockets-dev \
    wget \
    screen \
    git \
    jq \
    xterm \
    libasound2-dev \
    && rm -rf /var/lib/apt/lists/*

    # Download script to a file, run it, then clean up (fail on any error)
RUN set -eux; \
    apt-get update; \
    wget --no-verbose -O /tmp/install_mas_debs.sh \
      https://raw.githubusercontent.com/fkie/fkie-multi-agent-suite/refs/heads/devel/scripts/install_mas_debs.sh; \
    bash /tmp/install_mas_debs.sh; \
    rm -rf /var/lib/apt/lists/* /tmp/install_mas_debs.sh

ADD files/entrypoint.sh /entrypoint.sh
ADD files/start-mas.sh /start-mas.sh
ADD files/start-mas-x.sh /start-mas-x.sh
# prevent gui errors
RUN mkdir -p /root/.ssh

ENTRYPOINT ["/entrypoint.sh"]
#CMD ./mas-gui.AppImage --no-sandbox
CMD ["./start-mas.sh"]

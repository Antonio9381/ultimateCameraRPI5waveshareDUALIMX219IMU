# ROS 2 Jazzy with the camera driver and only the packages this drone's config needs.
# Build it with ./docker.sh build

# --- Build the camera driver against Raspberry Pi's libcamera ---
FROM ros:jazzy-ros-base AS camera
ARG LIBCAMERA_VERSION=v0.8.0+rpt20261104
ARG CAMERA_ROS_VERSION=0.8.1
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
      git meson ninja-build pkg-config openssl \
      python3-jinja2 python3-ply python3-yaml \
      libboost-dev libgnutls28-dev libudev-dev libyaml-dev nlohmann-json3-dev \
      ros-jazzy-camera-info-manager ros-jazzy-cv-bridge ros-jazzy-diagnostic-msgs
RUN git clone --depth 1 --branch "$LIBCAMERA_VERSION" https://github.com/raspberrypi/libcamera.git /src/libcamera \
 && cd /src/libcamera \
 && meson setup build --buildtype=release --prefix=/opt/libcamera --libdir=lib \
      -Dpipelines=rpi/pisp -Dipas=rpi/pisp -Dv4l2=disabled -Dgstreamer=disabled \
      -Dcam=disabled -Dpycamera=disabled -Ddocumentation=disabled -Dtest=false \
 && ninja -C build install
RUN git clone --depth 1 --branch "$CAMERA_ROS_VERSION" https://github.com/christianrauch/camera_ros.git /src/ws/src/camera_ros \
 && cd /src/ws \
 && source /opt/ros/jazzy/setup.bash \
 && PKG_CONFIG_PATH=/opt/libcamera/lib/pkgconfig colcon build --merge-install \
      --install-base /opt/camera_ros --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release

# --- Work out which packages the config needs ---
# /apt.txt lists the ones to install. /own holds the source of the ones that live in this repo.
FROM ros:jazzy-ros-base AS packages
ARG RUN_ARGS=""
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
WORKDIR /repo
COPY . .
RUN python3 run.py --packages $RUN_ARGS > /all.txt \
 && mkdir /own && touch /apt.txt \
 && for name in $(grep -vx camera_ros /all.txt); do \
      folder=$(colcon list --packages-select "$name" --paths-only); \
      if [ -n "$folder" ]; then cp -r "$folder" "/own/$name"; \
      else echo "ros-jazzy-${name//_/-}" >> /apt.txt; fi; \
    done \
 && if [ -n "$(ls /own)" ]; then \
      rosdep keys --from-paths /own --ignore-src --rosdistro jazzy --dependency-types exec \
        | xargs -r rosdep resolve --rosdistro jazzy | grep -v '^#' | tr ' ' '\n' >> /apt.txt; \
    fi \
 && sort -u -o /apt.txt /apt.txt && cat /apt.txt

# --- Build the packages that live in this repo ---
FROM ros:jazzy-ros-base AS own
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
COPY --from=packages /own /src
RUN mkdir -p /opt/own \
 && if [ -n "$(ls /src)" ]; then \
      apt-get update && rosdep install -y --from-paths /src --ignore-src --rosdistro jazzy \
      && source /opt/ros/jazzy/setup.bash && cd /tmp \
      && colcon build --base-paths /src --merge-install --install-base /opt/own \
           --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release; \
    fi

# --- The image that runs on the drone ---
FROM ros:jazzy-ros-core
COPY --from=packages /apt.txt /apt.txt
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-yaml libgnutls30t64 libudev1 libyaml-0-2 \
      ros-jazzy-camera-info-manager ros-jazzy-cv-bridge ros-jazzy-diagnostic-msgs \
      ros-jazzy-rclcpp-components $(cat /apt.txt) \
 && rm -rf /var/lib/apt/lists/*
COPY --from=camera /opt/libcamera /opt/libcamera
COPY --from=camera /opt/camera_ros /opt/camera_ros
COPY --from=own /opt/own /opt/own
RUN echo /opt/libcamera/lib > /etc/ld.so.conf.d/libcamera.conf && ldconfig
COPY docker-entrypoint.sh /docker-entrypoint.sh
# The repo itself is mounted here, so config changes don't need a new build.
WORKDIR /repo
ENV PYTHONDONTWRITEBYTECODE=1
ENTRYPOINT ["/docker-entrypoint.sh"]
CMD ["python3", "run.py"]

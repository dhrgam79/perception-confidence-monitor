# Development and CI image for perception-confidence-monitor.
# Codespaces builds it from devcontainer.json; CI builds the same file.
FROM ros:jazzy-ros-base

ARG DEBIAN_FRONTEND=noninteractive

# ros-jazzy-vision-msgs: input message type (Detection2DArray), used from milestone 6.
# python3-pytest: tests for the Python tools, used from milestone 2.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
       ros-jazzy-vision-msgs \
       python3-pytest \
    && rm -rf /var/lib/apt/lists/*

# The image's built-in "ubuntu" user (uid 1000) is the Codespaces user.
# Passwordless sudo, so packages can be tried before they go in this file.
# The empty .sudo_as_admin_successful file stops Ubuntu's sudo hint in every new terminal.
RUN echo "ubuntu ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/ubuntu \
    && chmod 0440 /etc/sudoers.d/ubuntu \
    && echo "source /opt/ros/jazzy/setup.bash" >> /home/ubuntu/.bashrc \
    && install -o ubuntu -g ubuntu -m 0644 /dev/null /home/ubuntu/.sudo_as_admin_successful

# 개발 환경 (WBS G2): Ubuntu 24.04, ROS 2 Jazzy, WBS 3절의 로봇 패키지, CadQuery.
# 빌드와 확인: bash docker/build.sh
FROM ubuntu:24.04@sha256:fe81560990fae86dc4743202b2cb4d3df98d0bcf949173cecef15ce1127ef852

ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8 LC_ALL=C.UTF-8

ARG ROS_APT_SOURCE_VERSION=1.3.0
ARG ROS_APT_SOURCE_SHA256=f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296

RUN apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates curl \
 && curl -fsSL -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.noble_all.deb" \
 && echo "${ROS_APT_SOURCE_SHA256}  /tmp/ros2-apt-source.deb" | sha256sum -c - \
 && apt-get install -y /tmp/ros2-apt-source.deb \
 && rm /tmp/ros2-apt-source.deb

# 2차 작업(G7~G9)용 Nav2 도 WBS 3절 목록에 있으므로 함께 넣는다.
# moveit_servo 는 원격 팔 조작(S20) 후보라 추가했다.
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-base \
    ros-dev-tools \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    ros-jazzy-robot-localization \
    ros-jazzy-ros-gz-sim \
    ros-jazzy-ros-gz-bridge \
    ros-jazzy-rosbag2 \
    ros-jazzy-rosbag2-storage-mcap \
    ros-jazzy-moveit \
    ros-jazzy-moveit-servo \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-gz-ros2-control \
    ros-jazzy-canopen-ros2-control \
    ros-jazzy-foxglove-bridge \
    can-utils \
    ngspice \
    graphviz \
    git \
    python3-venv \
    libgl1 \
    libglu1-mesa \
    libxrender1 \
    libcairo2 \
 && rm -rf /var/lib/apt/lists/*

# ROS 는 시스템 Python 을, CAD 는 이 가상환경을 쓴다. 섞으면 numpy 버전이 충돌한다.
# python3, ros2, colcon 은 시스템 것이고, python, pytest 는 아래 감싸개로 가상환경을 부른다.
ENV VIRTUAL_ENV_DIR=/opt/orchard-venv

WORKDIR /workspace

# 의존성만 먼저 설치해 소스가 바뀌어도 이 층을 다시 만들지 않는다.
COPY pyproject.toml docker/constraints.txt /tmp/deps/
RUN python3 -m venv "$VIRTUAL_ENV_DIR" \
 && python3 -c "import tomllib; p = tomllib.load(open('/tmp/deps/pyproject.toml', 'rb'))['project']; print('\n'.join(p['dependencies'] + p['optional-dependencies']['dev'] + p['optional-dependencies']['tools']))" > /tmp/deps/requirements.txt \
 && "$VIRTUAL_ENV_DIR/bin/pip" install --no-cache-dir -c /tmp/deps/constraints.txt -r /tmp/deps/requirements.txt

COPY . /workspace
RUN "$VIRTUAL_ENV_DIR/bin/pip" install --no-cache-dir --no-deps -e .

RUN install -m 755 docker/venv-wrapper.sh /usr/local/bin/python \
 && ln -s python /usr/local/bin/pytest

ENTRYPOINT ["bash", "/workspace/docker/entrypoint.sh"]
CMD ["bash"]

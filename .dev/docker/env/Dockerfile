ARG UBUNTU_VERSION=24.04

FROM "ubuntu:${UBUNTU_VERSION}"

# See https://developer.download.nvidia.com/compute/cuda/repos/ for available versions
ARG CUDA_VERSION=12-8

# See https://www.optonic.com/support/download/ensenso-sdk/archiv/ for available versions
ARG ENSENSOSDK_VERSION=3.2.489

# See https://github.com/IntelRealSense/librealsense/tags for available tags of releases
ARG REALSENSE_VERSION=2.56.3

# Check https://packages.ubuntu.com/search?suite=all&arch=any&searchon=names&keywords=libvtk%20qt-dev
# for available packages for chosen UBUNTU_VERSION
ARG VTK_VERSION=6

# Use the latest version of CMake by adding the Kitware repository if true,
# otherwise use the default version of CMake of the system.
ARG USE_LATEST_CMAKE=false

ENV DEBIAN_FRONTEND=noninteractive
ENV PATH="/usr/local/cuda/bin:${PATH}"

RUN apt-get update \
 && apt-get -V --no-install-recommends install -y \
      build-essential \
      ca-certificates \
      clang \
      clang-tidy \
      git \
      gnupg \
      libbenchmark-dev \
      libblas-dev \
      libboost-serialization-dev \
      libboost-filesystem-dev \
      libboost-iostreams-dev \
      libboost-system-dev \
      libcjson-dev \
      libeigen3-dev \
      libflann-dev \
      libglew-dev \
      freeglut3-dev \
      libgtest-dev \
      libomp-dev \
      libopenni-dev \
      libopenni2-dev \
      libpcap-dev \
      libproj-dev \
      libqhull-dev \
      libqt5opengl5-dev \
      libusb-1.0-0-dev \
      libvtk${VTK_VERSION}-dev \
      libvtk${VTK_VERSION}-qt-dev \
      lsb-release \
      qtbase5-dev \
      software-properties-common \
      wget \
      xvfb \
 && if dpkg --compare-versions $(lsb_release -sr) ge 22.04; then \
      apt-get -V --no-install-recommends install -y libnanoflann-dev ; \
    fi \
 && if [ "$USE_LATEST_CMAKE" = true ] ; then \
      cmake_ubuntu_version=$(lsb_release -cs) ; \
      if ! wget -q --method=HEAD "https://apt.kitware.com/ubuntu/dists/$cmake_ubuntu_version/Release"; then \
        ubuntu_version=$(lsb_release -sr) ; \
        if dpkg --compare-versions ${ubuntu_version} ge 22.04; then \
          cmake_ubuntu_version="jammy" ; \
        elif dpkg --compare-versions ${ubuntu_version} ge 20.04; then \
          cmake_ubuntu_version="focal" ; \
        else \
          cmake_ubuntu_version="bionic" ; \
        fi ; \
      fi ; \
      wget -qO - https://apt.kitware.com/kitware-archive.sh | bash -s -- --release $cmake_ubuntu_version ; \
      apt-get update ; \
    fi \
 && apt-get -V --no-install-recommends install -y cmake \
 # Install only the CUDA split packages needed by PCL from NVIDIA's apt repo.
 && ubuntu_no_dot=$(lsb_release -sr | tr -d .) \
 && wget -qO cuda-keyring.deb "https://developer.download.nvidia.com/compute/cuda/repos/ubuntu${ubuntu_no_dot}/x86_64/cuda-keyring_1.1-1_all.deb" \
 && dpkg -i cuda-keyring.deb \
 && rm cuda-keyring.deb \
 && apt-get update \
 && apt-get -V --no-install-recommends install -y \
      cuda-nvcc-${CUDA_VERSION} \
      cuda-cudart-dev-${CUDA_VERSION} \
      libcurand-dev-${CUDA_VERSION} \
 && if apt-cache show "cuda-cccl-${CUDA_VERSION}" >/dev/null 2>&1; then \
      apt-get -V --no-install-recommends install -y "cuda-cccl-${CUDA_VERSION}" ; \
    fi \
 # Remove apt lists, docs, and unused CUDA static archive to keep the layer small.
 && rm -rf /var/lib/apt/lists/* \
           /usr/local/cuda*/targets/*/lib/libcurand_static.a \
           /usr/share/doc/* \
           /usr/share/man/*

RUN wget -qO- https://github.com/IntelRealSense/librealsense/archive/v${REALSENSE_VERSION}.tar.gz | tar xz \
 && cd librealsense-${REALSENSE_VERSION} \
 && mkdir build \
 && cd build \
 && cmake .. \
      -DCMAKE_BUILD_TYPE=MinSizeRel \
      -DBUILD_EXAMPLES=OFF \
      -DBUILD_GRAPHICAL_EXAMPLES=OFF \
      -DBUILD_TOOLS=OFF \
      -DBUILD_UNIT_TESTS=OFF \
      -DBUILD_PYTHON_BINDINGS=OFF \
      -DBUILD_NETWORK_DEVICE=OFF \
 && make -j$(nproc) install \
 && cd ../.. \
 && rm -rf librealsense-${REALSENSE_VERSION}

RUN wget -qO ensenso.deb https://download.ensenso.com/s/ensensosdk/download?files=ensenso-sdk-${ENSENSOSDK_VERSION}-x64.deb \
 && dpkg -i ensenso.deb \
 && rm -rf ensenso.deb \
           /opt/ensenso/bin \
           /opt/ensenso/doc \
           /opt/ensenso/development/c/examples \
           /opt/ensenso/development/cpp \
           /opt/ensenso/development/dotnet \
           /opt/ensenso/development/halcon \
           /opt/ensenso/development/python

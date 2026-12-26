ARG UBUNTU_VERSION=26.04

FROM "ubuntu:${UBUNTU_VERSION}"

ENV DEBIAN_FRONTEND=noninteractive
ENV PATH="/opt/venv/bin:${PATH}"

RUN apt-get update \
 && apt-get -V --no-install-recommends install -y \
      build-essential \
      ca-certificates \
      cmake \
      doxygen-latex \
      dvipng \
      git \
      graphviz \
      libboost-iostreams-dev \
      libeigen3-dev \
      libgl-dev \
      openssh-client \
      pandoc \
      python3-venv \
 && rm -rf /var/lib/apt/lists/* \
           /usr/share/doc/* \
           /usr/share/man/*

RUN python3 -m venv /opt/venv \
 && pip install --no-cache-dir \
      Jinja2 \
      sphinx \
      sphinxcontrib-doxylink \
      sphinx_rtd_theme \
      requests \
      grip

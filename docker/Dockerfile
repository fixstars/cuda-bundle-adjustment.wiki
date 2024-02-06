FROM nvidia/cuda:11.0.3-devel-ubuntu16.04

ENV DEBIAN_FRONTEND=noninteractive

ARG opencv_version="3.4.20"
ARG eigen_version="3.2.0"
ARG pangolin_version="0.5"
ARG CMAKE="cmake-3.24.3-linux-x86_64"

RUN apt-get update && apt-get -y upgrade && \
    apt-get install -y --no-install-recommends \
    software-properties-common build-essential freeglut3-dev libglew-dev wget vim git \
    && rm -rf /var/lib/apt/lists/* /var/cache/apt/archives/*

# Update gcc/g++
RUN add-apt-repository ppa:ubuntu-toolchain-r/test
RUN apt-get update && apt-get install -y g++-7-multilib
RUN update-alternatives --install /usr/bin/gcc gcc /usr/bin/gcc-7 30
RUN update-alternatives --install /usr/bin/g++ g++ /usr/bin/g++-7 30

# install CMake
RUN wget https://github.com/Kitware/CMake/releases/download/v3.24.3/${CMAKE}.tar.gz
RUN tar -zxvf ${CMAKE}.tar.gz
RUN mv ${CMAKE} /usr/local
ENV PATH $PATH:/usr/local/${CMAKE}/bin
RUN echo $PATH

RUN mkdir /workspace
WORKDIR /workspace

# build OpenCV
RUN wget -c https://github.com/opencv/opencv/archive/${opencv_version}.tar.gz &&\
    tar -zxvf ${opencv_version}.tar.gz && rm ${opencv_version}.tar.gz

RUN mkdir /workspace/opencv-${opencv_version}/build
WORKDIR /workspace/opencv-${opencv_version}/build
RUN cmake .. -Wno-dev -DWITH_CUDA=OFF -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF
RUN make -j8 && make install && ldconfig

# build Eigen
WORKDIR /workspace
RUN wget -c https://gitlab.com/libeigen/eigen/-/archive/${eigen_version}/eigen-${eigen_version}.tar.gz &&\
    tar -zxvf eigen-${eigen_version}.tar.gz && rm /workspace/eigen-${eigen_version}.tar.gz

RUN mkdir /workspace/eigen-${eigen_version}/build
WORKDIR /workspace/eigen-${eigen_version}/build
RUN cmake ..
RUN make -j8 && make install && ldconfig

# build Pangolin
WORKDIR /workspace
RUN wget -c https://github.com/stevenlovegrove/Pangolin/archive/refs/tags/v${pangolin_version}.tar.gz &&\
    tar -zxvf v${pangolin_version}.tar.gz && rm /workspace/v${pangolin_version}.tar.gz
RUN mv /workspace/Pangolin-${pangolin_version} /workspace/Pangolin

RUN mkdir /workspace/Pangolin/build
WORKDIR /workspace/Pangolin/build
RUN cmake ..
RUN make -j8 && make install && ldconfig

# clone ORB_SLAM2
WORKDIR /workspace
RUN git clone https://github.com/raulmur/ORB_SLAM2.git

# build cuda-bundle-adjustment
WORKDIR /workspace
RUN git clone https://github.com/fixstars/cuda-bundle-adjustment.git

RUN mkdir /workspace/cuda-bundle-adjustment/build
WORKDIR /workspace/cuda-bundle-adjustment/build
RUN cmake .. -DCUDA_ARCHS=61 -DBUILD_SHARED_LIB=ON -DCMAKE_INSTALL_PREFIX=/workspace/ORB_SLAM2/Thirdparty/cuda-bundle-adjustment -DCMAKE_MODULE_PATH=/workspace/eigen-${eigen_version}/cmake/
RUN make -j8 && make install && ldconfig

# apply patch and build ORB_SLAM2
COPY ./cuba.patch /workspace/ORB_SLAM2
WORKDIR /workspace/ORB_SLAM2
RUN patch -p 1 < cuba.patch 
RUN ./build.sh

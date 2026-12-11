FROM ubuntu:24.04 AS build

ARG BUILD_JOBS=2

RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        build-essential \
        ca-certificates \
        cmake \
        libopencv-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /src
COPY CMakeLists.txt ./
COPY include/ ./include/
COPY src/ ./src/

RUN cmake -S . -B /build \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_TESTING=OFF \
        -DMITE_BUILD_VIEWER=ON \
    && cmake --build /build --parallel "${BUILD_JOBS}" \
    && /build/mite_runner --help \
    && /build/mite_viewer --help

FROM ubuntu:24.04 AS runtime

LABEL org.opencontainers.image.title="MITE" \
      org.opencontainers.image.description="Mutual-information feature tracking for event-camera recordings"

RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        libopencv-core406t64 \
        libopencv-highgui406t64 \
        libopencv-imgcodecs406t64 \
        libopencv-imgproc406t64 \
        libopencv-videoio406t64 \
    && rm -rf /var/lib/apt/lists/*

COPY --from=build /build/mite_runner /build/mite_viewer /usr/local/bin/
COPY examples/shapes/events.txt \
     examples/shapes/seed_00000164.png \
     examples/shapes/points.txt \
     /opt/mite/examples/shapes/

WORKDIR /work
USER 10001:10001

ENTRYPOINT ["mite_runner"]
CMD ["--help"]

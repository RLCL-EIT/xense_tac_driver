# Local Humble base with XenseSDK 0.2.0 and the USB permission entrypoint.
FROM compliant-controllers:xense AS build
ARG DRIVER_COMMIT=dev
WORKDIR /src
COPY . .
RUN test "$(cat /opt/xensesdk/VERSION)" = "0.2.0" \
    && . /opt/ros/humble/setup.sh \
    && test "$(colcon list --paths . xense_msgs --topological-order --names-only | xargs)" = "xense_msgs xense_tac_driver" \
    && MAKEFLAGS=-j2 colcon build --paths xense_msgs --merge-install \
        --install-base /opt/xense_interfaces --cmake-args -DBUILD_TESTING=OFF \
    && . /opt/xense_interfaces/setup.sh \
    && cmake -S . -B /build -DCMAKE_BUILD_TYPE=Release \
        -DDRIVER_COMMIT="$DRIVER_COMMIT" -DXenseSDK_DIR=/opt/xensesdk/lib/cmake/XenseSDK \
        -DCMAKE_INSTALL_PREFIX=/opt/fr3_xense \
    && cmake --build /build --target install -j3

FROM compliant-controllers:xense
ARG DRIVER_COMMIT=dev
LABEL org.opencontainers.image.revision=$DRIVER_COMMIT
COPY --from=build /opt/xense_interfaces /opt/xense_interfaces
COPY --from=build /opt/fr3_xense /opt/fr3_xense
COPY docker/launch.sh /launch-xense.sh

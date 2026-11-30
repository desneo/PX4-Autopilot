ARG RADAR_BRIDGE_IMAGE=midcourse-lab/radar-bridge:dev
FROM ${RADAR_BRIDGE_IMAGE} AS radar_bridge

FROM python:3.12-slim

RUN useradd --system --create-home --uid 10001 midcourse
WORKDIR /opt/midcourse-control-api
COPY app.py ./app.py
COPY --from=radar_bridge /opt/radar-bridge/gcs_sim /opt/radar-bridge/gcs_sim
COPY --from=radar_bridge /opt/radar-bridge/lib /opt/radar-bridge/lib
USER midcourse
EXPOSE 8081
ENTRYPOINT ["python3", "app.py"]

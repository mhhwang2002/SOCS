FROM python:3.13-slim

WORKDIR /app
RUN apt-get update \
    && apt-get install -y --no-install-recommends libgomp1 \
    && rm -rf /var/lib/apt/lists/* \
    && pip install --no-cache-dir lightgbm==4.7.0
ENV PYTHONPATH=/app/src:/app \
    PYTHONUNBUFFERED=1 \
    PYTHONDONTWRITEBYTECODE=1 \
    HOST=0.0.0.0 \
    PORT=8080

COPY src/socs src/socs
COPY examples/RMFS examples/RMFS
COPY docs/RMFS/Papers/2026_11_MobileRobotTrafficControl_EnergyAndMakespan/Data/mir600_energy_inputs.json docs/RMFS/Papers/2026_11_MobileRobotTrafficControl_EnergyAndMakespan/Data/
COPY web/rmfs web/rmfs

USER 65534:65534
EXPOSE 8080
CMD ["python", "-m", "web.rmfs.server"]

FROM gcc:14 AS build
WORKDIR /build
COPY mesh.c .
RUN gcc -std=c11 -O3 -fPIC -shared mesh.c -o mesh.so -lm
FROM python:3.13-slim
WORKDIR /app
ENV OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
RUN pip install --no-cache-dir numpy==2.3.5
COPY --from=build /build/mesh.so .
COPY socs socs
COPY shared.py engine.py geometry.py server.py input.gz layout.py catalog.gz ./
USER 65534:65534
EXPOSE 8080
CMD ["python","server.py"]

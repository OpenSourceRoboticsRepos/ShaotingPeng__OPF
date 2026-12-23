# Object Permanence Filter (OPF), ICRA 2024: unit tests and a stand-in simulation.
#
#   docker build -t opf:demo .
#   docker run --rm opf:demo
#
# Only the authors' unit tests:
#   docker run --rm opf:demo python -m pytest -v test_opf.py
# Also the runs for information (OPF_2d, noise, threshold, orientation fix):
#   docker run --rm -e OPF_EXTRA=1 opf:demo
#
# CPU only. The simulation is not the authors' one: see docker/PROTOCOL.md.
FROM python:3.10-slim-bookworm

ENV PIP_NO_CACHE_DIR=1 PIP_DEFAULT_TIMEOUT=60 PIP_RETRIES=10 \
    PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 \
    OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1

RUN pip install numpy==1.26.4 scipy==1.11.4
# headless: the filter only draws into image files, so libGL is not needed
RUN pip install opencv-python-headless==4.8.1.78 transforms3d==0.4.1 pytest==7.4.4
RUN pip install --only-binary=:all: pybullet==3.2.6

RUN useradd --create-home demo
WORKDIR /opt/opf
COPY opf.py utils.py test_opf.py README.md LICENSE ./
COPY docker/ docker/
ENV PYTHONPATH=/opt/opf:/opt/opf/docker

USER demo
CMD ["python", "docker/run_demo.py"]

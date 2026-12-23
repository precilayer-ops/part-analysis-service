# The file processing service: python -m service.app (see docs/ARCHITECTURE.md).
FROM python:3.11-slim AS build
COPY requirements.txt /src/requirements.txt
RUN pip install --no-cache-dir --target /deps -r /src/requirements.txt \
 && rm -rf /deps/vtkmodules /deps/vtk.py /deps/bin \
 && apt-get update && apt-get install -y --no-install-recommends binutils \
 && find /deps -name "*.so*" -exec strip --strip-unneeded {} + 2>/dev/null; true

# OCP links libGL (for its viewer modules), but nothing here draws: take only
# the small GL loader libraries, not the Mesa drivers (~200 MB) libgl1 pulls in.
RUN cd /tmp && apt-get download libgl1 libglx0 libglvnd0 \
 && mkdir /gl && for d in *.deb; do dpkg-deb -x "$d" /gl; done

# The DFM ray caster (plain C, see featrec/raycast.c).
COPY featrec/raycast.c /src/raycast.c
RUN apt-get install -y --no-install-recommends gcc libc6-dev \
 && gcc -O3 -shared -fPIC -o /src/_raycast.so /src/raycast.c -lm

FROM python:3.11-slim
RUN apt-get update && apt-get install -y --no-install-recommends libx11-6 libexpat1 \
 && rm -rf /var/lib/apt/lists/*
COPY --from=build /gl/usr/lib/x86_64-linux-gnu/ /usr/lib/x86_64-linux-gnu/
COPY --from=build /deps /usr/local/lib/python3.11/site-packages
COPY featrec /app/featrec
COPY --from=build /src/_raycast.so /app/featrec/_raycast.so
COPY service /app/service
WORKDIR /app
ENV PYTHONUNBUFFERED=1 PORT=3000
EXPOSE 3000
HEALTHCHECK --interval=30s --timeout=5s --start-period=60s \
  CMD python -c "import os, urllib.request; urllib.request.urlopen('http://127.0.0.1:%s/health' % os.environ['PORT'], timeout=4)"
CMD ["python", "-m", "service.app"]

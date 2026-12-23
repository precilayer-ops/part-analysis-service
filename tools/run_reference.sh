#!/bin/bash
# Runs inside the licensed Quaoar image. Reads STEP file names from /out/list.txt,
# takes each from /in and writes /out/<name>/<name>.json (+ png/glb) and a log,
# using the same flags as 8xp_ndcs_quaoar_app.
#
#   docker run --rm --network none -v "<step dir>:/in:ro" -v "<out dir>:/out" \
#     quaoar-sdk:cnc-2025.2-ubuntu-22.04-2027apr14 bash /out/run_reference.sh
while read -r f; do
  n="${f%.*}"; mkdir -p "/out/$n" /tmp/d; rm -rf /tmp/d/*; cp "/in/$f" /tmp/d/input.stp
  timeout 300 /quaoar-sdk/install/lib/asiCncExe.sh /tmp/d/input.stp "/out/$n/$n.json" \
    -image -gltf -gltfWithColors -nv -type -fx -ex -tx 0.5 -cx 1 > "/out/$n/log.txt" 2>&1
  echo "$f $?"
done < /out/list.txt

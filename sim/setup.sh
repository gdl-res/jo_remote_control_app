#!/usr/bin/env bash
# One-time setup: clones the upstream repos at known commits and builds the two Docker images.
#   jo_sim        mlisi1/jo_sim        (Gazebo model, worlds, GLIM sim config, Docker base image)
#   jo_navigation mlisi1/jo_navigation at the commit pinned by mlisi1/jo-zotac (= what runs on the robot)
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
EXT="$HERE/external"
JO_SIM_REF="${JO_SIM_REF:-e732059f083615dca53fd146985d01e60c9d0bd2}"
JO_NAV_REF="${JO_NAV_REF:-7781883677660abb59f87dfb63d4418ff13376e2}"   # jo-zotac f20f125 submodule

mkdir -p "$EXT"
if [ ! -d "$EXT/jo_sim/.git" ]; then
  git clone https://github.com/mlisi1/jo_sim.git "$EXT/jo_sim"
fi
git -C "$EXT/jo_sim" fetch -q origin && git -C "$EXT/jo_sim" checkout -q "$JO_SIM_REF"
# Only the robot model is needed; jo_sim's own jo_navigation submodule is older than the robot's,
# and the external world collection is large and unused.
git -C "$EXT/jo_sim" submodule update --init jo_description

if [ ! -d "$EXT/jo_navigation/.git" ]; then
  git clone https://github.com/mlisi1/jo_navigation.git "$EXT/jo_navigation"
fi
git -C "$EXT/jo_navigation" fetch -q origin && git -C "$EXT/jo_navigation" checkout -q "$JO_NAV_REF"

echo ">>> Building the jo-sim base image (long: CUDA, GLIM, RGL)"
docker compose -f "$EXT/jo_sim/compose.yaml" build
echo ">>> Building jo-sim-operator"
docker compose -f "$HERE/compose.yaml" build
echo ">>> Done. Next: xhost +local: && docker compose -f $HERE/compose.yaml run --rm jo-sim-operator"

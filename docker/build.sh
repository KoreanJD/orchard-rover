#!/usr/bin/env bash
# 개발 환경 이미지를 빌드하고 확인한다 (WBS G2). 저장소 어디서든 실행할 수 있다.
#   bash docker/build.sh
set -euo pipefail
cd "$(dirname "$0")/.."
docker build -f docker/Dockerfile -t orchard-rover-dev .
docker run --rm orchard-rover-dev bash docker/verify.sh

#!/usr/bin/env bash
# Fetch the exact external sources used by the Franka Quest collection adapter.
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
THIRD_PARTY="$ROOT/third_party"
ROBOLAB_COMMIT="ff8d0c428b436413d22a69a3bd073dcff1c08ecd"
OPEN_TEACH_COMMIT="32a7d44b33953066ff27312a7b2b4c294f4f52c5"
OPEN_TEACH_APK_SHA256="5a4547e24d4bd20b9b54ee19fdba6c858ab945bbb4730427d56a1c650ee93b98"

mkdir -p "$THIRD_PARTY"

if [[ ! -d "$THIRD_PARTY/robolab-collecting-pipeline/.git" ]]; then
  git clone --depth 1 \
    https://github.com/FrancisCheng777/robolab-collecting-pipeline.git \
    "$THIRD_PARTY/robolab-collecting-pipeline"
fi
git -C "$THIRD_PARTY/robolab-collecting-pipeline" fetch --depth 1 origin "$ROBOLAB_COMMIT"
git -C "$THIRD_PARTY/robolab-collecting-pipeline" checkout --detach "$ROBOLAB_COMMIT"

if [[ ! -d "$THIRD_PARTY/Open-Teach/.git" ]]; then
  GIT_LFS_SKIP_SMUDGE=1 git clone --filter=blob:none --no-checkout \
    https://github.com/aadhithya14/Open-Teach.git \
    "$THIRD_PARTY/Open-Teach"
fi
git -C "$THIRD_PARTY/Open-Teach" fetch --depth 1 origin "$OPEN_TEACH_COMMIT"
git -C "$THIRD_PARTY/Open-Teach" sparse-checkout init --no-cone
git -C "$THIRD_PARTY/Open-Teach" sparse-checkout set \
  /README.md /LICENSE /setup.py /teleop.py /data_collect.py \
  /configs/ /docs/ /openteach/components/component.py \
  /openteach/components/initializers.py /openteach/components/detector/ \
  /openteach/components/operators/ /openteach/components/recorders/ \
  /openteach/components/sensors/ /openteach/constants.py \
  /openteach/robot/franka.py /openteach/utils/ /server/ \
  /VR/APK/SingleArmBot.apk \
  /VR/Franka-Bot-Unity/Assets/Scripts/ \
  /VR/Franka-Bot-Unity/Assets/Resources/Configurations/Network.json
git -C "$THIRD_PARTY/Open-Teach" checkout --detach "$OPEN_TEACH_COMMIT"

printf 'RoboLab:   %s\n' "$(git -C "$THIRD_PARTY/robolab-collecting-pipeline" rev-parse HEAD)"
printf 'Open-Teach: %s\n' "$(git -C "$THIRD_PARTY/Open-Teach" rev-parse HEAD)"
printf '%s  %s\n' "$OPEN_TEACH_APK_SHA256" \
  "$THIRD_PARTY/Open-Teach/VR/APK/SingleArmBot.apk" | sha256sum --check --status
printf 'Open-Teach Quest APK SHA-256 verified: %s\n' "$OPEN_TEACH_APK_SHA256"

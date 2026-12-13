#!/usr/bin/env bash
# シミュレーション用の G1 モデル (MuJoCo Menagerie の unitree_g1) を third_party/ に取得する。
# リポジトリ全体は大きいので、unitree_g1 フォルダだけを固定のコミットで取り出す (約 40MB)。
set -eu
ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
DEST="${ROOT_DIR}/third_party/mujoco_menagerie"
COMMIT=526cc497b73413ecd990200b926be9357c6e6b26
if [ ! -d "${DEST}/.git" ]; then
  git clone --filter=blob:none --sparse --no-checkout https://github.com/google-deepmind/mujoco_menagerie "${DEST}"
fi
git -C "${DEST}" sparse-checkout set unitree_g1
git -C "${DEST}" fetch --filter=blob:none origin "${COMMIT}"
git -C "${DEST}" checkout -q "${COMMIT}"
echo "model -> ${DEST}/unitree_g1/scene.xml"

#!/bin/bash
# 构建 g1nav 镜像。在机器人上运行: bash docker/build.sh
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
SDK="/home/unitree/unitree_sdk2_python"
CDDS="/home/unitree/cyclonedds/install"
LIBDIR="/usr/lib/aarch64-linux-gnu"

[ -d "$SDK" ]  || { echo "找不到 $SDK"; exit 1; }
[ -d "$CDDS" ] || { echo "找不到 $CDDS (cyclonedds 编译产物)"; exit 1; }

CTX="$(mktemp -d)"
trap 'rm -rf "$CTX"' EXIT
cp "$HERE/Dockerfile.g1nav" "$CTX/Dockerfile"
cp -r "$SDK"  "$CTX/unitree_sdk2_python"
cp -r "$CDDS" "$CTX/cyclonedds_install"

# 宿主机的 OpenSSL 1.1 库 (libddsc.so 在 20.04 上链接的就是它)
mkdir -p "$CTX/ssl11"
cp -L "$LIBDIR/libssl.so.1.1"    "$CTX/ssl11/"
cp -L "$LIBDIR/libcrypto.so.1.1" "$CTX/ssl11/"

echo "构建 g1nav:latest ..."
sudo docker build --network host -t g1nav:latest "$CTX"
echo "完成。用 docker/run.sh 启动。"

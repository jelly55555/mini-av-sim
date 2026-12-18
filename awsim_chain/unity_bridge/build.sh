#!/usr/bin/env bash
# 重新编译 AWSIM 侧的 AwsimChainBridge.dll。
#
# 需要：
#   - 一个可用的 .NET SDK（DOTNET_ROOT 或 PATH 中的 dotnet）；本机验证用
#     .NET SDK 8.0 的 Roslyn csc，以 Unity 自带的 mscorlib/System/UnityEngine
#     为引用，产出 Unity Mono 可加载的 managed DLL；
#   - AWSIM 安装目录（AWSIM_LABS_DIR，默认 $HOME/AWSIM/awsim_labs_v1.6.1）。
#
# 日常用户不需要重编译：这里已经提交了 build/AwsimChainBridge.dll。
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
AWSIM_DIR="${AWSIM_LABS_DIR:-$HOME/AWSIM/awsim_labs_v1.6.1}"
MANAGED="${AWSIM_DIR}/awsim_labs_Data/Managed"
OUT="${HERE}/build/AwsimChainBridge.dll"
DOTNET_BIN="${DOTNET_BIN:-}"
if [ -z "${DOTNET_BIN}" ]; then
  if [ -n "${DOTNET_ROOT:-}" ] && [ -x "${DOTNET_ROOT}/dotnet" ]; then
    DOTNET_BIN="${DOTNET_ROOT}/dotnet"
  elif command -v dotnet >/dev/null 2>&1; then
    DOTNET_BIN="$(command -v dotnet)"
  else
    echo "找不到 dotnet；请设置 DOTNET_BIN 或 DOTNET_ROOT" >&2
    exit 1
  fi
fi
DOTNET_HOME="$(cd "$(dirname "${DOTNET_BIN}")" && pwd)"
SDK_VERSION="$("${DOTNET_BIN}" --list-sdks | awk '{print $1}' | sort -V | tail -1)"
CSC_DLL="${HERE}/../.csc-placeholder"
if [ -n "${SDK_VERSION}" ]; then
  CSC_DLL="${DOTNET_HOME}/sdk/${SDK_VERSION}/Roslyn/bincore/csc.dll"
else
  # 某些只安装 runtime+Roslyn 的环境
  CSC_DLL="$(find "${HERE}/../.." -path '*/Roslyn/bincore/csc.dll' 2>/dev/null | head -1 || true)"
fi
if [ ! -f "${CSC_DLL}" ]; then
  echo "找不到 Roslyn csc.dll（SDK_VERSION=${SDK_VERSION}）" >&2
  exit 1
fi

mkdir -p "${HERE}/build"
"${DOTNET_BIN}" "${CSC_DLL}" -nologo -noconfig -nostdlib+ -target:library \
  -out:"${OUT}" \
  -r:"${MANAGED}/mscorlib.dll" \
  -r:"${MANAGED}/System.dll" \
  -r:"${MANAGED}/System.Core.dll" \
  -r:"${MANAGED}/UnityEngine.CoreModule.dll" \
  -r:"${MANAGED}/UnityEngine.JSONSerializeModule.dll" \
  -r:"${MANAGED}/UnityEngine.PhysicsModule.dll" \
  "${HERE}/src/Bootstrap.cs"
echo "[unity_bridge/build] 完成: ${OUT}"

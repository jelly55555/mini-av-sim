#!/usr/bin/env bash
# 安装/卸载 AWSIM 侧自研场景桥接 DLL。
#
# 只做三件事：
#   1) 备份并追加 ScriptingAssemblies.json / RuntimeInitializeOnLoads.json；
#   2) 复制 AwsimChainBridge.dll 到 AWSIM 的 Managed 目录；
#   3) 注入一个 RuntimeInitializeOnLoadMethod，启动桥接 MonoBehaviour。
#
# 不修改 awsim_labs.x86_64、UnityPlayer.so、Assembly-CSharp.dll 或场景资产。
set -euo pipefail

BRIDGE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${BRIDGE_ROOT}/.." && pwd)"
AWSIM_DIR="${AWSIM_LABS_DIR:-$HOME/AWSIM/awsim_labs_v1.6.1}"
DATA_DIR="${AWSIM_DIR}/awsim_labs_Data"
MANAGED="${DATA_DIR}/Managed"
SCRIPTING="${DATA_DIR}/ScriptingAssemblies.json"
HOOKS="${DATA_DIR}/RuntimeInitializeOnLoads.json"
BACKUP_DIR="${DATA_DIR}/.awsim_chain_bridge_backup"
DLL="${BRIDGE_ROOT}/build/AwsimChainBridge.dll"
BRIDGE_CONFIG="${DATA_DIR}/AwsimChainBridge.config.json"
STATE_PATH="${AWSIM_CHAIN_VISUAL_STATE:-${PROJECT_ROOT}/results/awsim_visual_state.json}"
MODE="${1:-install}"

if [ ! -d "${DATA_DIR}" ]; then
  echo "找不到 AWSIM 数据目录: ${DATA_DIR}" >&2
  exit 1
fi
if [ ! -f "${SCRIPTING}" ] || [ ! -f "${HOOKS}" ]; then
  echo "找不到 AWSIM 的 ScriptingAssemblies.json 或 RuntimeInitializeOnLoads.json" >&2
  exit 1
fi

export BRIDGE_MODE="${MODE}"
export BRIDGE_SCRIPTING="${SCRIPTING}"
export BRIDGE_HOOKS="${HOOKS}"
export BRIDGE_BACKUP="${BACKUP_DIR}"
export BRIDGE_DLL="${DLL}"
export BRIDGE_MANAGED="${MANAGED}"
export BRIDGE_CONFIG="${BRIDGE_CONFIG}"
export BRIDGE_STATE_PATH="${STATE_PATH}"
python3 - <<'PY'
import json
import os
import shutil
from pathlib import Path

mode = os.environ["BRIDGE_MODE"]
scripting_path = Path(os.environ["BRIDGE_SCRIPTING"])
hooks_path = Path(os.environ["BRIDGE_HOOKS"])
backup_dir = Path(os.environ["BRIDGE_BACKUP"])
dll_src = Path(os.environ["BRIDGE_DLL"])
managed_dir = Path(os.environ["BRIDGE_MANAGED"])
bridge_config = Path(os.environ["BRIDGE_CONFIG"])
state_path = os.environ["BRIDGE_STATE_PATH"]
assembly = "AwsimChainBridge"
dll_dst = managed_dir / "AwsimChainBridge.dll"
hook_entry = {
    "assemblyName": assembly,
    "nameSpace": "AwsimChainBridge",
    "className": "Bootstrap",
    "methodName": "Initialize",
    "loadTypes": 0,
    "isUnityClass": False,
}

scripting = json.loads(scripting_path.read_text(encoding="utf-8"))
hooks = json.loads(hooks_path.read_text(encoding="utf-8"))

if mode == "install":
    if not dll_src.is_file():
        raise SystemExit(f"mod DLL 不存在: {dll_src}")
    backup_dir.mkdir(parents=True, exist_ok=True)
    for path in (scripting_path, hooks_path):
        backup = backup_dir / path.name
        if not backup.exists():
            shutil.copy2(path, backup)

    names = scripting["names"]
    types = scripting["types"]
    if len(names) != len(types):
        raise SystemExit("ScriptingAssemblies.json 的 names/types 长度不一致")
    if assembly + ".dll" not in names:
        names.append(assembly + ".dll")
        types.append(16)
    hook_list = hooks["root"]
    if not any(
        e.get("assemblyName") == assembly
        and e.get("className") == hook_entry["className"]
        and e.get("methodName") == hook_entry["methodName"]
        for e in hook_list
    ):
        hook_list.append(hook_entry)
    shutil.copy2(dll_src, dll_dst)
    bridge_config.write_text(
        json.dumps({"state_file": state_path}, ensure_ascii=False, separators=(",", ":"))
        + "\n",
        encoding="utf-8",
    )
    scripting_path.write_text(
        json.dumps(scripting, ensure_ascii=False, separators=(",", ":")) + "\n",
        encoding="utf-8",
    )
    hooks_path.write_text(
        json.dumps(hooks, ensure_ascii=False, separators=(",", ":")) + "\n",
        encoding="utf-8",
    )
    print(f"已安装 {assembly}.dll；备份在 {backup_dir}")
    print(f"桥状态文件: {state_path}")
elif mode == "uninstall":
    for path in (scripting_path, hooks_path):
        backup = backup_dir / path.name
        if backup.exists():
            shutil.copy2(backup, path)
    if dll_dst.exists():
        dll_dst.unlink()
    if bridge_config.exists():
        bridge_config.unlink()
    print(f"已恢复 AWSIM 注册 JSON 并移除 {assembly}.dll；备份目录保留在 {backup_dir}")
else:
    raise SystemExit("用法: install.sh [install|uninstall]")
PY

#!/bin/bash
# 一键启动所有 Rokae 数据录制节点（Terminator 分屏）
# 用法：bash ~/rokae_single/scripts/launch_all.sh

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LAYOUT_FILE="${SCRIPT_DIR}/terminator_rokae.cfg"
USER_CFG="${HOME}/.config/terminator/config"

# ── 先清理上一轮残留节点 ───────────────────────────────────────────────
# 否则重跑会出现：tcp_bag_server "bind: Address already in use" (19789)、
# sampler WS:18780 占用、相机 "Device or resource busy" 等。
# 用安装路径做匹配，绝不会误杀本脚本或 terminator。
echo "[launch] 清理上一轮残留节点 ..."
KILL_PATTERNS=(
  "install/bridge/lib/bridge/bridge_node"
  "install/rokae_arm/lib/rokae_arm/rokae_arm_driver_node_ar5"
  "install/driver/lib/driver/effector_node"
  "install/system/lib/system/system_node_vr"
  "install/sampler_bag_server/lib/sampler_bag_server/tcp_bag_server"
  "install/sampler_py/lib/sampler_py/sampler"      # sampler + sampler_driver_state
  "install/sampler_py/lib/sampler_py/rs_camera_node"
  "spawn[_]main"                                     # 相机各自的子进程
)
for p in "${KILL_PATTERNS[@]}"; do pkill -9 -f "$p" 2>/dev/null || true; done
sleep 2
# 等端口释放（tcp_bag_server=19789, sampler WS=18780）
for port in 19789 18780; do
  for _ in $(seq 1 10); do
    ss -ltn 2>/dev/null | grep -q ":${port} " || break
    sleep 0.5
  done
done
if ss -ltn 2>/dev/null | grep -qE ":(19789|18780) "; then
  echo "[launch][警告] 19789/18780 仍被占用，可能是其它程序持有，请手动检查: ss -ltnp | grep -E '19789|18780'"
else
  echo "[launch] 端口已释放，残留已清理"
fi

# 确保 sampler_py 入口脚本指向 conda rokae python
bash "${SCRIPT_DIR}/fix_conda_shebangs.sh" || exit 1

# ── 把 rokae_collect 布局注入用户的 terminator 配置 ──────────────────────────
# terminator 的 --config 标志在已有实例时被忽略，必须写入真实配置文件。
/usr/bin/python3 - <<PYTHON
import re, os, shutil

layout_file = "${LAYOUT_FILE}"
user_cfg    = "${USER_CFG}"

with open(layout_file) as f:
    new_layout = f.read()           # 仅包含 [[rokae_collect]] 部分

with open(user_cfg) as f:
    content = f.read()

# 幂等：删旧的 rokae_collect，再插入最新版
content = re.sub(
    r'\n  \[\[rokae_collect\]\].*?(?=\n  \[\[|\n\[plugins\]|\Z)',
    '',
    content,
    flags=re.DOTALL,
)

# 在 [plugins] 行前插入
if '[plugins]' in content:
    content = content.replace('[plugins]', new_layout + '\n[plugins]')
else:
    content = content.rstrip() + '\n' + new_layout + '\n[plugins]\n'

with open(user_cfg, 'w') as f:
    f.write(content)

print("OK: rokae_collect layout injected into", user_cfg)
PYTHON

if [ $? -ne 0 ]; then
    echo "[错误] 布局注入失败，请检查 ${LAYOUT_FILE}"
    exit 1
fi

echo ""
echo "布局说明："
echo "  上半屏："
echo "    [1] bridge_node        自动启动"
echo "    [2] arm_driver         自动启动"
echo "    [3] effector_node      自动启动"
echo "    [5] switch_servo  ──── 手动：机械臂就绪后输入命令"
echo "    [4] system_node_vr ─── 手动：switch_servo 完成后输入命令"
echo "  下半屏（全部自动）："
echo "    [6] rs_camera_node"
echo "    [7] tcp_bag_server"
echo "    [8] sampler_driver_state（等 /system_vr/get_info 出现）"
echo "    [9] sampler WebSocket:18780（等 /sampler/driver_pvt 出现）"
echo ""

terminator -l rokae_collect

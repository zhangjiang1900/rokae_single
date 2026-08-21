#!/usr/bin/env python3
"""
把 align.h5 的 action 从"命令(armIn,有 snap-hold 阶梯, ~33% 完全重复)"就地改成"连续的下一帧实际
state[t+1]"(0% 重复)，这样 openpi 原版 convert_rokae_to_lerobot.py 直接读 joints/action 就是好数据，
不必再在 convert 里特殊处理。

安全:
  - 原命令完整备份到同文件的 joints/action_cmd_backup/*（几 KB），随时可恢复。
  - 幂等: 已有 action_cmd_backup 的文件直接跳过。
  - 只改 joints/action 的小 dataset，不动 2.3GB 图像（in-place，同 shape）。

用法:
  python fix_align_action.py                 # dry-run，只打印 before→target，不改文件
  python fix_align_action.py --apply         # 真正写入
  python fix_align_action.py --restore        # 从 action_cmd_backup 还原原命令
"""
import argparse
import glob

import h5py
import numpy as np

# action 与 state 共有的子字段（action[t] <- state[t+1]）
SUBS = ["arm/position", "effector/position", "end/position", "end/orientation"]


def shift_next(x):
    """action[t] = x[t+1]; 最后一帧没有下一帧 -> 复制末帧。shape 不变。"""
    return np.vstack([x[1:], x[-1:]])


def rep_stop(a7):
    if len(a7) < 2:
        return 0.0, 0.0
    rep = float(np.mean(np.all(np.abs(np.diff(a7, axis=0)) < 1e-7, axis=1)))
    stop = float(np.mean(np.degrees(np.abs(np.diff(a7, axis=0))).max(1) < 0.1))
    return rep, stop


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="/mnt/data/rokae_data/grasp_read_bottle")
    ap.add_argument("--apply", action="store_true", help="真正写入（否则 dry-run）")
    ap.add_argument("--restore", action="store_true", help="从 action_cmd_backup 还原原命令")
    args = ap.parse_args()

    files = sorted(glob.glob(f"{args.root}/*/*_align.h5"))
    mode = "r+" if (args.apply or args.restore) else "r"
    print(f"{len(files)} 个 align.h5  root={args.root}  "
          f"mode={'RESTORE' if args.restore else ('APPLY' if args.apply else 'dry-run')}\n")

    done = skip = 0
    sum_before = []
    sum_after = []
    for p in files:
        ep = p.split("/")[-2]
        try:
            with h5py.File(p, mode) as h:
                has_bak = "joints/action_cmd_backup" in h

                if args.restore:
                    if not has_bak:
                        print(f"{ep}: 无备份，跳过"); skip += 1; continue
                    for sub in SUBS:
                        bk = f"joints/action_cmd_backup/{sub}"
                        if bk in h:
                            h[f"joints/action/{sub}"][...] = h[bk][:]
                    print(f"{ep}: ↩ 已还原原命令"); done += 1
                    continue

                a7 = h["joints/action/arm/position"][:][:, :7]
                r0, s0 = rep_stop(a7)
                tgt7 = shift_next(h["joints/state/arm/position"][:])[:, :7]
                r1, s1 = rep_stop(tgt7)
                sum_before.append(r0); sum_after.append(r1)

                if args.apply and not has_bak:
                    grp = h.require_group("joints/action_cmd_backup")
                    for sub in SUBS:
                        src = f"joints/action/{sub}"
                        if src in h:
                            grp.create_dataset(sub, data=h[src][:])           # 备份原命令
                            st = f"joints/state/{sub}"
                            if st in h:
                                h[src][...] = shift_next(h[st][:])            # action <- state[t+1]
                    tag = "  ✅写入"; done += 1
                elif args.apply and has_bak:
                    tag = "  (已处理,跳过)"; skip += 1
                else:
                    tag = "  (dry-run)"
                print(f"{ep}: action重复 {r0*100:4.0f}% → {r1*100:4.0f}%   停止 {s0*100:4.0f}% → {s1*100:4.0f}%{tag}")
        except Exception as e:  # noqa: BLE001
            print(f"{ep}: ⚠ 失败 {e}")

    if args.restore:
        print(f"\n还原完成: {done} 改, {skip} 跳过")
    else:
        b = np.mean(sum_before) * 100 if sum_before else 0
        a = np.mean(sum_after) * 100 if sum_after else 0
        print(f"\n均值 action 重复率: {b:.0f}% → {a:.0f}%   "
              f"({'已写入 ' + str(done) + ' 个' if args.apply else 'dry-run，未改动，加 --apply 写入'})")


if __name__ == "__main__":
    main()

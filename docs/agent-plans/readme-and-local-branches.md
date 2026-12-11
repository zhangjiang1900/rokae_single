# 项目 README 与本地分支整理

## 当前目标

用中文 README 介绍 ROKAE 单臂项目的核心架构并展示平台实拍图。将远程 `main` 更新为当前 `v1`，本地保留 `v1` 并删除 `main`。

## 成功标准

- README 包含机械臂驱动、系统集成、VR 遥操作、正逆运动学以及 OpenPI RTC 执行入口。
- 目录、脚本和平台图均通过仓库相对路径引用。
- 原 README 的录制和回放笔记保留在折叠区。
- 远程 `main` 指向包含 README 和照片的 `v1` 提交。
- 当前分支仍为 `v1`，本地 `main` 已删除，原 `main` 提交可从 `v1` 到达。

## 范围与风险

- 提交 `README.md` 和现有的 `机械臂平台图.jpg`。本文件在工作区记录任务过程。
- 更新远程 `main` 并删除本地 `main`。远程 `v1` 保留其当前提交。
- `origin/main` 与本地 `v1` 已分叉。以实际远端提交为 `--force-with-lease` 的预期值，并将原远程 `main` 保存到本地备份引用。
- 工作区有用户已有的未提交改动。保留原 README 笔记和已有文件，删除前重新验证提交包含关系。

## 计划

1. 核对现有文档、图片、模块职责和 Git 状态。
2. 写入 README 并校验链接、图片和差异。
3. 只提交 README 和照片。核对实际远程 `main` 并保存旧提交，再以带租约的推送将远程 `main` 设为本地 `v1`。
4. 验证本地 `main` 已被 `v1` 包含，删除本地 `main`，核对本地和远程引用。

## 决策

| 日期 | 决策 | 原因 |
| --- | --- | --- |
| 2026-12-11 | 采用平台图、架构表和折叠录制笔记 | 用户要求首页清晰、简洁，同时工作区已有录制笔记 |
| 2026-12-11 | 保留本地 `v1`，删除本地 `main` | 用户通过交互确认最终分支状态 |
| 2026-12-11 | 把远程 `main` 更新为本地 `v1` | 用户补充主要目标为替换远程 `main`，README 和平台图随 `v1` 发布 |
| 2026-12-11 | 在架构表补充强化学习入口并快进远程 `main` | 用户要求追加目录链接，目录已纳入 Git。README 简介有用户工作区改动，此次只提交新增表格行 |
| 2026-12-11 | 原样提交 README 简介并更新远程 `main` | 用户要求提交前一次保留在工作区的简介。沿用 README 的发布方式 |

## 进度

| 阶段 | 变更 | 验证 |
| --- | --- | --- |
| 检查 | 建立任务记录 | 已核对源码入口和 JPEG。`git rev-list --left-right --count main...v1` 返回 `0 10` |
| 文档 | `README.md` | 7 个文件和目录链接有效，JPEG 可解码为 1706 × 1280，`git diff --check` 通过 |
| 提交与备份 | `3340b08` 仅包含 README 和平台图。旧远程 `main` 存于 `refs/backup/origin-main-05dd07a` | `git ls-remote` 确认远程 `main` 为 `05dd07a`。`git ls-tree` 核对文档和图片，`git show-ref` 核对备份 |
| 发布 | 以带租约的推送更新远程 `main` | Git 返回 `05dd07a...3340b08 (forced update)` |
| 完成 | `git branch -d main` 删除本地 `main`。工作区保留原有文件和本任务记录 | `git ls-remote` 复核远程默认分支为 `main`，提交与本地 `v1` 同为 `3340b08`。`git branch -avv` 复核本地仅有 `v1`，`git diff --check` 和提交差异检查均通过 |
| 强化学习入口 | `bc63393` 在核心架构表加入目录链接和职责说明 | 校验 8 个链接及 Git 中的目标目录。提交仅包含新增一行，本地简介仍在工作区 |
| 强化学习入口发布 | 远程 `main` 快进到 `bc63393` | `git ls-remote` 核对远程 `main` 与本地 `v1` 一致，提交的 README 包含该链接，`git diff --check` 通过 |
| 简介提交 | `9f82379` 原样提交简介 | 提交仅修改 `README.md` 中的一行，`git diff HEAD^ HEAD --check` 通过 |
| 简介发布 | 远程 `main` 快进到 `9f82379` | `git ls-remote` 确认远程 `main` 与本地 `v1` 指向同一提交 |

## 验证命令

```bash
git diff --check
git diff -- README.md
git merge-base --is-ancestor refs/heads/main refs/heads/v1
git ls-remote --symref origin HEAD refs/heads/main refs/heads/v1
git rev-parse refs/heads/v1
git branch -avv
git status --short --branch
```

用 Python 检查 README 的 Markdown 链接和 HTML 图片路径，并读入 JPEG 确认图像可解码。

## 下一步

已完成。

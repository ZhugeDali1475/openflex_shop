# 第一批清理报告

日期：2026-11-27

## 已归档

- `LLM_HIERARCHICAL_ROBOT_TASK_PLAN_CN.md`
- `ROBOOS_ROBOBRAIN_TUTORIAL_CN.md`
- `WORKSPACE_MAP_CN.md`
- `OpenFlex两级Skill与多货架闭环任务执行方案_20261114_104131.md`
- `EXPLORATORY_SEARCH_PICK_DELIVERY_PLAN_CN.md`
- `EXPLORATORY_SEARCH_PICK_DELIVERY_PHASE_A_AUDIT_CN.md`

归档位置和 SHA-256 见 `archive/manifest.csv`。

两份探索文档的可执行内容已经并入 `OPENFLEX_THESIS_MASTER_TASK_PLAN_CN.md` v2.0；归档副本保留逐次审计记录和失败证据。

## 已删除

- 仓库范围内的 `__pycache__/`、`.pytest_cache/`、`*.pyc` 和 `*.pyo`。这些文件由 Python/pytest 自动再生；清理后检查数量为 0。
- `.local_dependencies.zip.baiduyun.uploading.cfg`、`.openflex_models.zip.baiduyun.uploading.cfg`、`.supermarket_scene.zip.baiduyun.uploading.cfg`。它们是 2026-11-22 的上传临时状态文件，清理时没有发现上传进程。

## 未处理

v9 场景、冻结地图、`artifacts/`、模型、RoboOS/RoboBrain、虚拟环境、`openflex_maps/`、校准数据、比赛 submodule、源码、构建/安装目录和历史运行目录均未移动或删除。旧场景和旧地图仍有测试、审计或证据引用，待 v9 Nav2 和定位链复验后再单独处理。

## 验证

- `git diff --check`：通过。
- `bash -n scripts/run_robobrain25_gguf.sh scripts/run_roboos_gguf_validation.sh`：通过。
- known-map profile audit：通过，3 个静态资产、12 个观察位。
- 冻结 L1/E1 manifest audit：通过，36 项条件。
- known-map 回归测试：9 passed。
- 冻结地图审计：在临时副本上通过，21,252 点、32 个关键帧；原始地图 manifest 未被覆盖。
- `supermarket_scene` submodule commit：`fdd0b19059dbfd56331698f98dbcc48d7c5b3b6b`，未改变。

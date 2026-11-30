# 历史资料归档

这里保存不再作为当前启动入口的历史计划、阶段审计、教程和工作区说明。归档资料只读，不能作为 v9 毕业设计主线的默认启动说明。

当前入口只有：

- `README.md`
- `OPENFLEX_THESIS_MASTER_TASK_PLAN_CN.md`
- `OPENFLEX_PROJECT_ORGANIZATION_PLAN_CN.md`

恢复规则：先查看 `manifest.csv` 的原始路径、SHA-256 和引用说明，再把文件恢复到原路径；不要直接从归档文档复制旧脚本或旧启动命令运行。三份探索/阶段审计文档已经合并为根目录的 `OPENFLEX_THESIS_MASTER_TASK_PLAN_CN.md`，归档副本只用于追溯。大型场景、地图、模型和运行证据仍保留在原路径，待 v9 Nav2 和定位链完成后再单独审计。

`supermarket_scene/` 是 Git submodule，`openflex_ws/src` 中存在指向它和 `openflex_mujoco-1.0_basic/` 的符号链接，本次不移动、不删除。

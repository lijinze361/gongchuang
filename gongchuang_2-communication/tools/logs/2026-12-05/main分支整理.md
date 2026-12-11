# main 分支整理

2026-12-05 15:20（新加坡时间）

在独立工作树 `D:/my_project/gongchuang_ros2_main` 将本地 `main` 快进到 `origin/main`，随后合并 `exp/safety`、`exp/getobj`、`refactor/client` 和 `fix/approach`。其余已在 `main` 历史里的分支无需重复合并。投放测试继续留在 `exp/deliver`。

冲突以正式任务和 `getobj` 共用的方案为准。保留新版安全区调试、抓取复查和实车抓取配置（爪口右偏 50 px、打散直推 20 cm）。独立的旧靠近测试节点和 launch 从当前树移除，保留 `track_test_node` 与 `getobj_test_node`。合并历史保留了旧方案的提交。

```powershell
git fetch origin
git worktree add D:/my_project/gongchuang_ros2_main main
git merge --ff-only origin/main
git merge --no-ff --no-commit origin/exp/safety
git merge --no-ff --no-commit origin/exp/getobj
git merge --no-ff --no-commit origin/refactor/client
git merge --no-ff --no-commit origin/fix/approach
```

每次处理冲突和检查暂存差异后再提交。合并在本地完成，尚未推送。

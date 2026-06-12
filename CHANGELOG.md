# Changelog

这个文件用来记录每个版本改了什么、有没有改算法、有没有影响实机。

## [Unreleased]

### 当前状态
- 已建立版本迭代记录方案。
- 当前分支存在未提交代码改动，暂时不把这些改动合并进正式版本。

### 下一步建议
- 先确认 `HydroAllocator.cpp` 是否已经恢复到你认可的状态。
- 确认后再建立一个正式基线版本，例如 `v0.1.0-hydro-baseline`。

## [0.1.0-dev] - 2026-06-12

### Added
- 新增 `VERSION`，用于记录当前项目版本号。
- 新增 `CHANGELOG.md`，用于记录版本变化。
- 新增 `docs/versioning.md`，用于说明以后怎么做版本迭代。
- 新增 `.github/pull_request_template.md`，用于 GitHub 改代码前检查风险。

### Verification
- 只新增版本记录文件，没有修改控制算法。

### Rollback
- 如果不想保留本次版本记录文件，可以删除 `VERSION`、`CHANGELOG.md`、`docs/versioning.md` 和 `.github/pull_request_template.md`。

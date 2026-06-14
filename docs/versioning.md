# 版本迭代记录说明

这份说明只解决一个问题：以后每次改代码，都能清楚知道“改前是什么、改了什么、怎么恢复”。

## 一句话规则

每次动代码前，先建分支；每次改完，先看差异；确认没问题，再提交；稳定后，再打标签。

## 文件是干什么用的

- `VERSION`：当前项目版本号，只写一行。
- `CHANGELOG.md`：每个版本改了什么，用人能看懂的话记录。
- `.github/pull_request_template.md`：如果用 GitHub 提交代码，用这个表检查有没有动到算法、参数、话题和执行器。

## Git 里面几个东西分别是什么

- `commit`：一次保存。每次提交都会生成一个编号，例如 `9f7d570306`。
- `tag`：给某一次保存起名字。它像一个固定存档点，适合标记“修改前”“测试通过”“实机可用”。
- `branch`：一条继续修改的路线。它适合放一次任务，比如修某个模块、试某个算法。
- `diff`：比较两个版本哪里不一样。
- `show`：查看某个提交或标签里面到底改了什么。

## PX4 项目的标签命名规则

PX4 构建脚本会检查 Git 标签格式。标签不能随便叫 `v0.1.2-hydro-allocator-mode`，否则 `make matek_h743_dummy` 会失败。

本项目建议使用这种格式：

```text
v1.9.2-0.1.2
v1.9.2-0.1.2-dev
v1.9.2-0.1.2-alpha1
```

含义：

- `v1.9.2`：PX4 基础版本号，必须保留在最前面。
- `0.1.2`：我们自己的项目版本号。
- `-dev`、`-alpha1`：可选，表示开发版或试验版。

不要使用这种标签：

```text
v0.1.2-hydro-allocator-mode
v0.1.0-versioning
```

这些名字虽然好懂，但 PX4 构建脚本不接受。

## 分支名字里的 `fix` 是什么

`fix/hydro-allocator-mode` 里的 `fix` 只是命名习惯，表示“这个分支是用来修问题的”。它不是 Git 的特殊语法。

常见分支命名：

- `fix/xxx`：修 bug。
- `feat/xxx`：加新功能。
- `review/xxx`：检查、对比、评审代码。
- `restore/xxx`：恢复旧代码。
- `experiment/xxx`：试验性质，不确定是否保留。

例如：

```bash
git switch -c fix/hydro-allocator-mode
```

用法：新建并切换到 `fix/hydro-allocator-mode` 分支。
用处：把这次修改单独放在一条路线里，避免直接污染原来的工作分支。

## 什么时候打标签，什么时候建分支

标签负责“存档”，分支负责“干活”。

适合打标签的情况：

- 改代码之前，想留一个恢复点。
- 一个模块确认能用之后。
- 编译通过之后。
- 仿真通过之后。
- 实机验证通过之后。
- 准备给别人使用某一版代码时。

适合新建分支的情况：

- 要开始改一个模块。
- 要试一个不确定的算法。
- 要让 AI 帮你改代码。
- 要对比师兄代码。
- 要做可能影响实机的改动。
- 一次任务预计会有多次提交。

推荐实机代码修改流程：

```bash
git switch fly
git tag -a v1.9.2-0.1.4-alpha1 -m "Before HydroRateControl changes"
git switch -c review/hydro-rate-control
```

第一行用处：回到主要工作分支。
第二行用处：给修改前状态打一个存档点。
第三行用处：新建一条安全的任务分支，在里面改代码。

如果只打标签不建分支，也可以恢复代码，但所有修改都会直接堆在当前分支上。
如果新建分支，改坏了可以直接切回原分支，现场更干净。

## 常用查看命令

### 查看当前在哪个分支

```bash
git branch --show-current
```

用法：在仓库根目录运行。
用处：确认自己现在在哪条工作路线，避免在错误分支上改代码。

### 查看本地有哪些分支

```bash
git branch
```

用法：列出本地分支。
用处：看看现在有多少条本地开发路线。

### 查看本地和远程所有分支

```bash
git branch -a
```

用法：列出本地分支和远程分支。
用处：如果配合 GitHub 使用，可以看到 GitHub 上已有的分支。

### 查看所有标签

```bash
git tag
```

用法：列出标签名。
用处：看看有哪些存档点。

### 查看所有标签和说明

```bash
git tag -n
```

用法：列出标签名和标签说明。
用处：比 `git tag` 更清楚，能知道每个标签是干什么的。

### 查看当前提交上有哪些标签

```bash
git tag --points-at HEAD -n
```

用法：查看当前这版代码有没有标签。
用处：确认当前代码是不是某个正式存档点。

### 查看全部提交、分支、标签关系

```bash
git log --oneline --decorate --graph --all
```

用法：用一张文字图显示所有分支和标签关系。
用处：看清楚每个分支从哪里分出来、标签贴在哪个提交上。

## 常用对比命令

### 查看当前未提交改动

```bash
git diff
```

用法：比较当前工作区和最近一次提交。
用处：看你现在还没提交的代码到底改了什么。

### 只查看某个文件的未提交改动

```bash
git diff -- src/modules/hydro_allocator/HydroAllocator.cpp
```

用法：只看指定文件的变化。
用处：改某个模块时最常用，避免被其它文件干扰。

### 查看两个标签之间改了什么

```bash
git diff v1.9.2-0.1.2-alpha1 v1.9.2-0.1.2
```

用法：比较两个标签对应的代码。
用处：看“修改前”和“修改后”到底差在哪里。

### 只查看两个标签之间某个文件的变化

```bash
git diff v1.9.2-0.1.2-alpha1 v1.9.2-0.1.2 -- src/modules/hydro_allocator/HydroAllocator.cpp
```

用法：比较两个标签之间某个文件的变化。
用处：审核某个模块时最清楚。

### 查看某个分支相比另一个分支改了什么

```bash
git diff fly review/hydro-rate-control
```

用法：比较两个分支。
用处：看任务分支相对主工作分支改了哪些内容。

### 查看某个分支相比另一个分支多了哪些提交

```bash
git log --oneline fly..review/hydro-rate-control
```

用法：列出 `review/hydro-rate-control` 里有、`fly` 里没有的提交。
用处：准备合并或检查任务分支时使用。

### 查看某个提交具体改了什么

```bash
git show 9f7d570306
```

用法：把提交号换成你要查看的提交。
用处：检查某一次保存到底改了哪些代码。

### 查看某个标签对应的改动摘要

```bash
git show --stat v1.9.2-0.1.2
```

用法：把标签名换成你要查看的标签。
用处：快速看这个标签对应版本涉及哪些文件。

## 常用恢复命令

### 切到某个标签查看代码

```bash
git checkout v1.9.2-0.1.2-alpha1
```

用法：把工作区切到某个标签对应的代码。
用处：临时查看旧版本代码。
注意：这会进入游离 `HEAD` 状态，适合查看，不适合长期开发。

### 从某个标签新建分支继续开发

```bash
git switch -c restore-from-v0.1.2 v1.9.2-0.1.2-alpha1
```

用法：从某个标签创建一个新分支。
用处：如果你想从旧版本继续改代码，用这个方式比直接 `checkout` 标签更安全。

### 只恢复某一个文件

```bash
git checkout v1.9.2-0.1.2-alpha1 -- src/modules/hydro_allocator/HydroAllocator.cpp
```

用法：把指定文件恢复到某个标签时的状态。
用处：只想恢复一个模块，不想影响其它文件。

## 最常用命令速查

```bash
git branch
git tag -n
git status --short
git log --oneline --decorate --graph --all
git diff 标签1 标签2
git diff 分支1 分支2
git show 提交号
```

用处：这些命令基本覆盖了查看分支、查看标签、查看现场、比较版本、检查提交。

## 平时怎么改代码

### 第 1 步：确认当前在哪个分支

```bash
git branch --show-current
```

这是为了确认你不是在错误分支上改代码。

### 第 2 步：看现在有没有未提交改动

```bash
git status --short
```

这是为了知道现场干不干净。
如果已经有很多 `M` 或 `??`，说明有文件被改过，不要盲目提交。


### 第 3 步：开一个新分支

```bash
git switch -c fix/hydro-allocator-allocate-mode
```

这是为了把一次任务单独放起来。
以后出问题，就知道是哪一个分支引入的。

### 第 4 步：改代码前打一个临时基线标签

```bash
git tag -a v1.9.2-0.1.0-alpha1 -m "Before HydroAllocator allocate mode changes"
```

这是为了留一个“改代码前的存档点”。
如果后面改坏了，可以按这个点恢复。

### 第 5 步：改完后只看这次改了什么

```bash
git diff -- src/modules/hydro_allocator/HydroAllocator.cpp
```

这是最重要的一步。
不要听任何人解释，先看 `diff`。`diff` 里出现的东西，才是真正被改过的东西。

### 第 6 步：确认没问题再提交

```bash
git add <你修改的文件>     # 用来把修改过的文件加入暂存区，为下一步 git commit 做准备
git commit -m "提交说明"  # 用来提交暂存区的改动，并直接写提交说明
git add src/modules/hydro_allocator/HydroAllocator.cpp CHANGELOG.md VERSION
git commit -m "fix(hydro_allocator): update allocate mode outputs"
```

这是把这次改动封存成一个记录点。
以后可以用 `git show` 查这次到底改了什么。

### 第 7 步：稳定后打正式标签

```bash
git tag -a v1.9.2-0.1.1 -m "HydroAllocator allocate mode update"
```

这是为了标记一个你认可的版本。
以后可以说“实机测试用的是 v1.9.2-0.1.1”。

## 怎么恢复某个文件

如果只想恢复 `HydroAllocator.cpp`：

```bash
git checkout v1.9.2-0.1.0-alpha1 -- src/modules/hydro_allocator/HydroAllocator.cpp
```

意思是：只把这个文件恢复到那个标签时的样子，不动别的文件。

## 每次让 AI 改代码前的限制模板

以后可以直接复制这段给 AI：

```text
只允许修改：
src/modules/hydro_allocator/HydroAllocator.cpp

只允许修改：
Run() 中 allocate_mode 输出分支

禁止修改：
func()
J_func()
optim()
uORB 订阅和发布
参数定义
其它模块

修改后必须展示：
git diff -- src/modules/hydro_allocator/HydroAllocator.cpp
```

## 版本号怎么升

- 只修 bug：`0.1.0 -> 0.1.1`
- 加一个小功能：`0.1.0 -> 0.2.0`
- 大范围重构或实机版本：`0.x.x -> 1.0.0`

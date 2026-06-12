# 版本迭代记录说明

这份说明只解决一个问题：以后每次改代码，都能清楚知道“改前是什么、改了什么、怎么恢复”。

## 一句话规则

每次动代码前，先建分支；每次改完，先看差异；确认没问题，再提交；稳定后，再打标签。

## 文件是干什么用的

- `VERSION`：当前项目版本号，只写一行。
- `CHANGELOG.md`：每个版本改了什么，用人能看懂的话记录。
- `.github/pull_request_template.md`：如果用 GitHub 提交代码，用这个表检查有没有动到算法、参数、话题和执行器。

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
git tag -a v0.1.0-before-allocate-mode -m "Before HydroAllocator allocate mode changes"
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
git add src/modules/hydro_allocator/HydroAllocator.cpp CHANGELOG.md VERSION
git commit -m "fix(hydro_allocator): update allocate mode outputs"
```

这是把这次改动封存成一个记录点。  
以后可以用 `git show` 查这次到底改了什么。

### 第 7 步：稳定后打正式标签

```bash
git tag -a v0.1.1 -m "HydroAllocator allocate mode update"
```

这是为了标记一个你认可的版本。  
以后可以说“实机测试用的是 v0.1.1”。

## 怎么恢复某个文件

如果只想恢复 `HydroAllocator.cpp`：

```bash
git checkout v0.1.0-before-allocate-mode -- src/modules/hydro_allocator/HydroAllocator.cpp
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

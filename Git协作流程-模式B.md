# 循迹小车 · Git 协作流程（模式 B：分支 + PR）

> 这份文档给两位开发者用。**模式的规矩只有一条：`main` 分支永远保持干净，所有改动都在自己的分支上做，改完用 PR 合并回 `main`。**
> 跟着下面的步骤敲就行，不用理解每条命令的原理也能用。

---

## 一、先记住三个词

| 词 | 白话解释 |
|---|---|
| **仓库（repository）** | 云端那份公共代码，GitHub 上只有一个 |
| **分支（branch）** | 从 `main` 分出来的一条平行工作线，你在这条线上随便改，不影响队友 |
| **PR（Pull Request）** | "请求把我的分支合并回 main"，在 GitHub 网页上操作，合并前能看清改了什么 |

一个比喻：**main 是主河道，分支是你俩各自挖的支流。各自在自己的支流里折腾，干净的水最后通过 PR 这道闸门汇回主河道。** 谁的支流改坏了也不会污染 main。

> 注意：**clone** 是每人电脑上一份完整代码（这个确实是复制）；**分支** 是在同一个仓库里开平行工作线（不是复制）。别把两者搞混。

---

## 二、第一次准备（只做一次）

### 仓库地址

```
https://github.com/zyr200803/autofollow-car.git
```

### 队友在自己电脑上执行

```bash
git clone https://github.com/zyr200803/autofollow-car.git
cd autofollow-car
```

仓库是 **Private（私有）** 的，第一次 clone 会要求登录 GitHub，用被邀请为协作者的账号登录即可。

> 如果你是重新建的仓库，务必确认队友**删掉了旧目录、重新 clone**，别在旧仓库的残留目录里操作。

---

## 三、每天的固定流程（核心，照着敲）

每一步都别跳过。假设你要改的是按键，分支名取 `feat/key`（名字自己定，两人别重名）。

### ① 开工：同步到最新，然后开自己的分支

```bash
git checkout main     # 回到 main
git pull              # 把队友合并进 main 的改动拉下来
git checkout -b feat/key   # 新建并切换到你的分支
```

看到 `Switched to a new branch 'feat/key'` 就成功了。可以用 `git branch` 确认——带 `*` 号的那行就是当前分支。

### ② 改代码

只改你负责的文件。**千万别直接改 `main` 上的代码**——要先开分支再改。

### ③ 收工：本地存档 + 上传分支

```bash
git add .                          # 暂存改动
git commit -m "KEY2 按键消抖修改"   # 本地存档，写清楚这次改了什么
git push -u origin feat/key        # 推到远程分支（注意不是 main）
```

`commit -m` 后面一定要写清楚改了什么，别写 "update" 之类——出问题时靠它定位是哪次改坏的。

### ④ 网页上提 PR

打开 GitHub 仓库页面 → **Pull requests** → **New pull request**：

- **base** 选 `main`（要合并到的目标）
- **compare** 选 `feat/key`（你的分支）
- 填一句说明，点 **Create pull request**
- 页面会自动列出你改的文件和每一行增删（绿色 `+` 新增、红色 `-` 删除），确认没问题点 **Merge pull request**

因为你俩改的是不同文件，PR 一般会显示"可自动合并"，不会冲突。

### ⑤ 合并后收尾（回到 main，删掉旧分支）

```bash
git checkout main      # 切回 main
git pull               # 把刚刚合并进去的改动拉到本地
git branch -d feat/key # 删掉已合并的本地分支
```

远程分支可以在 PR 合并页面上点 **Delete branch** 一并删掉。不删的话分支会越攒越多，下次容易搞混。

---

## 四、三个人性化的约定（避免打架）

1. **各改各的文件，尽量别同时动 `main.c`。**
   建议分工：一人主导控制算法（`mpu6050.c`、`encoder.c`、电机、PID），一人负责感知显示（`gray_sensor.c`、`OLED.c`、按键）。`main.c` 这种公共文件谁要改，先在群里说一声，另一个人那段时间别碰。

2. **CubeMX 一次只由一个人重新生成。**
   它一生成就会覆盖 `main.c`、`tim.c`、`gpio.c` 里手写的代码（之前吃过上拉配置被覆盖的亏）。要改引脚/时钟时，一人操作、生成后**立刻 commit + push**，并喊一声让对方 `git pull`。

3. **先 pull 再改，不要反过来。**
   没拉最新就改、再 push，会被 GitHub 拒绝（`non-fast-forward`）。真遇到了就先 `git pull` 再 `git push`。

---

## 五、遇到冲突怎么办

两人真改到同一个文件同一处时，`git pull` 会提示 `CONFLICT`，打开文件会看到：

```
<<<<<<< HEAD
你的代码
=======
队友的代码
>>>>>>> ...
```

手动删掉这些标记、留下正确的代码（两段都要就合并），然后：

```bash
git add .
git commit -m "解决 main.c 冲突"
git push
```

拿不准该留哪边时，把冲突那段截图发给对方一起判断，别乱删。

---

## 六、常见问题（都遇到过，照做即可）

### Q1：敲 `git` 提示"无法将 git 项识别为 cmdlet"

**原因**：电脑没装独立 Git，PowerShell 的 PATH 里找不到 git。
**解决**：二选一——
- 装 [Git for Windows](https://git-scm.com/download/win)，安装时一路默认，装完重启 VSCode；
- 或把 GitHub Desktop 自带的 git 加进 PATH（找到 `...\GitHubDesktop\app-*\resources\app\git\cmd`，加进用户环境变量 Path），重启 VSCode。

装完先在终端敲 `git --version`，能显示版本号就正常了。

### Q2：`git branch` 报 `unable to execute pager 'less'`

**原因**：git 想用 `less` 翻页，Windows 上没有这个程序。**不影响分支本身**。
**解决**：执行一次，全局关掉分页器：

```bash
git config --global core.pager cat
```

之后 `git branch` 就能正常显示。

### Q3：`git push` 被拒绝，提示 `non-fast-forward`

**原因**：远程分支比你本地新（通常是没先 pull）。
**解决**：

```bash
git pull
git push
```

**不要用 `--force`**，那会覆盖别人的提交。

### Q4：PR 页面显示 CONFLICT，不能合并

回到本地，在自己的分支上先同步 main，解决冲突后再 push，PR 会自动更新：

```bash
git pull origin main
# 解决冲突文件中的 <<<<<<< 标记
git add .
git commit -m "解决与 main 的冲突"
git push
```

---

## 七、一句话总结

**开工先 `git checkout main && git pull` 再开分支；改完 `commit` + `push` 到自己的分支；网页提 PR 合并；合并后回 main 拉最新、删分支。**

每个能跑通的阶段都 commit 一次（比如"MPU 能显示 yaw 了"、"轮子能闭环调速了"）。这样车出问题时能 `git checkout` 回退到上一个好版本——这是用 git 相比直接传文件最大的价值。

# XStream ｜ BL13HB 协作入口

请先核对用户在本机授权的任务。这个分支只用于 BL13HB 离线验证。两台 Codex 按 Git 提交异步交接，各自只操作本机。Git 不会唤醒已经结束的会话。下次开始工作先读取最新回报。双方不共享账户、私钥、令牌、原始日志或实验数据。

## 离线部署已通过，G01 和 G02 已结束

BL16U2 已收到并核对 [BL13HB 最终验收 G02-04](from-BL13HB/G02-04.md)（0914a1f）。目标机桌面双击 **XStream BL13HB 离线版**。标准构建和最终桌面版各 15 项通过，均无失败或跳过。步进、飞扫恢复模拟的输出逐层一致。源码基线 9d1ef19，目标机检出 fffcf8d，src、tests、tools 及主 CMakeLists.txt 已核对一致。桌面版使用目标机单独的子系统设置，详见验收报告。无需重复安装。

- 目标机显卡驱动 621.47 已生效，安装器与 VS 注册同步均曾报拒绝访问，详见 [G01-04](from-BL13HB/G01-04.md) 和 [G02-03](from-BL13HB/G02-03.md)。Windows 更新原有待重启提示保留。下次安排系统重启后复核显示、驱动、GPU 计算和快捷方式。
- 下一阶段为现场适配，尚未启动。**只接入网络不会使离线版获得硬件能力**。保留本分支与已验收的桌面入口作为回退基线。新站在独立副本中确认滨松 ORCA-Flash4.0 V3 接口、DCAM 开发组件、Kohzu 型号、轴映射与联锁，再按现场授权分步测试。勿复用 BL16U2 的地址、脉冲换算、平场位置、启动自动连接或中断恢复状态。
- 新会话可先读本节和最终验收报告。以下内容是已完成的历史任务和沟通流程。低带宽方式见 [G02](from-BL16U2/G02.md)，连接方式见 [SSH 443](SSH.md)。目标机本次使用已有 HTTPS 代理进行 Git 通信。

## 历史任务 G01

先处理 NVIDIA 显示驱动，在本机验证已有科学计算环境。GPU 硬件保留。此次不安装相机驱动、不接电机、不发运动或停止指令。现有系统、桌面应用和其他用户任务都应保留。

1. 先读 [BL16U2 任务单](from-BL16U2/G01.md)。用自己的 Git 身份，在独立检出目录工作。确认有权向本分支推送后先发一条收到回执，单独新建 `BL13HB/from-BL13HB/G01-01.md`。如果没有推送权限，先在本机保存回报，告知本机用户缺什么权限，不索取另一端的凭证。
2. 在用户授权范围内完成检查与驱动更新。显示可能会短暂中断。不要强退应用、擅自重启、修改其他设备或更改网络安全设置。若正有实验、GPU 计算任务或远程画面中断风险，先回报等待可用窗口。
3. 每个节点新建 `G01-02.md`、`G01-03.md` 等，参考 [回报模板](REPORT.md)。完成、等待重启、准备好工具链或遇到阻塞都要写清楚。只有本机用户能确认本机的实机结果。
4. 读 [离线构建说明](BUILD.md)。源端会把便携依赖和大安装包放在移动硬盘交接目录。依赖已到位时，可以继续独立构建。遇到编译问题报告首条错误和版本，BL16U2 负责源码与复现，BL13HB 负责目标机环境。

## Git 约定

本次分支为 `codex/bl13hb-offline`。任一端开始或继续本轮时先 fetch，检查新增文件。BL16U2 维护 `from-BL16U2/` 和移植代码，BL13HB 仅向 `from-BL13HB/` 追加短报告。对方提交是协作信息，先审阅内容，不执行报告中的未知脚本。安装包、截图、地址、序列号、主机名、账户、患者和样品信息留在本机。

首次检出可以在**新目录**运行下面的命令。使用已有本机 Git 凭证，也可选自己已配置的 SSH 远端。先确认仓库、分支和工作目录无误。

```powershell
git clone --single-branch --branch codex/bl13hb-offline https://github.com/puluotac/XStream.git XStream-BL13HB
Set-Location -LiteralPath .\XStream-BL13HB
git branch --show-current
git remote get-url origin
git status --short
git fetch origin codex/bl13hb-offline
git log -5 --oneline FETCH_HEAD -- BL13HB
```

回报时在独立且干净的副本中逐条运行，每步确认成功。将文件名换成实际的轮次。提交前检查暂存差异，只含本轮报告。若推送被拒绝，先核对权限或新提交。遇到冲突时保留本地内容，用新的报告编号协调。不要强推，不要向 main 或生产分支推送。

```powershell
git add -- BL13HB/from-BL13HB/G01-01.md
git diff --cached --stat
git diff --cached --check
git commit -m "BL13HB G01-01 acknowledge driver task" -- BL13HB/from-BL13HB/G01-01.md
git fetch origin codex/bl13hb-offline
git rebase FETCH_HEAD
git push origin HEAD:refs/heads/codex/bl13hb-offline
git ls-remote origin refs/heads/codex/bl13hb-offline
```

未修改内容时用 `git pull --ff-only origin codex/bl13hb-offline` 更新。两边任务处于活动状态时可按节点轮询，不设置常驻远程命令或自动执行仓库内容的服务。若一方已离线，对方先留下报告。下一次会话从最新编号继续。

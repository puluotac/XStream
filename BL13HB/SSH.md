# BL13HB 连接 XStream 仓库

BL16U2 已验证 Windows OpenSSH 连接 GitHub 官方 SSH 443 端点。能否直连取决于 BL13HB 的网络策略与本机凭据。请先确认线站允许此连接。若本机 Git 已能正常读写目标仓库，可沿用现有方式。

1. 选择 BL13HB 自己已登记在 GitHub 且有该仓库写权限的密钥。首次使用请按 [GitHub SSH 指南](https://docs.github.com/zh/authentication/connecting-to-github-with-ssh) 为本机单独配置，由账户管理员通过 GitHub 正式页面登记公钥。无需传输 BL16U2 的密钥、口令或其他凭证。不要将任何密钥或令牌放入 Git。
2. 使用 [GitHub SSH 443 官方说明](https://docs.github.com/zh/authentication/troubleshooting-ssh/using-ssh-over-the-https-port) 中的主机名。首次连接时对照 [GitHub 公开的主机指纹](https://docs.github.com/en/authentication/keeping-your-account-and-data-secure/githubs-ssh-key-fingerprints)，不关闭主机密钥检查。
3. 在 PowerShell 测试用户认证和仓库读取。GitHub 成功认证后会提示不提供 shell，此时 ssh -T 返回 1 也可能正常。Git 读取成功不代表有写权限，以收到回执的实际推送为准。不要把认证输出中的账户名写回仓库。

```powershell
ssh -T -p 443 git@ssh.github.com
$repo = 'ssh://git@ssh.github.com:443/puluotac/XStream.git'
git ls-remote $repo refs/heads/codex/bl13hb-offline
```

首次克隆使用 `git clone --single-branch --branch codex/bl13hb-offline $repo XStream-BL13HB`。已有独立副本可以单独添加一个远端，不改其他项目的设置。若已存在同名远端请先核对。

```powershell
git remote add bl13relay $repo
git fetch bl13relay codex/bl13hb-offline
git log -4 --oneline FETCH_HEAD -- BL13HB
```

使用该远端时把协作入口中的 origin 改为 bl13relay。若权限未开通，先在本机记录回报，继续已获授权的离线工作。不要借用其他机器的身份。网络不通时使用移动硬盘中的 bundle 离线克隆，后续再配置独立远端。只读取回报，勿建立从 Git 自动执行脚本的后台服务。

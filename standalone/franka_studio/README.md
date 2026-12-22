# Franka Studio

Franka Studio 是单臂 Franka 的观测工作台。你可以切换固定外部与腕部视角、放大画面，
查看机械臂状态，并把任务描述整理成 `/rpent-task` 草稿。这里不执行真机动作，也不提交任务。

## 在控制电脑上运行

在原版 RPent Franka Dashboard（`127.0.0.1:8771`）运行的电脑上，用 Python 3.10 或更新版本启动 Studio：

```bash
cd standalone/franka_studio  # 如果已经在独立的网站仓库中，跳过此行
python3 server.py
```

打开 `http://127.0.0.1:8772/`。Studio 默认只监听本机，无需安装前端依赖。
可以用顶部搜索跳到相机、状态、草稿或观测记录。主画面右下角的暂停按钮只影响当前页面，
不会停止相机服务。快速访问卡片使用示意封面，实时画面以观测区的标识为准。
原版 Dashboard 或某路相机不可用时，Studio 会标明相应状态，不会把演示图当成实时画面。
在启动 Studio 的终端按 `Ctrl+C` 会停止 Studio，不影响原版控制台。

## 发布静态演示

把此目录的内容放在独立仓库根目录，`index.html`、`studio.css`、`studio.js`、`icon.svg`
与 `media/` 保持相对位置。可使用 GitHub Pages 从发布分支的根目录提供静态演示，
不需要部署 `server.py`，也不需要配置机器人。图片是为演示生成的产品渲染和场景示意，
不来自实际相机。静态站点不连接真机，不发送状态查询或运动指令。

在本机运行上述服务时，也能用 `http://127.0.0.1:8772/?demo=1` 查看同一个演示。

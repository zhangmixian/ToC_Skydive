# ToC_Skydive

本仓库用于存放 XW5800 机械臂控制台及与鼠标/截图控制 AI 配合使用的工作文件。

## 目录

- [`xw5800_panel/`](xw5800_panel/)：XW5800 左臂与左手 G3 的本机单步控制台（Python 后端 + 浏览器页面 + 离线测试与文档）。

## 快速开始

在 Linux 主机上：

```bash
cd xw5800_panel
./serve        # 离线模拟：http://127.0.0.1:8765/
./serve-live --check
```

实机预览与 bench 调试：

```bash
cd xw5800_panel
./serve-live                 # 只读预览
./serve-live --allow-steps --bench
```

详细准入、安全约束、网络要求与键盘/鼠标操作说明见 [`xw5800_panel/README.md`](xw5800_panel/README.md)、[`xw5800_panel/LIVE.md`](xw5800_panel/LIVE.md) 和 [`xw5800_panel/checks/ui.md`](xw5800_panel/checks/ui.md)。

仓库不包含工位腕距图、MotionControl 安装、ROS 运行时和现场标定/验收记录；这些运行资产留在工位本机，通过环境变量指定。

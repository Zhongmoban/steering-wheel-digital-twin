# 方向盘装配数字孪生

用浏览器复现一套六轴机械臂装配工位。从台面取料、经车架侧面送入方向盘、对准驾驶座前的安装位，最后机械臂空载退回。

![方向盘装配工作台预览](docs/workbench.jpg)

| 功能 | 操作 |
| --- | --- |
| 三维装配预览 | 播放、暂停、变速、拖动进度，切换正视和俯视 |
| 轨迹编辑 | 导入 TXT、JSON、JSONL，调整点位、关节角、速度和停留时间，导出 JSON |
| 工位布置 | 更改车架尺寸、位置及方向盘直径，设置保存在当前浏览器 |
| 设备同步 | 使用本机模拟验证往返流程，或接入 JAKA SDK 读取机械臂反馈 |

## 两分钟上手

安装 Python 3.8 或更新版本，在项目根目录运行。服务使用 Python 标准库，浏览器端依赖已随代码提供。

```bash
python app.py
```

打开 [本机工作台](http://127.0.0.1:3120/)，点击 **播放轨迹预览**。内置四点轨迹会展示取料、侧面进入、安装和退回。要体验设备反馈，选择 **本机模拟**，连接后选 **读取设备当前起点**，播放完整往返轨迹并勾选确认，再执行模拟轨迹。

Windows 用户也可用 **启动数字孪生.cmd**。已安装兼容的 Python 3.8 时，该入口会自动打开浏览器。

## 项目结构

| 路径 | 内容 |
| --- | --- |
| `web/` | 操作界面、Three.js 场景、机械臂运动学、车架和方向盘模型 |
| `app.py`、`controller.py` | 本机 HTTP 服务、模拟设备和 JAKA 会话 |
| `trajectory.py`、`reference/` | 点位格式、往返切分和四点示例 |
| `tests/` | 接口、轨迹和场景测试 |

## 接入现场设备

实机适配器需要 Windows x64、CPython 3.8 和对应的 JAKA SDK。依赖和模型放置说明见 [设备与 CAD 接入](vendor/jaka/README.md)。工作台只监听本机回环地址。

工位尺寸和取放动作是仿真设定，程序没有收到夹爪或装配成功信号。现场执行前需要确认实物标定、工作区和实体急停。

## 本地检查

```bash
python -m unittest discover -s tests
node --test tests/planner.test.mjs tests/workcell.test.mjs
```

## 第三方组件

浏览器端使用 [Three.js](https://github.com/mrdoob/three.js)，许可证随源码保存在 [THREE-LICENSE](web/vendor/THREE-LICENSE)。JAKA SDK 和 CAD 资产按其提供方的条款使用。

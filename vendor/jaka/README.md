# 设备与 CAD 接入

## JAKA SDK

将你持有的 Windows x64 版 `jkrc.pyd` 和 `jakaAPI.dll` 放在本目录。
实机连接使用 CPython 3.8 x64。若提示缺少 DLL，检查厂商 SDK 要求的 Microsoft Visual C++ 运行库。本项目已有的 SDK 版本使用 VC++ 2013 x64。

在工作台选择 **实体机械臂**，填入现场控制器地址。完成现场准备后使用含设备起点的完整预览。

## CAD 模型

仓库版使用程序生成的六轴机械臂示意外观。你持有对应 CAD 文件时，可以把 `base_link.STL` 和 `1.STL` 至 `6.STL` 放到 `web/models/jaka-zu12/`。文件名和大小写与 `web/models/jaka-zu12.json` 保持一致，刷新页面后会载入 CAD 外观。模型参考 [JAKA ROS 2 描述包](https://github.com/JAKARobotics/jaka_ros2)。

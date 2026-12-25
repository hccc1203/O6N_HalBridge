# Repository Guidelines

## 项目结构

- `docs/hal_bridge架构设计.md` 描述 O6N 的 HAL 边界、执行安全和 DDS 接口。
- `cmake/o6n-aarch64.cmake` 配置 ARM64 交叉编译。工作区 SDK 和构建产物分别放在 `.o6n-sdk/`、`build/`，均由 Git 忽略。

## 构建与运行

部署目标是 O6N 的 Debian 12 ARM64（glibc 2.36）。准备 Bookworm 交叉 SDK、ARM64 Cyclone DDS 开发库和可在开发机执行的 `idlc`，然后运行：

```sh
cmake -S . -B build/o6n -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=cmake/o6n-aarch64.cmake \
  -DCMAKE_BUILD_TYPE=Release
cmake --build build/o6n
file build/o6n/dds_hello
```

首条命令配置工具链，第二条生成 IDL 类型并编译，最后一条检查产物架构。SDK 位于其他目录时，配置时传入 `-DO6N_SDK_ROOT=/path/to/sdk`。

## 代码风格

沿用现有示例的四空格缩进。C++ 局部变量和函数名使用小写下划线风格，IDL 结构体使用大驼峰命名。修改消息结构时编辑 `.idl` 源文件，类型代码由构建生成。

添加口语化中文注释，在回答用户问题时说人话。

## 测试与提交

目前使用 DDS 冒烟验证。将程序和 ARM64 运行库部署到板端，在两个终端分别运行 `./dds_hello sub` 和 `./dds_hello pub`，确认两端均输出 `Hello World from O6N` 并正常退出。

Git 历史使用简短中文动宾标题，例如「新增架构设计」。提交时概括改动目的。PR 说明改动范围及验证结果，涉及 DDS 接口或板端依赖时注明兼容性影响。

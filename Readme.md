# hi1620-plat

华为鲲鹏 920（Hi1620）片上基础平台外设的非官方 Windows ARM64 驱动合集，基于 KMDF 1.33。

## 包含的驱动

| 驱动 | ACPI Hardware ID | 框架 / 说明 |
| --- | --- | --- |
| `hisi0181` | `ACPI\HISI0181` | DW APB GPIO 控制器（GpioClx，每 bank 32 脚，保护未占用引脚如 GED1） |
| `hisi02a2` | `ACPI\HISI02A2` | Synopsys DW APB I2C 控制器（SpbCx 1.1 总线驱动，并暴露仅限管理员的 Raw PDO 诊断接口 `PLAT_I2C_DIAG` 供 `platctl i2c/spd/sfp/ec` 使用；支持 100k/400k/1M 及 RX8900/SC16IS750） |
| `hisi0173` | `ACPI\HISI0173` | Synopsys DW APB SSI SPI 控制器（SpbCx 1.1 总线驱动，并暴露仅限管理员的 Raw PDO 诊断接口 `PLAT_SPI_DIAG` 供 `platctl spi` 使用；优先 GPIO CS，无 `GpioIo` 时回退原生 CS0） |
| `hisi0351` | `ACPI\HISI0351` | Hi1620 IMU 邮箱 / 华为定制 SCMI 与 Windows Thermal Zone 驱动（分权访问：普通已认证用户只读信息/传感器，管理员可调用 `raw`；在 W510 原厂 BIOS 1.00 下，IMU 未启用主机侧 SCMI 厂商传感器协议，返回 `-1 NOT_SUPPORTED`——W510 IMU 通过内部 I2C4 从地址 `0x2C` 向 EC 提供温度——此时驱动正常启动并优雅报告 0 个传感器） |
| `hisi0343` | `ACPI\HISI0343` | HiSilicon SFC v3xx SPI NOR Flash 控制器（Phase 1 严格只读，仅管理员可访问，支持旺宏 1.8V `MX25U` 如 W510 16 MiB `C2 25 38` 及美光高容量 JEDEC 编码，配合 `platctl sfc`） |

## Quick Start

没有 WHQL 签名，装之前先开测试签名（重启生效）：

```cmd
bcdedit /set testsigning on
```

安装或临时加载（以下路径指编译输出的驱动包目录，例如 `ARM64\Release\<driver>\`；建议先装 GPIO / I2C / SPI 总线驱动）：

```cmd
pnputil /add-driver ARM64\Release\hisi0181\hisi0181.inf /install
pnputil /add-driver ARM64\Release\hisi02a2\hisi02a2.inf /install
pnputil /add-driver ARM64\Release\hisi0173\hisi0173.inf /install
pnputil /add-driver ARM64\Release\hisi0351\hisi0351.inf /install
pnputil /add-driver ARM64\Release\hisi0343\hisi0343.inf /install
:: WinPE 下直接用 drvload 对应输出包中的 inf 即可
```

### 访问权限模型

- **`hisi0351`（分权访问）**：INF SDDL 为 `D:P(A;;GA;;;SY)(A;;GA;;;BA)(A;;GR;;;AU)`。普通已认证用户（`AU`）可以只读调用 `platctl scmi info`、`sensors` 及 Thermal Zone 查询；原始邮箱透传 `IOCTL_PLAT_SCMI_RAW_XFER`（`platctl scmi raw`）仅限管理员（`BA`/`SY`）且严格拦截 eFuse（`0x84`/`0xC5`）及非白名单协议。
- **`hisi0343`（仅管理员）**：INF SDDL 为 `D:P(A;;GA;;;SY)(A;;GA;;;BA)` 并在驱动内校验管理员令牌，Phase 1 仅开放只读 SPI NOR 命令。
- **`hisi02a2` / `hisi0173`（SpbCx 总线驱动 + 诊断 Raw PDO）**：总线 FDO 沿用 WDK SpbCx 1.1 默认设备安全策略，由外设功能驱动通过 Resource Hub 访问；同时各暴露仅限管理员（`SY`/`BA`）的 Raw PDO 诊断接口（`PLAT_I2C_DIAG` / `PLAT_SPI_DIAG`），供 `platctl i2c`、`platctl spi`、`platctl spd`、`platctl sfp` 与 `platctl ec` 使用。

自己编译（需要 VS 2022/2026 + WDK 10.0.26100/28000，并把 `platctl` 放在同级目录 `..\platctl` 以提供公共 IOCTL 头文件）：

```powershell
msbuild hi1620-plat.sln /p:Configuration=Release /p:Platform=ARM64
```

纯 C 离线单测（`test_hisi0181` + `test_hisi02a2` + `test_hisi0173` + `test_hisi0351` + `test_hisi0343`）：

```cmd
:: Windows (Developer Command Prompt, nmake + cl)
cd tests && nmake /nologo /f Makefile.nmake test
```

```bash
# Linux / WSL (gcc + qemu-aarch64)
make -C tests test test-arm64
```

装好上述驱动后，可以用配套工具 [platctl](../platctl/Readme.md) 查看 SCMI 传感器、只读读取 SPI NOR Flash，以及执行 I2C / SPI / SPD / SFP / W510 EC 诊断。

## 开源协议

`AGPL-3.0-or-later`，详见 [LICENSE](LICENSE)。

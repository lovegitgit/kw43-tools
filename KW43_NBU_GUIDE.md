# KW43 NBU 纯 COM/ISP 自动化烧录工具指南

本仓库提供面向 NXP FRDM-KW43 的纯 COM/ISP 自动化 NBU（Narrow Band Unit）固件更新工具 **`kw43_nbu_flash.py`** 及配套测试固件。工具全程调用 `spsdk` 原生 Python API，无需 J-Link，无需外部 `blhost` 子进程。

> **官方流程来源**
> 本工具实现的 NBU 更新机制严格遵循 NXP 官方文档：
> [FRDM-KW43 Getting Started — Program NBU Firmware](https://mcuxpresso.nxp.com/mcuxsdk/latest/boards/Wireless/frdmkw43/gettingStarted/topics/program_nbu_firmware.html)
> 核心步骤包括：通过 ISP 读取 CMPA `IFR[0x01000334]` 解码 `NBU_UPDATE_IMG_ADDR`、将签名 `.sb4` 镜像写入暂存区，并由主核调用 ROM API（`0x14847000 -> runBootloader(&0xEB200200)`）触发 BootROM 验签搬运至 Flash `0x0`。

---

## 1. 仓库文件清单与版权说明

### 1.1 本仓库包含文件

| 文件 | 说明 |
| :--- | :--- |
| `kw43_nbu_flash.py` | 主控脚本：自动探测芯片真实地址、跳过 `0xFF` 空洞直接两段式 COM/ISP 烧录 NBU 与可选主核应用（可选 `-o` 导出单文件 Combo） |
| `nbu-trigger.bin` | 主核自触发辅助固件：启动后自动调用 ROM API `0xEB200200` 触发 NBU 更新，无需串口按键交互 |
| `wireless_uart_bm.elf` | 示例验证应用（ELF）：脚本在内存中自动提取纯净 FLW 段烧录（不生成中间 `.bin`），启动时自动打印当前 `NBU Version`，并集成 LVD 软件冷复位 |
| `KW43_NBU_GUIDE.md` | 本文档 |

### 1.2 未包含文件（版权与 NDA 规避）

为规避版权与 NDA 风险，本仓库**不包含**任何 NXP 专有二进制或受限文档，使用者需自行从官方渠道准备：

- **NBU 加密签名固件（`*.sb4`）**：如 `kw43_nbu_ble_hosted.sb4`，请从 NXP MCUXpresso SDK 的 `middleware/wireless/ble_controller/bin/` 目录获取。
- **IFR0 配置文件（可选）**：如 `kw43IFR0LOCAnchor.bin`，仅在全新空片或需初始化 CMPA `NBU_RECOVERY_IMG_ADDR` / `NBU_UPDATE_IMG_ADDR` 时需要，请联系 NXP 技术支持或参考官方 SDK 包获取。
- **芯片参考手册（Reference Manual）**：请从 NXP 官网登录授权账号下载。

---

## 2. KW43 Flash、FLW 与 IFR/CMPA 布局

### 2.1 Flash 物理与 FLW 逻辑映射（总容量 1.5 MiB / `0x180000`，扇区大小 8 KiB / `0x2000`）

KW43 的主核（Core 0）代码链接在 TRDC Flash Logical Window（FLW）`0x00800000`，上电时由 BootROM 根据已安装的 NBU 镜像大小按 **32 KiB（`0x8000`）** 粒度动态设置硬件物理起点（`TRDC_FLW_ABASE`）：

| 物理 Flash 地址 | 逻辑地址 / 访问属性 | 说明 |
| :--- | :--- | :--- |
| `0x00000000 ~ (FLW_BASE - 1)` | ISP 读写受保护（返回 `0x27d8 Memory Range Invalid`） | NBU（Core 1）运行区；大小随 NBU 版本变化（例如 288 KiB 对应 `0x48000`，352 KiB 对应 `0x58000`） |
| `FLW_BASE` 起 | `0x00800000`（FLW 窗口） | 主核应用物理起点；Combo 阶段放置 `nbu-trigger.bin`，App 阶段放置主核固件 |
| `NBU_UPDATE_IMG_ADDR`（通常 `0x00080000`） | 由 CMPA `IFR[0x01000334]` 指定 | `.sb4` 暂存 / 恢复区，供 BootROM 验签解密后搬运至物理 `0x00000000` |
| `0x11002000 ~ 0x110037FF` | CMPA 只读映射 `0x01000000` 起（长度 `0x1800` / 6 KiB） | IFR0 配置区（`flash-erase-all` 不会擦除 IFR0） |

#### 为什么必须按 32 KiB (`0x8000`) 步进探测物理地址（而不是写 FLW `0x00800000` 或按 4 KiB 步进）？

1. **`blhost` / BootROM ISP 仅接受物理 Flash 地址**：FLW（`0x00800000`）是给主核总线访问用的逻辑重映射窗口；J-Link / IDE 之所以能直接烧 `0x00800000`，是因为 J-Link Flash Loader 在内部做了 FLW 到物理地址的换算，而 ROM ISP 底层直接调用 FMU，写 `0x00800000` 会返回 `Memory Range Invalid`。
2. **`TRDC_FLW_ABASE` 硬件寄存器决定 32 KiB 最小粒度**（见 `PERI_TRDC.h`）：

| 寄存器字段 | 位域 (MSB -> LSB) | 掩码 / 偏移 | 硬件含义 |
| :--- | :--- | :--- | :--- |
| `TRDC_FLW_ABASE.ABASE_L` | `[21:15]` | `0x3F8000` / `SHIFT=15` | FLW 物理基址有效位，最小步进 **`1 << 15 = 0x8000 = 32 KiB`** |
| 保留低位 | `[14:0]` | — | 硬件固定为 `0`，因此 FLW 起点无法对齐在非 32 KiB 的 4 KiB / 8 KiB 边界上 |

3. **面向未来 NBU 体积变化的探测范围**：`kw43_nbu_flash.py` 按 `0x8000`（32 KiB）步进，从 **`0x00030000`（192 KiB，180 KiB 之后的首个 32 KiB 边界）** 一路探测至 **`0x00070000`（448 KiB）**，首个通过 ISP `read-memory` 返回可读的地址即为当前真实的 `FLW_BASE`。在 NBU 更新完成后烧录 `--app` 时，脚本会**重新探测更新后的新 `FLW_BASE`**，兼容未来更小或更大体积的 NBU 固件。

### 2.2 CMPA/IFR NBU 地址解码规则（MSB -> LSB）

| 字段 | CMPA 偏移 | 位域 (MSB -> LSB) | 位宽 | 解码公式 |
| :--- | :--- | :--- | :--- | :--- |
| `NBU_RECOVERY_IMG_ADDR` | `0x01000330` | `[31:11]` | 21-bit | `((word >> 11) & 0x1FFFFF) * 0x1000` |
| `NBU_UPDATE_IMG_ADDR` | `0x01000334` | `[31:11]` | 21-bit | `((word >> 11) & 0x1FFFFF) * 0x1000` |

> 示例：若 `IFR[0x01000334] = 0x00040001`，提取 `[31:11]` 得 `0x80`，`0x80 * 0x1000 = 0x00080000`。

---

## 3. `kw43_nbu_flash.py` 工作流程与使用方式

### 3.1 环境依赖（Windows 推荐环境）

- **操作系统**：Windows 10 / 11（已实测配合 FRDM-KW43 板载 MCU-Link VCom Port 串口 `460800` bps 稳定工作）
- **Python**：Python 3.10+（需将 `python` 与 `pip` 加入系统 `PATH`）
- **NXP `spsdk`**（提供原生 `MbootUARTInterface` / `McuBoot` Python API，无需单独下载 `blhost.exe`；已实测 `spsdk 3.14.0`）
- **`pyserial`**（用于复位后切换 `115200` 实时监听 `nbu-trigger.bin` 启动日志，安装 `spsdk` 时通常会作为依赖自动安装）

Windows PowerShell 安装与校验命令：

```powershell
# 安装或升级 NXP SPSDK 与 pyserial
pip install -U spsdk pyserial

# 校验依赖与版本
python -c "import spsdk, serial; print('spsdk:', spsdk.__version__)"
```

> **Windows 串口确认**：通过 `J28` USB 连接 FRDM-KW43 后，在 Windows **设备管理器 -> 端口 (COM 和 LPT)** 中确认板载 **MCU-Link VCom Port (COMx)** 的端口号（例如 `COM15`），并在运行脚本前关闭占用该 COM 口的串口助手。

### 3.2 自动化执行流程

```mermaid
flowchart LR
    A["1. 连ISP/读IFR\n试读 0x0"] --> B{"0x0空片?"}
    B -- "是" --> C1["恢复地址0x80000\n探 FLW_BASE"]
    B -- "否" --> C2["解码更新地址\n32K探 FLW_BASE"]
    C1 --> D{"dry-run?"}
    C2 --> D
    D -- "是" --> E1["打印计划退出"]
    D -- "否" --> E2["2. 全擦/写trigger\n写.sb4 + reset"]
    E2 --> F["3. 115200确触发\n轮询ISP等安装"]
    F --> G{"--app?"}
    G -- "否" --> H1["完成"]
    G -- "是" --> H2["4. 重探FLW_BASE\n局部擦写App"]
```

### 3.3 常用命令

进入 ISP 模式（FRDM-KW43：按住 `SW2` 插上 `J28` USB，随后松开 `SW2`）后执行：

```powershell
# 1. 只读探测真实地址并打印分段烧录计划（不擦除、不写入、不复位），加 -v 查看每条 ISP 指令与响应
python .\kw43_nbu_flash.py -f .\kw43_nbu_ble_hosted.sb4 -p COM15,460800 --dry-run -v

# 2. 一键烧录 NBU 固件（默认跳过中间 0xFF 空洞直接分两段写入，零多余文件）
python .\kw43_nbu_flash.py -f .\kw43_nbu_ble_hosted.sb4 -p COM15,460800

# 3. 烧录 NBU 后接着烧录验证应用（直接传 .elf，脚本在内存中自动提取 FLW 段，不生成中间文件；亦支持 raw .bin）
python .\kw43_nbu_flash.py -f .\kw43_nbu_ble_hosted.sb4 -p COM15,460800 --app .\wireless_uart_bm.elf

# 4. 烧录全过程开启详细 ISP 指令追踪 (-v)
python .\kw43_nbu_flash.py -f .\kw43_nbu_ble_hosted.sb4 -p COM15,460800 --app .\wireless_uart_bm.elf -v
```

### 3.4 常用命令行参数

| 参数 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `-f, --sb4` | `kw43_nbu_ble_hosted.sb4` | 待更新的 NXP 官方 NBU `.sb4` 文件路径 |
| `--trigger` | `nbu-trigger.bin` | 主核自触发辅助固件路径 |
| `-p, --port` | `COM15` | ISP 串口号，支持 `COM15,460800` 简写 |
| `-b, --baudrate` | `460800` | ISP 波特率（未在 `-p` 中指定时生效） |
| `--app` | 无 | 可选：NBU 更新完成后继续烧录的主核应用（支持 `.bin` 或 `.elf`） |
| `--dry-run` | 关闭 | 连 ISP 只读探测真实基址与 `IFR[0x01000330/0x01000334]`，打印布局后退出，不擦不写 |
| `-o, --output` | 无（不生成） | 可选：显式导出带 `0xFF` 填充的单文件 Combo `.bin`（默认不生成，ISP 直接分两段写以节省约 40% 传输量） |
| `-v, --verbose` | 关闭 | 运行期实时缩进打印每条等效 `blhost` 指令（`>>>`）与响应结果（`<<<`） |
| `--ifr0` | `kw43IFR0LOCAnchor.bin` | 可选 IFR0 配置文件；文件存在时先读后判，一致则自动跳过写入 |
| `--skip-ifr0` / `--force-ifr0` | 关闭 | 跳过 IFR0 检查 / 强制擦写 IFR0 |
| `--base-addr` / `--sb4-addr` / `--app-addr` | 自动探测 | 显式覆盖物理地址（同时指定 `--dry-run`、`--base-addr`、`--sb4-addr` 时可纯离线生成） |
| `--wait-seconds` | `15` | 确认触发后轮询 ISP `get-property 1` 等待 BootROM 完成安装的最大超时秒数（收到回复即立刻继续） |
| `--monitor-baudrate` | `115200` | 监听 `nbu-trigger.bin` 启动日志的串口波特率 |

> **为何支持直接传 `.elf` 给 `--app`？**
> KW43 无线工程的 `.elf` 同时包含 FLW 段（`0x00800000` 起）与物理 NVM / 共享 RAM 段（`0x00176000` / `0x2002xxxx`），直接用 `objcopy -O binary` 会产生约 511 MiB 的空洞填充。脚本内置 ELF32 解析器，直接在内存中提取 FLW 区间（`0x00800000..0x0097FFFF`）内的 `PT_LOAD` 段送入 ISP 烧录，**不落盘生成中间 `.bin` 文件**。

---

## 4. 配套固件说明

### 4.1 `nbu-trigger.bin`（主核自触发辅助固件）

基于 MCUXpresso SDK `frdmkw43_hello_world` 改造，逻辑与官方触发流程一致但去除人工串口按键等待：

1. 初始化硬件后延时 **1.5 秒**（`SDK_DelayAtLeastUs(1500000U, SystemCoreClock)`），确保主机脚本有充足时间关闭 ISP（`460800`）并以 `115200` 打开串口捕获日志。
2. 打印 `MCUX SDK version`、`CMC0->SRS` 以及 `[NBU] Triggering BOOTLOADER_ForceNBUUpdate (0xEB200200)...`。
3. 延时 `50ms` 刷空 UART TX FIFO 后，调用官方 ROM API 触发更新：
   ```c
   typedef struct
   {
       void (*runBootloader)(void *arg);
   } bootloader_api_tree_t;

   #define BOOTLOADER_API_TREE_POINTER ((const bootloader_api_tree_t *)0x14847000u)
   #define NBU_ROM_UPDATE_ARG          (0xEB200200u)

   uint32_t value = NBU_ROM_UPDATE_ARG;
   BOOTLOADER_API_TREE_POINTER->runBootloader(&value);
   ```

### 4.2 `wireless_uart_bm.elf`（验证固件）

基于 MCUXpresso SDK `wireless_uart_bm` 构建，配合 `--app .\wireless_uart_bm.elf` 直接由脚本在内存中提取 FLW 段烧录，包含两项实用改动：

1. **启动打印 NBU 版本**：在 `BluetoothLEHost_AppInit()` 中调用 `PLATFORM_GetNbuInfo()`，烧录不同版本的 NBU `.sb4` 后重启运行 `wireless_uart_bm`，`115200` 调试串口会直接输出对应版本号，用于直观确认跨版本 NBU 升级/降级结果：
   ```text
   # 烧录 SDK 26.06 NBU (352 KiB) 后启动输出示例
   NBU Version: 1.9.35 (build 0)

   # 烧录 SDK 26.09 NBU (288 KiB) 后启动输出示例
   NBU Version: 1.9.38 (build 0)
   ```
2. **温复位自动转 LVD 冷复位**：
   - KW43 的 NBU 仅由 BootROM 在冷启动时启动并发送 RPMSG Ready 握手事件；使用 J-Link / 温复位仅复位 Core 0 时，Core 1 不会重发 Ready 导致主核卡死在 `PLATFORM_InitMulticore()`。
   - 固件启用 `gAppForceLvdResetOnResetPinDet_d = 1`，在 `PLATFORM_ForceLvdResetFromResetPin()` 中检测 `CMC0->SRS` 为 `PIN | SW | DAP` 温复位（且非 `POR | LVD | WAKEUP`）时，自动关闭 Radio 域并触发软件 LVD 冷复位（等效 POR），使 NBU 与主核干净同步启动。
   - **GDB 单步调试提示**：LVD 复位会断开当前 SWD 会话；若需单步调试，可在完成一次冷启动后使用 Attach 模式附着，或在调试期间临时关闭 `gAppForceLvdResetOnResetPinDet_d`。

---

## 5. 常见问题排查

| 现象 | 原因 | 处理方式 |
| :--- | :--- | :--- |
| `SPSDKPermissionError: Could not open port 'COMx'. Access denied.` | 串口被其他终端软件（如串口助手/MobaXterm）占用 | 关闭占用该 COM 口的程序后重试 |
| 触发阶段反复多次打印 `Triggering BOOTLOADER_ForceNBUUpdate` | 暂存区 `.sb4` 签名非法或损坏，被 BootROM 立即拒绝并复位重跑 `nbu-trigger.bin`（原 NBU 保持完好） | 确认使用的是 NXP 官方原厂签名的 `.sb4` 文件 |
| `-v` 模式下探测 `0x00048000` / `0x00050000` 返回 `10200 (0x27d8) Memory Range Invalid` | 正常现象：当板内 NBU 占 352 KiB 时，`0x00048000` / `0x00050000` 处于 NBU 保护区内，脚本会继续向后探测并自动定位到 `0x00058000`（默认模式下已屏蔽 `spsdk` 内部告警日志） | 无需处理，脚本会自动继续完成烧录 |
| `blhost reset` 后串口未自动输出 | 部分场景下 `SW2` 进入的 ISP 状态未因软复位退出 | 按一下板载 `SW1`（Reset）或不按 `SW2` 拔插 USB，脚本会在监听窗口内自动捕获触发日志 |
| 想在刷机前先确认芯片真实地址 | 避免误擦除或不确定板内当前 NBU 布局 | 先运行 `--dry-run -v` 只读探测并检查输出的地址布局 |

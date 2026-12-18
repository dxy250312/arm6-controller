# 六轴串口机械臂 · C 控制库与树莓派桌面控制台

按海灵智电 ASCII 总线舵机协议表实现。包含独立于操作系统的 C11 控制库、Linux 串口驱动、命令行工具、GTK 3 六轴图形界面，以及模拟模式和测试。

默认使用模拟模式。接入实物前请检查电源、机械限位和舵机 ID，并准备独立的硬件急停。详见[验证记录](docs/VALIDATION.md)。

## 1. 在树莓派上编译

将项目整个目录复制到树莓派。使用带桌面的 Raspberry Pi OS；GUI 需要在树莓派桌面、VNC 桌面或有效的图形会话里运行。

```sh
sudo apt update
sudo apt install -y build-essential cmake pkg-config libgtk-3-dev python3
cd arm6-controller
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
ctest --test-dir build --output-on-failure
./build/arm6_gui --config config/arm6.conf
```

只有命令行或无桌面时，可以不安装 GTK 开发包，构建可移植库与命令行工具。图形界面使用 **GTK 3 原生 C API**，通过 GDK 支持 X11/Wayland，不需要浏览器或 Web 服务。[GTK 文档](https://docs.gtk.org/gtk3/)

## 2. 先在模拟模式调试界面

默认不打开串口。连接模拟设备后调整六个滑条或数字框，可观察目标角度、模拟位置与发出的协议命令。启用输出本身不会使机械臂移动；启用后需要再次调整目标。

```sh
./build/arm6_cli --config config/arm6.conf status
./build/arm6_cli --config config/arm6.conf move 1 15 500
./build/arm6_cli --config config/arm6.conf pose 0 10 -10 0 0 0 800
./build/arm6_cli --config config/arm6.conf stop
```

这里的 `move 1` 指第 1 个轴，实际舵机 ID 由配置映射。`P` 是协议位置数值；本项目不会把它直接当成度数。

## 3. 配置真实机械臂

先将 USB 转总线板接到树莓派 USB 接口，舵机按其规格使用外部电源。USB 是通信连接，不能据此认定它能为六个舵机提供所需电流。此项目操作的是转接板串口，不是在树莓派 GPIO 上生成 PWM。

检查系统分配的串口及权限：

```sh
ls -l /dev/serial/by-id/ /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
id
# 若当前用户没有串口访问权限，加入组后重新登录：
sudo usermod -aG dialout "$USER"
```

编辑 [config/arm6.conf](config/arm6.conf)：

```ini
device=/dev/ttyUSB0
baud=115200
timeout_ms=250
duration_ms=300
calibrated=0
# 轴号=舵机ID,最小角度,最大角度,最小P,最大P,反向(0/1)
axis1=1,-90,90,500,2500,0
```

配置里必须保留 `axis1` 到 `axis6` 全部六行及其他字段。六个 ID 必须互不相同。重复字段、未知字段、非法数值、重复 ID 或缺失字段会导致加载失败，不会悄悄回退到可运动的默认值。

**示例中的 ID 1–6、115200 波特率、±90°和 P500–2500 都只是可运行的模拟配置，不能视为已确认的硬件参数。** 给定表格列出了波特率档位和工作模式，但没有标出六个已安装舵机的当前 ID、当前波特率、当前模式以及 P 到角度的端点关系。

每个关节需依据实际舵机和装配情况填写两个角度/位置端点与机械限位；转动方向相反时设置 `reversed=1`。控制库只接受配置范围内的目标，不会静默截断越界角度。角度换算为：

```text
u = (目标角度 - 最小角度) / (最大角度 - 最小角度)
如果 reversed=1，则 u = 1-u
P = round(最小P + u × (最大P - 最小P))
```

确认六轴配置后再将 `calibrated=1`。它表示操作者已经确认参数，程序不能自行判断机械限位是否真实可靠。需要位置控制的机械臂应确认舵机处于合适的位置模式；不要把持续旋转模式当成绝对角度模式。

真实串口读位置和软件停止无需开启校准标记：

```sh
./build/arm6_cli --config config/arm6.conf --hardware status
./build/arm6_cli --config config/arm6.conf --hardware stop
# 校准完成后才允许下面的实际运动：
./build/arm6_cli --config config/arm6.conf --hardware move 1 5 1000
```

界面中选择真实串口模式、设备与波特率并连接，然后显式启用输出。连接、重连、读位置、启用输出都不会自动归零或自动执行旧目标。通信失败后，界面会关闭输出并丢弃待发送目标。

## 4. 界面与停止行为

- 六轴独立滑条和数字角度输入；目标角度与读回角度分开显示。
- 拖动目标合并为每轴最新值，每轴最多约 10 Hz 更新；串口通信在工作线程进行，实际频率也受波特率限制。
- 软件停止发送 `#255PDST\r\n`，清除尚未下发的目标并关闭输出。
- 运动命令和广播命令没有应答；“写入成功”只代表串口层接受了数据，不能证明舵机到位。
- 停止可优先于排队的普通命令，但不能撤回已经在线路上传输的字节，也受正在进行的串口事务超时限制。软件停止不能替代物理断电或硬件急停。
- 不会自动卸力：机械臂有负载时卸力可能导致关节下落。

协议没有提供可确认的多轴同步启动机制，`arm6_move_all()` 会先验证全部目标，再按轴顺序发送。相同的运行时间不代表六轴同时起动。此项目控制关节角度，不包含逆运动学、路径规划或碰撞检测。

## 5. 库分层与移植

```text
include/arm6.h            协议、回包、角度换算、六轴控制 API
src/arm6.c               可移植 C11 核心，不依赖 Linux / GTK
include/arm6_config.h     六轴配置结构
src/arm6_config.c        配置解析与保存
src/arm6_serial_linux.c  Linux termios/poll 串口传输
src/arm6_cli.c           命令行/模拟工具
src/arm6_gui.c           GTK 3 桌面界面
tests/                  核心、配置和 Linux 伪终端测试
examples/portable_demo.c 单片机移植接口示例
```

先使用可移植核心时，只需编译 `src/arm6.c` 并提供 `arm6_bus_t` 三个回调：完整写入、按行读取、清除旧输入。DMA、中断、HAL UART 或其他 MCU SDK 可封装在这些回调中。回调返回值和超时约定写在头文件中。核心不创建线程，也不隐式重试指令；共享一条总线时由调用者串行化完整事务。

迁移到 Linux 后，仅替换为 `arm6_serial_open()` / `arm6_serial_bus()`，上层角度控制 API 不变。Linux 串口采用非阻塞 IO 和有截止时间的等待，处理部分写入、分段回包和通信错误。自定义波特率是否可用还取决于 USB 转串口芯片和内核驱动。

更多细节见 [Linux 串口与 CLI 说明](docs/linux.md)和 [GTK 界面说明](docs/gui.md)。

```c
arm6_serial_t serial = { .fd = -1 };
arm6_config_t config;
char error[256];
int rc = arm6_config_load("config/arm6.conf", &config, error, sizeof error);
if (rc != ARM6_OK || !config.calibrated) return 1;
rc = arm6_serial_open(&serial, config.device, config.baud);
if (rc != ARM6_OK) return 1;
arm6_bus_t bus = arm6_serial_bus(&serial, config.timeout_ms);
rc = arm6_move_axis(&bus, &config.axes[0], 5.0, 1000);
arm6_serial_close(&serial);
return rc == ARM6_OK ? 0 : 1;
```

真实动作前应由应用检查 `calibrated`；纯协议库本身不知道现场是否已校准。高级配置命令也通过统一 API 提供，详见 [协议说明](docs/PROTOCOL.md)。修改 ID、模式、波特率、零位、限位和恢复出厂设置会改变设备状态，不是普通的运行控制操作。


## 参考和许可

[总线舵机测试](https://blog.csdn.net/panjinliang066333/article/details/120526211) · [GTK 3](https://docs.gtk.org/gtk3/) · [MIT](LICENSE)

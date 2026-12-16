# VR：在一个 anland 窗口里跑 SteamVR

> 中文版（本文件）· English: [vr.md](vr.md)

anland 把每个 Wayland toplevel 变成一个 Android 窗口。在容器看来，SteamVR 的
`vrcompositor` 只是“又一个带窗口的客户端”——所以这里的 VR 路径不是把显示交出去：
合成器继续往自己的 toplevel 里画，守护进程在把窗口贴到手机或 AR 眼镜上的时候，
顺手把这张图掰成左右两只眼。

这样做可以复用 anland 已有的一切（dma-buf 导入、EGLImage、attach/detach 生命周期），
并且始终让 SurfaceFlinger 负责显示。代价是：anland 之外的东西没法驱动头显——
姿态必须从 Android 回来，而且必须让 SteamVR 走“窗口化呈现”，而不是抢占 DRM 显示。

```
Android                          host daemon                container
┌──────────────┐  binder  ┌───────────────────────┐  wayland  ┌───────────────┐
│ AwlXrSession │ ───────► │ awl_xr.cpp            │ ◄──────── │ vrcompositor  │
│ IMU + 手柄   │  姿态    │  • 镜头畸变           │  dmabuf   │ (SBS 或单眼)  │
│ (或 6DoF     │  输入    │  • 重投影(timewarp)   │           │               │
│  提供者)     │  姿态    │  • anland-xr-display  │           └───────────────┘
└──────────────┘          │  • anland-xr-pose     │ ────────►  driver_anland.so
                          └───────────────────────┘  seqlock   (HMD + 2 手柄)
```

## 新增了什么

| 部件 | 位置 | 作用 |
| --- | --- | --- |
| `AwlXrSession` | `app/libawl` | 从 IMU 取 3DoF 头姿（同时算角速度）、手柄轴与按键，经 binder 以约 250 Hz / 60 Hz 上报 |
| `awl_xr.cpp` | `services/waylandbridge` | 标记 XR 窗口、执行畸变 + 重投影、发布 `anland-xr-*` 文件、接管可选的 6DoF 提供者 |
| `anland_xr_wire.h` | `xr/include` | 共用文件格式（显示配置、姿态块、输入块） |
| `driver_anland.so` | `xr/driver` | OpenVR 服务端驱动：头显（`IVRDisplayComponent`）+ 两个手柄 |
| `libVkLayer_anland_vr.so` | `xr/layer` | 隐式 Vulkan 层，XR 会话期间隐藏 `VK_KHR_display` |
| `anland-steamvr` | `xr/` | install / status / start / stop 辅助脚本 |
| `xr_wire_test` | `xr/tools` | 显示/姿态/输入文件格式的自测（`xr/build.sh --test`，`xr/build.sh` 与 CI 也会跑） |

## 前提条件

- anland 6.x，使用本仓库的守护进程（XR 钩子在 `waylandbridge` 里）与本仓库的宿主
  APK（XR 会话在 `libawl` 里）。
- `sc_enabled = 0`。XR 的绘制在 EGL 渲染器里做；SC 后端没有这个钩子，只会把原始
  窗口直接显示出来。
- 容器里有 SteamVR 2.x。`xr/build.sh` 是按“容器自己的架构”编译的，所以要在
  容器里编（手机上是 aarch64，桌面测试机上是 x86_64）——NDK 编不了这些，
  容器是 glibc。
- 容器里有一个能用的 Vulkan ICD（Turnip/KGSL）。这个层存在的唯一原因，就是
  Turnip 处理不好的 `VK_KHR_display`。

## root、传感器，以及它到底买到了什么

anland 的守护进程本来就是 root 跑的——这是整个设计的前提，不是 VR 额外要求的一步。
所以本仓库默认就走 root 路径（`xr_imu = 1`）：`waylandbridge` 自己打开陀螺仪和
加速度计并做积分，而不是依赖 Android 给普通应用的融合姿态。

变的是这些：

- **采样率。** 2D Activity 通常拿到的是系统融合后的 `SENSOR_DELAY_GAME`，约 50 Hz；
  原始 IIO 设备跑 200–1000 Hz，这才让“预测”有意义。`xr_imu_hz` 设读取线程的频率
  （设备自己的 `sampling_frequency` 在能写的时候也会被抬到同一档）。
- **可用性。** 头显可能干脆不给普通窗口任何姿态（没有 game rotation vector，或给了
  一个冻住的）。直接读设备就绕开了这个策略问题。
- **少一次跳转。** 姿态走 守护进程 → seqlock → guest 驱动，不再经过 Activity 的
  binder 往返。

不变的：

- **仍然是 3DoF。** root 再多也不能把陀螺仪变成位置。真正的 6DoF 需要一个姿态源——
  相机 VIO、头显自己的追踪，或某个运行时的桥——对接口子是 `anland-xr-pose-ext`
  （见下文）。root 让“以后在守护进程里跑相机+IMU 追踪器”成为**可能**，本仓库不带
  这样的追踪器。
- **仍然没有 direct mode。** 直接往面板上呈现需要 `IVRDriverDirectModeComponent` 和
  一条合成器能扫出的 swapchain，这和“SurfaceFlinger 仍然是唯一的合成器”直接矛盾。
  有没有 root 都是刻意不做的。

守护进程会打印它挑了哪个设备——`logcat -s anland-imu`：

```
imu: reading iio:device1 (gyro) and iio:device1 (accel) at 200 Hz
```

如果自动探测挑错了，把 `xr_imu_gyro` / `xr_imu_accel` 设成具体路径——
`ls /sys/bus/iio/devices/*/name` 能看到内核给它们的名字。`xr_imu = 0` 回退到 Activity
的融合姿态；外部 6DoF 文件存在且新鲜时，优先级高于这两者。

传感器坐标系带来一个副作用：Android 报的是“东/北/上”坐标系，守护进程用一个固定
旋转把它转进 SteamVR 的“y 朝上、-z 朝前”站立空间。这条链路里没有磁力计，所以“前”
就是你手机开机时北边所在的方向——进会话后第一件事应该是 SteamVR 的“重置坐姿”
（或从 dashboard 重新居中）。之后追踪是相对的，会稳定下来。

## 打开它

这些也都能在手机上改：**窗口设置 → VR**。设置页通过 binder
（`CFG_GET`/`CFG_SET`，标题匹配表另走字符串事务）读取守护进程里的真值，
写回 `config.json` 并立即生效——XR 窗口会收到新的 `C_XR` 并重绘，所以可以一边跑
SteamVR、一边透过镜片调畸变。Quest 3S 预设按钮会把下面那组几何参数填进去。

配置文件依然可用，适合脚本和第一次开机：
`/data/adb/modules/anland-awl/config.json`（改完 `stop && start` 模块服务，或重启）：

```json
{
  "sc_enabled": 0,
  "xr_enabled": 1,
  "xr_mode": 2,
  "xr_fov": 90,
  "xr_ipd": 63,
  "xr_k1": 0,
  "xr_k2": 0,
  "xr_predict": 20
}
```

所有 XR 值都是整数：百分比和镜头系数用千分比，所以 `xr_k1 = 150` 表示
shader 里的 `k1 = 0.15`。

键表（除 `xr_enabled` 外都可选）：

| 键 | 默认 | 范围 | 含义 |
| --- | --- | --- | --- |
| `xr_enabled` | `0` | 0–1 | 打开 XR 路径 |
| `xr_mode` | `2` | 0–3 | `1` 单眼（一张图铺满屏）、`2` 左右水平、`3` 上下垂直、`0` 关闭这一趟绘制 |
| `xr_refresh` | `0` | 0–240 | 覆盖头显刷新率（Hz）；`0` = 跟面板 |
| `xr_eye_w`、`xr_eye_h` | `0` | 0–4096 | 每眼渲染尺寸；`0` = 跟随 XR 窗口的 surface |
| `xr_fov` | `90` | 30–170 | 每眼水平 FOV（度），垂直方向按眼睛宽高比推 |
| `xr_ipd` | `63` | 20–90 | 瞳距（毫米） |
| `xr_scale` | `1000` | 200–2000 | 千分比的每眼尺寸缩放 |
| `xr_k1`、`xr_k2` | `0` | −1000–2000 | 千分比的桶形畸变系数；`0` = 不做镜头校正，直接透传 |
| `xr_ca` | `0` | 0–100 | 千分比的色散补偿 |
| `xr_predict` | `0` | 0–120 | 在最新姿态之外外推多少毫秒的头部运动；`0` = 不预测 |
| `xr_imu` | `0` | 0–1 | 以 root 直读原始陀螺仪/加速度计，而不用 Android 给 2D Activity 的融合姿态 |
| `xr_imu_hz` | `200` | 50–1000 | 这个读取线程的采样率 |
| `xr_imu_gyro`、`xr_imu_accel` | `""` | — | 要读的设备；留空 = 自动探测。可填 sysfs 路径、`/dev` 路径，或设备名的一部分 |
| `xr_match` | `vrcompositor,steamvr` | — | 逗号分隔、不区分大小写的子串，命中即视为 XR 窗口 |

`xr_k1`/`xr_k2` 是给 cardboard 那种透镜用的；AR 眼镜、或者直接看手机屏幕时，
把它们留在 `0`，这一趟绘制就退化成一次普通（但仍然经过重投影的）贴图。

### Meta Quest 3S

Quest 3S 是双面板 Android 设备：每眼 1832×1920，默认 90 Hz（可开 120 Hz），
每眼大约 96°×90°，标称瞳距 63 mm。要在头显本机上跑 anland，这样 XR 窗口
*就是*显示器，而面板要透过菲涅尔透镜看——也就是说桶形系数必须非零，
不像眼镜那种情况。

```json
{
  "sc_enabled": 0,
  "xr_enabled": 1,
  "xr_mode": 2,
  "xr_refresh": 90,
  "xr_eye_w": 0,
  "xr_eye_h": 0,
  "xr_scale": 900,
  "xr_fov": 96,
  "xr_ipd": 63,
  "xr_k1": 220,
  "xr_k2": 40,
  "xr_ca": 10,
  "xr_predict": 20,
  "xr_imu": 1,
  "xr_imu_hz": 200
}
```

- `xr_eye_w/h = 0` 表示跟随窗口：守护进程采用宿主给 XR 窗口的 surface 尺寸并重新
  发布显示配置，所以每眼目标不会和合成器的 swapchain 脱节。如果算出来的宽高比与
  `xr_mode` 矛盾，守护进程会打一条警告，而不是默默拉伸。
- `xr_scale = 900` 表示略低于原生分辨率渲染，剩下的交给重投影去拉伸——这是
  `vrcompositor` 报掉帧时第一个该调的旋钮。
- 上面的 `k1`/`k2` 是 Q3S 透镜的**起点**，不是实测值：找一张直线网格
  （SteamVR 的房间边界，或 `steamvr.vrsettings` 里 `driver_anland` 的测试图），
  把 `k1` 一点点加大，直到边缘不再向外鼓。`xr_ca` 用来压掉边缘的红蓝镶边。
- `xr_predict = 20` 表示用 IMU 的角速度把姿态外推 20 ms。转头时调它：
  太小世界会“跟得慢”，太大就会过冲。0 表示关闭预测。
- `xr_imu = 1` 才让这个角速度有意义：Horizon OS 可能完全不给 2D 窗口朝向，而它
  偶尔给的融合姿态也就 ~50 Hz。守护进程改为直接读头显自己的 IIO 设备，默认 200 Hz
  ——见 [root、传感器，以及它到底买到了什么](#root传感器以及它到底买到了什么)。
- 如果 `./anland-steamvr status` 显示 `seq` 一直在涨、而四元数始终是 `0,0,0,1`，
  先确认 `xr_imu` 开着、`logcat -s anland-imu` 里挑到了设备。再不行可以把 `xr_mode`
  设成 `1` 用 SteamVR 的座椅模式，或让 OpenXR 桥通过 `anland-xr-pose-ext`（见下）
  喂姿态。其它部分（SBS 输出、畸变、手柄）在任何一种情况下都能用。
- 无论如何 root 都是硬前提：`anland` 是一个 KernelSU/SukiSU 模块，加上一个跑在
  `awl_daemon` 域的 binder 守护进程。

#### 为什么在 Horizon OS 上不能走 SBS 预设

上面的预设假设 anland 占着面板：窗口纹理切成左右两半、先做桶形预畸变，再交给面板
前面的镜片抵消掉。Horizon OS 不给 2D 窗口面板——它把窗口当成沉浸式 shell 里的一个
平面图层合成，之后再统一做自己的镜片畸变。两个后果：SBS 的左右两半到达眼睛时都是
没有视差的平面图，而桶形那一遍会被再畸变一次。这一条是从 Horizon OS 合成 2D 窗口的
方式推出来的，SBS 这条路没有在头显里实测过。

在 Quest 3S（panther，Android 14）上**真的出过画面**的是 `app/questvr` 里的 OpenXR
桥：它是一个独立 app，自己开 OpenXR 会话、每眼渲染到自己的 swapchain 图层，再把头姿
和两只手柄写进下面说的提供者块。设备实测：runtime `Oculus 205.206.0`、每眼 1680×1760、
`GL_SRGB8_ALPHA8` swapchain、71.8 fps；`XrTime` 与 `CLOCK_MONOTONIC` 同一时钟域
（预测显示时间比采样时刻领先 14.6–16.8 ms）。

然后在容器里：

```sh
tar xzf anlandx.tar.gz && bash anlandx/setupanlandx.sh   # 照旧，只做一次
cd anlandx/xr
./build.sh                    # 先跑格式自测，再编 driver + layer 到 xr/build/
./anland-steamvr install      # -> SteamVR/drivers/anland、~/.local/share/vulkan
./anland-steamvr start        # 带 ANLAND_VR_LAYER_ENABLE=1 启动 vrstartup.sh
```

`install --system` 会把层装到 `/usr/share/vulkan/implicit_layer.d`，而不是用户目录。
`anland-steamvr status` 会打印守护进程当前发布的内容，头显黑屏时第一件事就是看它。

## 一帧是怎么被掰弯的

1. `vrcompositor` 创建自己的 toplevel；`cb_window_title()` 发现标题命中
   `xr_match`，把这个窗口标记为 XR。
2. 守护进程通过该窗口的控制 binder 发 `AWL_C_XR`（模式、刷新率、每眼尺寸、FOV、
   瞳距）。`AwlWindowActivity` 启动 `AwlXrSession`。
3. 每个 IMU 采样都通过 `AWL_T_XR_POSE2` 回来（四元数、位置、角速度），手柄状态走
   `AWL_T_XR_INPUT`。守护进程把最新姿态放进 seqlock，并镜像到
   `$ANLAND_RUNTIME_DIR/anland-xr-pose`，输入镜像到 `anland-xr-input`。
4. 驱动的 `RunFrame()` 读这两个文件喂给 OpenVR。它的 `IVRDisplayComponent` 报告
   `IsDisplayOnDesktop() = true`、`IsDisplayRealDisplay() = false`，并且返回
   恒等畸变：弯曲由宿主做，合成器不能做第二遍。
5. `vrcompositor` 交换 buffer 时，守护进程的 GL 渲染器取 XR 窗口的第一个图层，
   用 `awl_xr_draw()` 取代原来的 quad：先做每眼桶形预畸变，再在切线空间里施加一个
   旋转（`q_now ⊗ conj(q_at_frame)`）——这就是让 60 fps 的画面能跟住 250 Hz 姿态的
   重投影。`q_now` 是最新姿态（可选地按 `xr_predict` 外推过），`q_at_frame` 是
   这个窗口上一帧绘制时用的姿态，所以多个 XR 窗口各按自己的参考帧重投影。
6. 手柄：驱动加两个 `vive_controller` 档位的设备，位姿 = 头姿 + 固定的肩部偏移；
   如果输入块里带了它们的真实位姿，就直接用真实位姿（见下）。

## 外部 6DoF 提供者

IMU 会话只有 3DoF，因为手机没有 SLAM。而**有**追踪能力的东西——手机上的 ARCore
Activity、头显上的 OpenXR 桥、独立的 6DoF 追踪守护进程——不用改 anland 的代码，
只要往 `$ANLAND_RUNTIME_DIR/anland-xr-pose-ext` 里写，就能接管姿态：

```c
struct anland_xr_pose_block* blk = /* mmap ANLAND_XR_POSE_EXT_FILE 的 4096 字节 */;

anland_xr_seq_begin(&blk->seq);
blk->magic          = ANLAND_XR_POSE_MAGIC;
blk->pose.sample_ns = now_ns;          /* CLOCK_MONOTONIC，严格递增 */
blk->pose.quat[4]   = q;               /* x, y, z, w —— +x 右、+y 上、-z 前 */
blk->pose.pos[3]    = p;               /* 米；房间尺度的位置 */
blk->pose.ang_vel[3]= w;               /* rad/s，可选（0 = 由守护进程差分） */
blk->pose.tracking  = 1;               /* 0 = 提供者当前没有定位 */
anland_xr_seq_end(&blk->seq);
```

守护进程按这些规则处理：

- 只有 `sample_ns` 比已有姿态更新时才生效，所以同一个采样重复写是无害的。
- 只要这个文件还在更新（250 ms 内），root IMU 读取线程和 `AwlXrSession` 的姿态
  都会被丢弃——不同频率的源混在一起会互相打架，重投影就会抖。
- `tracking = 0`、文件消失、或静默超过 250 ms，姿态就交还给下面那一层：`xr_imu = 1`
  时是 root IMU 读取线程，否则是 Activity 的融合姿态。不需要拆任何东西，那一层的
  下一个采样自然又生效。
- 文件由守护进程以 `O_RDONLY` 打开、并且**永远不会创建**——它的生命周期归提供者。
  想永久回到 3DoF，删掉它就行。

同样的办法在低一层也能用：如果有东西往 `anland-xr-input` 里写真实的手柄位姿
（`c[i].quat`/`c[i].pos` 不是单位值），驱动就会用真实位姿，而不是“头姿 + 肩部偏移”。
知道头显真实光学参数的提供者，还可以填 `blk->pose.eye_fov[2][4]`：每只眼睛
（`[0]` 是左眼）的视锥，按左、右、上、下的正切值给出。守护进程会把它写进 display
文件的 `fov_*`（左眼）和 `fov_r_*`（右眼），驱动再给两只眼睛各用各的投影——头显的
两只眼睛互为镜像，共用一个视锥会把画面往鼻梁方向挤。全 0 表示“不知道”，两只眼睛
都沿用配置里的 `fov_*`。这个字段是追加在块尾的，旧的提供者和读取方不用改，协议
版本号也没变。

这个块是一个 seqlock。请用 `anland_xr_seq_begin()` / `anland_xr_seq_end()`，不要
自己写 `seq`：在 ARM 上这两个函数带了内存屏障，保证正文的写入落在奇数窗口之内；
没有屏障的话，读的一方可能把写了一半的正文当成稳定的。

### 提供者住在 app 沙箱里（`xr_ext_dir`）

Horizon OS 上 app 没法在守护进程的运行时目录里建文件：`/data/local/tmp/awl` 是
`shell_data_file`，即使 `chmod 0777`，`untrusted_app` 拿到的还是 `EACCES`（实测：
写 `/data/local/tmp/awl/anland-xr-pose-ext` 报 `Permission denied`，随后回退到 app
私有目录）。守护进程是 root，读方向没问题，被挡住的只有写方向。`xr_ext_dir` 把
**读**的那一侧指到提供者沙箱：

```json
  "xr_ext_dir": "/data/user/0/com.anlandnext.questvr/files/awl",
```

- 只接受绝对路径；空（或相对路径）等于还在运行时目录。和 `runtime_dir` 一样，它在
  `awl_xr_start()` 里只读一次（块在启动时 mmap 好），所以 `config set xr_ext_dir …`
  只负责持久化并提示需要重启守护进程（`config get xr_ext_dir` 能读回来）。
- `anland-xr-pose-ext` 含义不变（头姿）。`anland-xr-input-ext` 是新增的：同样的
  `anland_xr_input` 布局，由提供者写。守护进程在 `publish_input_locked()` 里合并——
  `present = 1` 的槽位整体覆盖 binder 快照，提供者丢掉的槽位会被释放，静默超过
  250 ms 就收回槽位、而不是冻在最后一次位姿上。容器里的 guest 仍然只读一个文件
  （运行时目录里的 `anland-xr-input`），所以容器侧不用改。
- 这两个文件守护进程**永远不会创建**（`O_RDONLY`），提供者缺位不算错误；日志
  `xr: xr_ext_dir=… exists but carries no provider block yet` 表示目录在了、但 app
  还没发布过。

`app/questvr` 是参考实现（独立 APK，`com.anlandnext.questvr`，不依赖 `libawl`）：

- 它自己开 OpenXR 会话、渲染每眼投影图层，所以提供显示的是头显合成器，而不是 2D 窗口
  那条路。头姿写 `anland-xr-pose-ext`，两只 Touch 写 `anland-xr-input-ext`（grip 空间
  位姿；trigger/squeeze 是浮点，click 位用 0.65/0.45 迟滞合成；摇杆、A/B/X/Y、menu）。
- 如果以后另写一个桥，这些 OpenXR 初始化细节是真正花过时间的：运行时必须按 loader 的
  顺序协商（dlopen → 调 runtime 的 `xrInitializeLoaderKHR` → 再
  `xrNegotiateLoaderRuntimeInterface`；先协商会让 `xrCreateInstance` 报
  `XR_ERROR_RUNTIME_FAILURE`），`maxApiVersion` 至少 1.1.59，
  `xrEnumerateInstanceExtensionProperties` 必须在 `xrCreateInstance` 之前跑一次，
  否则 runtime 会把 `XR_KHR_android_create_instance` 过滤掉；同一个 action set 里
  localized action name 不能重名。
- 构建与安装：

```sh
cd app/questvr && ./build_native.sh          # NDK 27 cmake，不走 gradle 的 ndk 块
cd app && ./gradlew :questvr:assembleDebug --configure-on-demand
adb install -r questvr/build/outputs/apk/debug/questvr-debug.apk
adb shell am start -a android.intent.action.MAIN \
  -c com.oculus.intent.category.VR -n com.anlandnext.questvr/.QuestVrActivity \
  --es anland.dir /data/local/tmp/awl
```

- manifest 需要 VR category、`com.oculus.supportedDevices`、
  `com.oculus.vr.focusaware`，以及 `oculus.software.handtracking` 的
  `uses-feature`（`required="false"`）加 `com.oculus.handtracking.version = V2.0`；
  少了这些，Touch 手柄休眠时 shell 会把启动扣在
  `LaunchCheckControllerRequiredDialogActivity`。头显也必须醒着，否则
  `VolumetricWindowManager` 会延迟启动。
- `xr/tools/xr_ext_check.c` 按守护进程的方式读提供者目录（seqlock、magic、250 ms
  新鲜度）并给结论；`cc -O2 -I xr/include xr/tools/xr_ext_check.c -o /tmp/xr_ext_check`
  就能在 PC 上对着 pull 下来的目录跑。

## 验证一次会话

- `anland-steamvr status` —— 打印出一段显示配置，再加
  `pose: seq=… quat=(…)`，说明整条链是活的。`display: <missing>` 说明守护进程
  没带 `xr_enabled=1` 在跑（或者改完之后没重启）。
- `/data/local/tmp/awl_daemon.log` —— 每个 XR 窗口一行 `xr: window <id> …`；
  收到 surface 尺寸时有 `xr: render target follows the window: …`；root 读取启动时
  有 `xr: root IMU on (…)`，第一个被采纳的采样有 `xr: root IMU provider is live -
  Activity poses are paused`；`anland-xr-pose-ext` 接管时有
  `xr: external pose provider is live …`。
- `xr: external input provider is live (…/anland-xr-input-ext) - controller N
  tracked` —— `xr_ext_dir` 里的手柄块第一次被合并；app 停止发布后守护进程不再打日志，
  槽位在 250 ms 后自然回退到 binder 位姿。
- `xr/tools/xr_ext_check [-w] <dir>` —— 离线校验提供者目录：seqlock 一致性、magic、
  采样年龄是否在 250 ms 窗口内、每只手柄的按键/摇杆字段。退出码 0 表示两个块守护进程
  都会用。
- `logcat -s anland-imu` —— 守护进程挑了哪个 IIO 设备、跑多少 Hz。
- 宿主上 `logcat -s AwlWindowActivity` —— `applyXrState` 会打印它拿到的几何参数，
  `asked for <n> Hz` 表示面板是否接受了这个模式。
- `cd anlandx/xr && ./build.sh --test` —— 在任何 Linux 机器上检查显示/姿态/输入
  的文件格式，不需要手机。
- 如果 SteamVR 起来了、但 HMD 页显示 “no headset”，检查驱动目录名：SteamVR 找的是
  `drivers/<name>/bin/<platform><arch>`，arm64 Linux 用的平台名是 `linuxarm64`。

## 已知限制

原来那七条，现在各自到了什么程度：

| 限制 | 现状 |
| --- | --- |
| **只有 3DoF** | **已收窄。** 追踪改成以 root 直读原始陀螺仪/加速度计（`xr_imu`），最高 1 kHz，既不受传感器限流、也不受头显对 2D 窗口的策略限制。但它仍然只有朝向：真正的 6DoF 需要一个姿态源，对接口子是 `anland-xr-pose-ext`。 |
| **姿态延迟高** | **已收窄。** `xr_predict`（0–120 ms）用角速度外推，驱动里的 `vecAngularVelocity` 和重投影都吃这个；root 读取还去掉了姿态路径上 Activity→binder 那一跳。宿主合成仍要花一帧。 |
| **只能有一个 XR 窗口** | **已收窄。** 重投影参考帧改成按窗口保存，第二个 XR 窗口按自己的上一帧重投影，不会重复旋转。所有 XR 窗口仍共享同一个头姿，实际能当头显视图的也只有一个。 |
| **窗口就是渲染目标** | **已收窄。** `xr_eye_w/h = 0` 时每眼目标跟随 XR 窗口的 surface 尺寸，每次改变都重发；宽高比不匹配时打一条警告，而不是默默拉伸。swapchain 尺寸仍由 SteamVR 决定。 |
| **手柄只是伪装成手柄** | **部分解决。** 文件格式和驱动都接受真实的手柄位姿；但原生 Android 没有能产生这些位姿的追踪源。按键/摇杆在两种情况下都映射到 `vive_controller` 档位。 |
| **没有 direct mode** | **设计上就不做，这里解决不了。** direct mode 需要 `IVRDriverDirectModeComponent`、拦截 Vulkan present、以及虚拟显示，恰恰是 anland 拒绝的那套：SurfaceFlinger 必须继续当合成者。硬性依赖它的老标题找不到它。 |
| **原型状态** | **已收窄。** `xr/tools/xr_wire_test.c` 把显示文件和两个 seqlock 块都做了往返测试，`xr/build.sh` 和 CI 都会跑。设备侧表现（畸变数值、与 SteamVR 的配合）仍未在真机验证。 |

XR 路径仍然**故意**不做的事：

- **接管显示。** direct mode、硬件直出、每眼 `VK_KHR_display` 平面，都是 anland
  模型的反面。
- **追踪手柄。** 没有摄像头、没有灯塔输入；追踪桥可以把位姿喂进来，但 anland
  本身不产生位姿。
- **真正预测未来。** `xr_predict` 只是在最新采样上做匀速外推，不是带加速度的
  滤波器，频率取决于 IMU 或提供者跑多快。

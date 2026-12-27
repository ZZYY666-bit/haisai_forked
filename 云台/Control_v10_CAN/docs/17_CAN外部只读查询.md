# 17 · CAN 外部只读查询

## 目标

将 CAN1 从内部回环改为 Normal 后，只向一台步进驱动器发送 Emm 配置读取命令：扩展帧 ID `0x100`，数据 `42 6C 6B`。该命令只读取地址 1 的驱动配置，不发送运动命令。接收帧保存到 Keil Watch 变量，先不解析参数。

## 代码替换

当前 `Src/main.c` 仍有第16步的 `can_test_*` 回环变量、初始化和FIFO读取代码。请按下面三处完整替换，避免新旧变量混在一起。

### 1. 替换 `USER CODE BEGIN PV` 中的 CAN 回环变量

保留 `prop_encoder_count`，删除从 `// CAN 回环测试结果` 到 `static uint8_t can_test_receive_data[8];` 的全部内容，换成：

```c
// CAN 外部查询结果，在 Keil Watch 查看
static volatile uint8_t can_query_status = 0U;
static volatile uint32_t can_query_total_frames = 0U;
static volatile uint8_t can_query_stored_frames = 0U;
static volatile uint32_t can_query_frame_id[5] = {0U, 0U, 0U, 0U, 0U};
static volatile uint8_t can_query_frame_length[5] = {0U, 0U, 0U, 0U, 0U};
static volatile uint8_t can_query_frame_data[5][8] = {{0U}};
static volatile uint32_t can_query_start_tick = 0U;
static CAN_FilterTypeDef can_query_filter;
static CAN_TxHeaderTypeDef can_query_tx_header;
static CAN_RxHeaderTypeDef can_query_rx_header;
static uint32_t can_query_mailbox = 0U;
static uint8_t can_query_tx_data[3] = {0x42U, 0x6CU, 0x6BU};
static uint8_t can_query_receive_data[8];
```

`can_query_status` 含义：0 未启动，1 已发送、等待回复，2 已收到至少一帧，3 配置/启动/发送失败，4 等待超时未收到回复。

### 2. 替换 `USER CODE BEGIN 2` 中的 CAN 回环初始化

删除旧代码中从：

```c
// 标准帧过滤器：接受所有帧到 FIFO0
```

开始，到发送 `0x123` 回环帧的 `if` 代码块结束为止。换成：

```c
// 接收所有 CAN 帧，先用于观察驱动器返回的分包数据
can_query_filter.FilterBank = 0U;
can_query_filter.FilterMode = CAN_FILTERMODE_IDMASK;
can_query_filter.FilterScale = CAN_FILTERSCALE_32BIT;
can_query_filter.FilterIdHigh = 0U;
can_query_filter.FilterIdLow = 0U;
can_query_filter.FilterMaskIdHigh = 0U;
can_query_filter.FilterMaskIdLow = 0U;
can_query_filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
can_query_filter.FilterActivation = ENABLE;
can_query_filter.SlaveStartFilterBank = 14U;

if (HAL_CAN_ConfigFilter(&hcan1, &can_query_filter) != HAL_OK)
{
  can_query_status = 3U;
}
else if (HAL_CAN_Start(&hcan1) != HAL_OK)
{
  can_query_status = 3U;
}
else
{
  // 地址1，分包号0：扩展帧ID = (1 << 8) | 0 = 0x100
  can_query_tx_header.StdId = 0U;
  can_query_tx_header.ExtId = 0x100U;
  can_query_tx_header.IDE = CAN_ID_EXT;
  can_query_tx_header.RTR = CAN_RTR_DATA;
  can_query_tx_header.DLC = 3U;
  can_query_tx_header.TransmitGlobalTime = DISABLE;

  if (HAL_CAN_AddTxMessage(&hcan1, &can_query_tx_header,
                           can_query_tx_data, &can_query_mailbox) != HAL_OK)
  {
    can_query_status = 3U;
  }
  else
  {
    can_query_start_tick = HAL_GetTick();
    can_query_status = 1U;
  }
}
```

### 3. 替换 `USER CODE BEGIN 3` 中的 CAN 回环接收代码

删除旧代码中从：

```c
// FIFO0 有回环帧时读取并核对
```

开始，到对应结束大括号为止。换成：

```c
// 读取步进驱动器返回的 CAN 分包帧
if (can_query_status == 1U || can_query_status == 2U)
{
  while (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0U)
  {
    if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0,
                             &can_query_rx_header, can_query_receive_data) != HAL_OK)
    {
      can_query_status = 3U;
      break;
    }

    can_query_total_frames++;

    if (can_query_stored_frames < 5U)
    {
      can_query_frame_id[can_query_stored_frames] = can_query_rx_header.ExtId;
      can_query_frame_length[can_query_stored_frames] = can_query_rx_header.DLC;

      can_query_frame_data[can_query_stored_frames][0] = can_query_receive_data[0];
      can_query_frame_data[can_query_stored_frames][1] = can_query_receive_data[1];
      can_query_frame_data[can_query_stored_frames][2] = can_query_receive_data[2];
      can_query_frame_data[can_query_stored_frames][3] = can_query_receive_data[3];
      can_query_frame_data[can_query_stored_frames][4] = can_query_receive_data[4];
      can_query_frame_data[can_query_stored_frames][5] = can_query_receive_data[5];
      can_query_frame_data[can_query_stored_frames][6] = can_query_receive_data[6];
      can_query_frame_data[can_query_stored_frames][7] = can_query_receive_data[7];

      can_query_stored_frames++;
    }

    can_query_status = 2U;
  }
}

// 500 ms 内一帧都没有收到，记为无回复
if (can_query_status == 1U)
{
  if (HAL_GetTick() - can_query_start_tick >= 500U)
  {
    can_query_status = 4U;
  }
}
```

## 上板操作

1. 先断电，只连接**一台**步进驱动器：拓展板 `12V/GND/CAN_H/CAN_L` 对应驱动器的电源和 CAN 端子。第二台暂时不要接。
2. DAPLink 继续接天空星 USART1 调试口，用于下载和现有串口日志。不要把 TTL TX/RX 接到 CAN_H/CAN_L。
3. 步进电机可以接着，但本步只发 `42 6C 6B` 读取配置，不发运动命令。首次上电时仍拆下螺旋桨并固定结构。
4. 编译、下载、运行约 1 秒后暂停，在 Keil Watch 添加：

```text
can_query_status
can_query_total_frames
can_query_stored_frames
can_query_frame_id[0]
can_query_frame_length[0]
can_query_frame_data[0][0]
can_query_frame_data[0][1]
can_query_frame_data[0][2]
```

如果收到多帧，再观察 `[1]` 到 `[4]`。

## 预期结果

- `can_query_status = 2`：收到至少一帧驱动器回复。
- 第一帧通常应是扩展 ID `0x100`，数据开头应能看到 `42`，后续为配置返回内容或协议应答。
- `can_query_status = 4`：500 ms 内没有收到回复。此时不能直接判定板坏，可能是驱动器仍为 UART 模式、地址不是 1、CAN 速率/校验不同、CAN_H/CAN_L 接反或未供电。
- `can_query_status = 3`：F407 侧 CAN 配置、启动或发送失败。

收到结果后先不要接第二台，也不要发送速度或位置命令。先根据原始帧判断驱动器当前是否在 CAN 模式，再决定下一步。

### 首次上板结果

用户报告 `can_query_status` 从 0 变为 4，其他查询结果保持 0。按代码定义，说明 F407 已完成 CAN 初始化、启动和查询流程，但 500 ms 内没有从 FIFO0 收到驱动器回复；不能仅凭此结果判断 CAN 发送脚或收发器损坏。

当前首要待确认项是驱动器是否已设置 `P_Serial=CAN1_MAP`。ZDT 手册默认 `P_Serial=UART_FUN`，如果仍是默认串口模式，驱动器不会从 CAN_H/CAN_L 响应。还需确认驱动器为 CAN 版本、已供电、CAN_H/CAN_L 未接反，以及地址 1/500 kbps/固定 0x6B 前提。当前不要改查询代码，也不要接第二台驱动器。

### 第二次上板结果

用户提供 Keil Watch 截图：`can_query_status=2`，`can_query_total_frames=5`，`can_query_stored_frames=0x05`；第一帧 `can_query_frame_id[0]=256=0x100`，DLC=`0x08`，数据开头为 `42 21 15`。说明 F407 已从单台步进驱动器收到 5 个外部 CAN 分包帧，查询命令和驱动器地址 1 的回复链路成立。第一帧数据还不能单独解析全部配置，待读取 `[0]` 到 `[4]` 五帧的完整 8 字节数据。

### 完整分包结果与配置解析

用户提供 5 个分包：

```text
ID 0x100: 42 21 15 19 02 03 02 00
ID 0x101: 42 10 01 00 04 B0 0B B8
ID 0x102: 42 13 88 05 07 01 00 01
ID 0x103: 42 01 00 08 08 98 07 D0
ID 0x104: 42 00 08 6B
```

按 CAN 分包规则保留第一帧的功能码 `42`，后续帧去掉重复的功能码 `42`，并补上地址 1 后，得到完整配置返回。当前这台驱动器解析为：`P_Serial=03`（CAN）、`CAN_Baud=07`（500 kbps）、`ID_Addr=1`、`Checksum=00`（固定 `0x6B`）。其他已读字段包括 1.8°电机、FOC模式、16细分、插补开启、串口115200、控制命令应答为 Receive、堵转保护开启。

本次已确认第一台驱动器的 CAN 模式、速率、校验和地址与 F407 查询条件一致。下一步断电后只更换第二台驱动器，仍使用同一查询程序，不能把两台尚未确认地址的驱动器同时并入总线。

### 第二台驱动器结果

用户提供第二台驱动器的 5 个分包，与第一台完全一致：配置为 CAN、500 kbps、固定 0x6B，当前地址也是 1。两台驱动器都能单独回应查询，但不能同时接入同一 CAN 总线，否则会产生同地址节点冲突。

下一步是只连接第二台，发送专用修改地址命令，将地址 1 持久保存为地址 2；收到确认后断电重启，再用地址 2 查询配置。该步骤会修改驱动器非易失参数，发送前需保持第一台断开。

## 本步用到的 HAL 接口

- `HAL_CAN_ConfigFilter`：把接收过滤器设为接收所有帧。
- `HAL_CAN_Start`：在 Normal 模式启动 CAN1。
- `HAL_CAN_AddTxMessage`：发送扩展帧 `0x100 / 42 6C 6B`。
- `HAL_CAN_GetRxFifoFillLevel`：查询 FIFO0 是否有驱动器返回帧。
- `HAL_CAN_GetRxMessage`：取出扩展帧 ID、DLC 和 8 字节数据。
- `HAL_GetTick`：提供 500 ms 无回复超时判断。

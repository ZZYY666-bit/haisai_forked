# 16 · CAN 静默回环收发

## 目标与范围

验证 F407 CAN1 在 Silent Loopback 模式下发送一帧，并从自身 RX FIFO0 收回完全相同的数据。当前工程的 CAN1 已配置为 500 kbps、PD0/PD1，生成的 `Src/can.c` 是 `CAN_MODE_SILENT_LOOPBACK`。静默回环在 MCU 内部完成，不依赖外部收发器或云台驱动。本步不控制推进，也不实现云台协议。

## 粘贴代码

只修改 `Src/main.c` 的 USER CODE 区域，不改 `.ioc`、生成区或 Keil 工程。

### 1. USER CODE BEGIN PV

在现有 `prop_encoder_count` 声明后插入：

```c
// CAN 回环测试结果，在 Keil Watch 查看
static volatile uint8_t can_test_status = 0U;
static volatile uint32_t can_test_rx_id = 0U;
static volatile uint8_t can_test_rx_data[4] = {0U, 0U, 0U, 0U};
static volatile uint8_t can_test_rx_length = 0U;
static CAN_FilterTypeDef can_test_filter;
static CAN_TxHeaderTypeDef can_test_tx_header;
static uint32_t can_test_mailbox = 0U;
static uint8_t can_test_tx_data[4] = {0x11U, 0x22U, 0x33U, 0x44U};
static CAN_RxHeaderTypeDef can_test_rx_header;
static uint8_t can_test_receive_data[8];
```

状态值：0 等待，1 已收到且核对正确，2 收到帧但内容不符，3 配置／启动／发送失败，4 接收失败。

### 2. USER CODE BEGIN 2

在现有 `HAL_TIM_Encoder_Start` 和计数器初值设置之后插入：

```c
// 标准帧过滤器：接受所有帧到 FIFO0
can_test_filter.FilterBank = 0U;
can_test_filter.FilterMode = CAN_FILTERMODE_IDMASK;
can_test_filter.FilterScale = CAN_FILTERSCALE_32BIT;
can_test_filter.FilterIdHigh = 0U;
can_test_filter.FilterIdLow = 0U;
can_test_filter.FilterMaskIdHigh = 0U;
can_test_filter.FilterMaskIdLow = 0U;
can_test_filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
can_test_filter.FilterActivation = ENABLE;
can_test_filter.SlaveStartFilterBank = 14U;

if (HAL_CAN_ConfigFilter(&hcan1, &can_test_filter) != HAL_OK)
{
  can_test_status = 3U;
}
else if (HAL_CAN_Start(&hcan1) != HAL_OK)
{
  can_test_status = 3U;
}
else
{
  can_test_tx_header.StdId = 0x123U;
  can_test_tx_header.ExtId = 0U;
  can_test_tx_header.IDE = CAN_ID_STD;
  can_test_tx_header.RTR = CAN_RTR_DATA;
  can_test_tx_header.DLC = 4U;
  can_test_tx_header.TransmitGlobalTime = DISABLE;

  if (HAL_CAN_AddTxMessage(&hcan1, &can_test_tx_header,
                           can_test_tx_data, &can_test_mailbox) != HAL_OK)
  {
    can_test_status = 3U;
  }
}
```

### 3. USER CODE BEGIN 3

在 while 循环内现有任务调用之前插入：

```c
// FIFO0 有回环帧时读取并核对
if (can_test_status == 0U)
{
  if (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0U)
  {
    if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0,
                             &can_test_rx_header, can_test_receive_data) != HAL_OK)
    {
      can_test_status = 4U;
    }
    else
    {
      can_test_rx_id = can_test_rx_header.StdId;
      can_test_rx_length = can_test_rx_header.DLC;

      if (can_test_rx_header.StdId == 0x123U &&
          can_test_rx_header.IDE == CAN_ID_STD &&
          can_test_rx_header.RTR == CAN_RTR_DATA &&
          can_test_rx_header.DLC == 4U &&
          can_test_receive_data[0] == 0x11U &&
          can_test_receive_data[1] == 0x22U &&
          can_test_receive_data[2] == 0x33U &&
          can_test_receive_data[3] == 0x44U)
      {
        can_test_rx_data[0] = can_test_receive_data[0];
        can_test_rx_data[1] = can_test_receive_data[1];
        can_test_rx_data[2] = can_test_receive_data[2];
        can_test_rx_data[3] = can_test_receive_data[3];
        can_test_status = 1U;
      }
      else
      {
        can_test_status = 2U;
      }
    }
  }
}
```

## 逻辑与验收

复位后先配置 FIFO0 过滤器，再启动 CAN1，只发送一帧标准数据帧：ID `0x123`，数据 `11 22 33 44`。主循环检查 FIFO0，读到后核对 ID、帧格式、长度和四个数据字节。Keil Watch 添加 `can_test_status`、`can_test_rx_id`、`can_test_rx_length` 和 `can_test_rx_data[0..3]`。预期状态为 `1`，ID 为 `0x123`，长度为 4，字节依次为 `0x11`、`0x22`、`0x33`、`0x44`。0 表示一直没收到；2 表示收到但不匹配；3 表示配置、启动或发送调用失败；4 表示读取失败。

本步用静默回环，不需要连接云台、CANH/CANL 或终端电阻；不驱动推进。编译、下载与上板仍由用户完成。即使状态 1，也只证明 MCU 内 CAN 控制器的发送和接收路径工作，不能证明板上收发器、接线、云台地址和协议正确。

## 实测记录

用户提供 Keil Watch 截图：`can_test_status=1`、ID=`0x123`、DLC=4，数据为 `0x11 0x22 0x33 0x44`。CAN1 静默内部回环上板通过，确认发送、FIFO0 接收及数据核对有效。该结果不验证板外收发器、总线接线、外部节点或云台协议。

进一步核对用户最近提供的 `C2ControlByCrab(8).epro2`：U5（SN65HVD230）焊盘网表显示 1 脚 D 接 `CAN1_TX`，4 脚 R 接 `CAN1_RX`，与收发器方向相符；这与 2026-11-11 初审所依据旧版本的 D/R 反接结论不同。物理焊接板是否与该文件版本一致、CANH/CANL 外接位置和节点配置仍待确认。

下一小步仅核对实物：断电拍清楚拓展板 CAN 区的 U5、CANH/CANL 接口丝印和所接步进驱动器型号/拨码。暂不把 F407 改回 Normal，不发总线帧，不给步进驱动器上电。确认实物端子和驱动器 CAN 设置后再安排第一帧测试。

## 拓展板与电机资料核对

用户提供的实物接线说明：两个独立 4 针 XH2.54 端子，按用户定义的“从上到下”为 12V、GND、CAN_H、CAN_L，分别接两个轴驱动器。电机手册 CAN 接线图把驱动器 R/A/H 接 CAN H，把 T/B/L 接 CAN L；外接电源和通讯线分开标出。板图 `C2ControlByCrab(8).epro2` 的 U5（SN65HVD230）焊盘网表为 D/1脚→CAN1_TX、R/4脚→CAN1_RX，方向正确。用户确认无需再看实物照片；实物连接据用户报告，不等于本助手做过电气测量。

查阅《ZDT_X42S第二代闭环步进电机用户手册 V1.0.5（文件名 260527）》第15、18、28、42～43页和 Emm 固件 CAN STM32F407 例程。资料给出的 CAN 前提：使用 CAN 版本硬件；参数 `P_Serial=CAN1_MAP` 才把 R/A/H、T/B/L 复用为 CAN；默认 CAN 速率 500 kbps，默认校验固定 `0x6B`；出厂地址默认 1，0 为广播。F407 当前静默回环位时序为 500 kbps，与手册默认速率一致。CAN 帧固定使用扩展帧，帧 ID=`(地址 << 8) | 分包号`；单帧读取实时位置命令为地址字节、`0x36`、`0x6B`，地址 1 时扩展 ID 为 `0x100`、数据为 `36 6B`。该读命令不要求电机运动。Emm 例程的 `can_SendCmd` 也用 `CAN_ID_EXT`，按同一 ID 规则分包。

**双轴特别事项：** 两台驱动器若都保持出厂地址 1，就不能直接并在同一总线上做双轴通信；需先让两个节点地址唯一（例如 1 和 2），否则回复冲突，按地址发的控制也会同时命中同地址设备。尚未确认用户手上两个驱动器当前的 `P_Serial`、CAN 波特率、校验方式和地址。

下一步先用驱动器现有屏幕/设置工具只读取并记录两台电机的 `CAN 版本`、`P_Serial`、`CAN_Baud`、`Checksum`、`ID_Addr`，暂不发运动命令。首个外部节点测试只连一个已确认设置的驱动器，使用 CAN Normal 模式发送位置查询并读取应答；先完成接收解析，再考虑运动命令。若配置不便读取，告知当前能用的驱动器设置工具或通信适配器，我们再给对应的操作步骤。

## 本步用到的 HAL 接口

- `HAL_CAN_ConfigFilter(&hcan1, &can_test_filter)` 配置标准/扩展帧接收过滤器；检查返回值是否为 `HAL_OK`。
- `HAL_CAN_Start(&hcan1)` 启动 CAN 外设；检查返回值。
- `HAL_CAN_AddTxMessage(...)` 将一帧加入发送邮箱；头部给出标准 ID、数据帧和 DLC，返回 `HAL_OK` 表示成功加入发送流程。
- `HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0)` 查询 FIFO0 中待收帧数。
- `HAL_CAN_GetRxMessage(...)` 取出帧头和数据；检查返回值后再核对内容。

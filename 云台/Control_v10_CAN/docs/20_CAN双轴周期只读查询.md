# 20 · CAN 双轴周期只读查询

## 目标

把第19步的一次性地址1/2位置查询改成每200 ms一轮。每轮依次查询地址1、地址2，持续更新两个原始位置回复和成功轮数。只发送 Emm_V5 实时位置读取命令，不发送速度、目标位置、使能或停止命令。

## 修改范围

仅修改 `Src/main.c` 的 USER CODE 区域：PV 增加周期变量；BEGIN 2 保留过滤器和 CAN 启动、删除启动时立即查询；BEGIN 3 用周期状态机替换旧的一次性收发代码。编码器、舵机和遥控调用保留。

## 验收

两台驱动器保持接好。Keil Watch 观察 `can_dual_status`、`can_dual_cycle_count`、两轴 ID/DLC/数据。预期 status 周期性回到3，cycle_count 每约200 ms增加，ID为0x100/0x200，DLC为7。位置数据可能因轴保持不动而不变；本步不发运动命令。

状态：具体代码已在对话交付，待用户替换、编译、下载和观察。

## 本步用到的 HAL 接口

- `HAL_CAN_ConfigFilter`、`HAL_CAN_Start`：初始化 CAN 接收和启动。
- `HAL_CAN_AddTxMessage`：每轮依次发地址1/2位置读取扩展帧。
- `HAL_CAN_GetRxFifoFillLevel`、`HAL_CAN_GetRxMessage`：非阻塞地取两台回复。
- `HAL_GetTick`：实现200 ms轮询和每次回复500 ms超时。

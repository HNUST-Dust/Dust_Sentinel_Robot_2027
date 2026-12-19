# Dust Sentinel Robot 2027

基于 Zephyr RTOS 与 `zephyr_user` 框架的 2027 哨兵机器人下位机主控固件（MCU：`HPM5E31` / `hpm5e31gn1`）。

## 目录结构

```text
sentinel/
├── algorithm/          # 算法模块（角度等）
├── doc/                # 协议与设计文档
├── modules/            # 业务模块（chassis、gimbal、imu、remotes、boot_confirm）
├── project/            # Zephyr 工程入口、配置、线程（ecat / can / remote）
├── topic/              # 跨模块通信数据结构（ecat_tx_pdo、ecat_rx_pdo、boot_state）
├── LICENSE             # Apache-2.0
└── NOTICE
```

## 核心特性

- **EtherCAT 实时通讯**：256 B 双向 PDO（1 kHz），支持底盘 DJI 电机电流控制、云台达妙电机力矩/使能/失能/设零命令、IMU 与遥控器反馈回传。
- **在线升级与双镜像回滚**：
  - 固件运行在 `slot0_partition`（`0x80040000`，320 KB），支持上位机通过 RxPDO `node_cmd = 1` 触发 `HPM_PPOR` 软复位进入 Bootloader。
  - 试运行阶段自动喂狗 `HPM_EWDG0`，进入 EtherCAT `OP` 后写入持久化 `Confirmed` 状态；异常未确认时看门狗触发复位并由 Bootloader 自动回滚。
- **版本自动上报**：CMake 构建期自动注入 Git Tag 版本号（`APP_FW_VERSION`）与 8 位短 Hash（`APP_GIT_HASH`），通过 TxPDO 偏移 `+165` / `+169` 上报上位机。

## 编译与烧录

```powershell
cd project
west build -b hpm5e31gn1
west flash
```

> 首次使用需先烧录配套的 [Dust_Sentinel_Robot_Bootloader_2027](https://github.com/HNUST-Dust/Dust_Sentinel_Robot_Bootloader_2027)，之后日常更新 APP 可直接通过上位机 EtherCAT OTA 完成。

## 协议文档

- EtherCAT PDO 布局与 Bootloader 通讯协议见 [doc/上位机EtherCAT-PDO与Bootloader通讯协议.md](doc/上位机EtherCAT-PDO与Bootloader通讯协议.md)。

## 开源许可

本项目采用 [Apache-2.0](LICENSE) 协议，版权归属见 [NOTICE](NOTICE)。

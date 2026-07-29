# 应用层宿主机测试

这些测试只编译 `App/Inc` 与 `App/Src`，不依赖 HAL、CMSIS 或 STM32
寄存器。构建产物写入系统临时目录，不会修改 CubeMX 工程文件。

在工程根目录运行：

```powershell
powershell -ExecutionPolicy Bypass -File .\host_tests\run_tests.ps1
```

脚本优先使用 PATH 中的 GCC；未找到 GCC 时，会使用已安装的 Visual
Studio C/C++ 工具集。测试覆盖：

- 七路 ADC 标定与 `Ic/Vca/三相相电压` 重构；
- 无查表相位递推的周期和幅值；
- PI 抗饱和、Tustin QPR 谐振增益、100 Hz 陷波；
- SVPWM 线电压关系、过调制缩放、整流全桥单极性 SPWM；
- 逆变电压外环/电流内环级联；
- 整流实测 `Vin/Vrms` 同相电流参考、1 kHz 慢环和 Vdc 软启动；
- 保护锁存和完整状态机；
- `BoardPower_ConfigValid()==false` 时 RUN/PWM 的硬锁止。

## 接入前必须完成

`App/Src/app_config.c` 中的默认物理标定增益为零，且
`config_valid=false`。实机接入时必须先确认采样增益、极性、保护阈值、
桥臂极性和死区，再由板级适配同时覆盖 `BoardPower_GetConfig()` 与
`BoardPower_ConfigValid()`。只改 `config_valid` 仍会因零增益校验而保持
锁止。板级适配可覆盖弱符号 `BoardPower_GetConfig()`，但不能绕过
`BoardPower_ConfigValid()` 的集中安全校验。

双 ADC `CDR` 帧固定为四个 32 位字：每字低 16 位是 ADC1，高 16 位是
ADC2；rank 依次为 `Iin/Vin`、`Ia/Ib`、`Vab/Vbc`、`Vdc/Vin诊断`。

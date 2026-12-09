# Lab 5 on the Team 14 PCB

Check out `codex/lab5-team14-pcb` and build from the existing Zephyr 4.1 workspace. The base SoC target remains
`nucleo_f401re`. Set `TEAM14_PCB=ON` for both custom STM32F401RET6 MCUs.
Use separate build directories for each role and scope-pad mode.

```sh
west build -b nucleo_f401re /absolute/path/to/repo/stm32/lab3_app -d build-pcb-front -- -DNODE_ID=2 -DLAB5_ENABLED=ON -DTEAM14_PCB=ON
west build -b nucleo_f401re /absolute/path/to/repo/stm32/lab3_app -d build-pcb-rear  -- -DNODE_ID=3 -DLAB5_ENABLED=ON -DTEAM14_PCB=ON
```

For PPS and clock measurements, add `-DTEAM14_PCB_SCOPE=ON` and choose new
build directories. Use the ELF or HEX with an external SWD probe. The `.bin`
application base is 0x08000000. Front J6 and Rear J9 have the same SWD order:
1=target 3V3 reference, 2=SWCLK, 3=SWDIO, 4=GND, 5=NRST, 6=NC. Preserve
the Raft log at 0x08020000..0x0807ffff on subsequent firmware updates.

| Function | Front (U6, N2) | Rear (U10, N3) |
|---|---|---|
| SPI1 SCK / MISO / MOSI | PA5 / PA6 / PA7 | PA5 / PA6 / PA7 |
| MCP2515 CS A / B (low active) | PB6 / PC7 | **PB12** / PC7 |
| MCP2515 INT A / B (low active) | PA10 / PB5 | PA10 / PB5 |
| DEG A / B; left / right lamps | PB3 / PB4; PB9 / PB8 | PB3 / PB4; PB9 / PB8 |
| ERR (high active) | **PA0** (D9 LED) | PC0 (D14 LED) |
| TEST button (active low) | PC13 (SW1) | PC13 (SW3) |
| USART2 debug TX / RX, 115200 | PA2 / PA3 | PA2 / PA3 |
| Local outputs | Servo PA8 (M1 pin 1, TP10); relay marker PB10 (TP11) | Left PWM PB10 (TP20), right PWM PA8 (TP18); PWM_SET PA9 (TP19) |
| L298N direction | — | Left IN1/IN2 = **PB13/PB14**, right IN1/IN2 = PA4/PB0 |

The Rear PCB firmware reverses the drive polarity of the left motor on J10. The right motor on J11 uses the original polarity. Brake and coast use the original pin states on both channels.

**Scope-pad ownership.** Each mode has exactly one writer per pad:

| Board net (default PCB build) | Front pad | Rear pad | PCB scope build |
|---|---|---|---|
| CAN_RX_A / PC10 | TP12 | TP22 | PPS |
| CAN_RX_B / PC11 | TP13 | TP23 | LEADER |
| CAN_TX_A / PC12 | TP14 | TP24 | SYNC |
| CAN_TX_B / PD2 | TP15 | TP25 | REF_RX |

There is no dedicated HZ pad. Observe the hazard phase on the actual turn
lamps. The default PCB build still runs clock synchronization and PPS logging.
The PCB has no TASK_EXEC pad or Rear CMD_RX pad; command counting continues.
Scope probes and logic inputs need a common board ground.

**Reserved sensor inputs.** Front PC4 is the servo-current signal. Rear PC2
and PC3 carry left/right current; PB1 is OVERLOAD. Rear PA0/PA1 are left
encoder A/B, and PB6/PB7 are right encoder A/B. These signals are not driven as
outputs by the PCB profile. The existing Lab 5 speed model and dummy FORCE
telemetry do not acquire these sensors.

**Clock tree.** The STM32 oscillator pads PH0/PH1 are unconnected. Both MCU
profiles select HSI 16 MHz and PLL M=16, N=336, P=4, Q=7. SYSCLK and HCLK
are nominally 84 MHz, PCLK1 is 42 MHz, PCLK2 is 84 MHz, and TIM1/TIM2 both
receive 84 MHz. Front TIM1_CH1 has a 20 ms servo frame. Rear TIM2_CH3 and
TIM1_CH1 have 50 µs motor periods. SPI1 runs from APB2 with an 8 MHz limit
(nominal divider 16 gives 5.25 MHz). Each MCP2515 uses its own 16 MHz
crystal, 500 kbit/s and an 87.5% sample point. The independent watchdog uses LSI.
These are configuration values; actual HSI frequency and PPS alignment require
bench measurement on the assembled PCB.

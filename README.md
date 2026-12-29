# TVC Raptor

TVC Raptor is a flight computer for model rockets that steer with thrust vector control (TVC), which means tilting the motor in flight to keep the rocket upright. It reads the rocket's motion, altitude and position, drives up to four servos, logs data to flash, sends telemetry by radio, and can fire two parachute charges.

![TVC Raptor 3D render](images/board-3d.png)

## Why I built it

I've been interested in model rocketry for quite a while and was initially inspired by BPS space's TVC rockets to work on this problem. After failing miserably multiple times (not even a launch), (truley a dunning kruger curve), I decided to step back, learn more deeply and integrate my knowledge to make this advanced TVC rocket

A TVC rocket needs a fast processor, an IMU, servo outputs, a radio, GPS and parachute outputs all working together. Wiring separate modules together adds weight and loose connections, so this board puts all of it on one 70 x 122 mm PCB that runs from a single 2S battery.

## Features

- **Processor:** STM32H753 (Arm Cortex-M7)
- **Sensors:** ICM-42688-P IMU, MS5611 barometer and MAX-M10S GPS
- **Radio:** LoRa telemetry (Ebyte E22-900M22S, SX1262) and Bluetooth LE (RN4871)
- **Servos:** four outputs with 5 V signals, powered directly from the battery
- **Parachutes:** two outputs with an arm switch, igniter continuity sensing and an ARMED light
- **Logging:** 16 MB of onboard flash
- **Expansion:** header for a ZED-F9P RTK GPS module, plus a 40-pin Raspberry Pi header
- **Power:** 2S LiPo (7.4 V) on an XT30 connector, with a 10 A fuse and separate 5 V and 3.3 V converters
- **Other:** USB, SWD programming header, buzzer and status lights

## Images

| Top | Bottom |
|---|---|
| ![Top of the board](images/board-top.png) | ![Bottom of the board](images/board-bottom.png) |

### PCB layout

4 layers, designed in KiCad 10.

![PCB layout](images/pcb-layout.png)

### Schematic

![Schematic](images/schematic.png)

[Open the full-size schematic (PDF)](schematic.pdf)

## Bill of materials

These are the main parts, with quantities for only one board :). The complete list is in **[BOM.csv](BOM.csv)**: 73 different board parts (175 in total) plus 6 rocket parts. It costs about $298 USD for two assembled boards, and about $530 USD for the whole project, before shipping and tax.
### Flight computer

| Part | What it does | Ref | Qty | Link |
|---|---|---|---|---|
| STM32H753ZIT6 | Main processor | U1 | 1 | [LCSC C730207](https://www.lcsc.com/product-detail/microcontrollers-mcu-mpu-soc_stmicroelectronics-stm32h753zit6_C730207.html) |
| ICM-42688-P | IMU (accelerometer and gyro) | U4 | 1 | [LCSC C1850418](https://www.lcsc.com/product-detail/accelerometers_tdk-invensense-icm-42688-p_C1850418.html) |
| MS561101BA03-50 | Barometer | U5 | 1 | [LCSC C15639](https://www.lcsc.com/product-detail/pressure-sensors_te-connectivity-ms561101ba03-50_C15639.html) |
| MAX-M10S-00B | GPS / GNSS receiver | U10 | 1 | [LCSC C4153167](https://www.lcsc.com/product-detail/gnss-modules_u-blox-max-m10s-00b_C4153167.html) |
| E22-900M22S | LoRa radio (SX1262) | IC2 | 1 | [LCSC C411293](https://www.lcsc.com/product-detail/lora-modules_chengdu-ebyte-elec-tech-e22-900m22s_C411293.html) |
| RN4871-I/RM140 | Bluetooth LE module | U19 | 1 | [LCSC C1137512](https://www.lcsc.com/product-detail/bluetooth-modules_microchip-tech-rn4871-i-rm140_C1137512.html) |
| W25Q128JVFIQ | 16 MB flash for flight logs | IC1 | 1 | [LCSC C2456298](https://www.lcsc.com/product-detail/nor-flash_winbond-elec-w25q128jvfiq-tr_C2456298.html) |
| TPS54625PWPR | 5 V and 3.3 V buck converters | U12, U13 | 2 | [LCSC C485993](https://www.lcsc.com/product-detail/dc-dc-converters_texas-instruments-tps54625pwpr_C485993.html) |
| XGL6060-332MEC | 5 V supply inductor | L9 | 1 | [LCSC C3911776](https://www.lcsc.com/product-detail/power-inductors_coilcraft-xgl6060-332mec_C3911776.html) |
| XGL6060-222MEC | 3.3 V supply inductor | L10 | 1 | [LCSC C3911671](https://www.lcsc.com/product-detail/power-inductors_coilcraft-xgl6060-222mec_C3911671.html) |
| TPS2116DRLR | Switches between USB and battery power | U14 | 1 | [LCSC C3235557](https://www.lcsc.com/product-detail/power-distribution-switches_texas-instruments-tps2116drlr_C3235557.html) |
| AMS1117-3.3 | 3.3 V regulator for USB power | U2 | 1 | [LCSC C6186](https://www.lcsc.com/product-detail/voltage-regulators-linear-low-drop-out-ldo-regulators_advanced-monolithic-systems-ams1117-3-3_C6186.html) |
| SN74AHCT125PWR | 5 V buffer for the servo signals | U17 | 1 | [LCSC C36365](https://www.lcsc.com/product-detail/buffers-drivers-receivers-transceivers_texas-instruments-sn74ahct125pwr_C36365.html) |
| AO3400A | Parachute and buzzer switches | Q2, Q3, Q4 | 3 | [LCSC C20917](https://www.lcsc.com/product-detail/mosfets_alpha-omega-semicon-ao3400a_C20917.html) |
| SISS27DN-T1-GE3 | Battery reverse-polarity protection | Q1 | 1 | [LCSC C506609](https://www.lcsc.com/product-detail/mosfets_vishay-intertech-siss27dn-t1-ge3_C506609.html) |
| 0453010.MR | 10 A battery fuse | F1 | 1 | [LCSC C178995](https://www.lcsc.com/product-detail/disposable-fuses_littelfuse-0453010-mr_C178995.html) |
| 1812L075/24DR | Resettable fuse for the parachute outputs | F2 | 1 | [LCSC C207065](https://www.lcsc.com/product-detail/resettable-fuses_littelfuse-1812l075-24dr_C207065.html) |
| NXB 25V470 10*12.5 | Bulk capacitor | C4 | 1 | [LCSC C350206](https://www.lcsc.com/product-detail/aluminum-electrolytic-capacitors-leaded_samyoung-electronics-nxb-25v470-10-12-5_C350206.html) |
| EEEFK1E471P | Servo supply capacitor | C122 | 1 | [LCSC C248607](https://lcsc.com/product-detail/Aluminum-Electrolytic-Capacitors-SMD_PANASONIC-EEEFK1E471P_C248607.html) |
| USBLC6-2SC6 | ESD protection | U15, U18 | 2 | [LCSC C7519](https://www.lcsc.com/product-detail/esd-and-surge-protection-tvs-esd_stmicroelectronics-usblc6-2sc6_C7519.html) |
| USBLC6-4SC6 | Servo signal ESD protection | U16 | 1 | [LCSC C111212](https://www.lcsc.com/product-detail/esd-and-surge-protection-tvs-esd_stmicroelectronics-usblc6-4sc6_C111212.html) |
| X322524MMB4SI | 24 MHz crystal | Y1 | 1 | [LCSC C70583](https://www.lcsc.com/product-detail/crystals_yxc-crystal-oscillators-x322524mmb4si_C70583.html) |
| TMB12A05 | Buzzer | BZ1 | 1 | [LCSC C96093](https://www.lcsc.com/product-detail/buzzers_jiangsu-huaneng-elec-tmb12a05_C96093.html) |
| XT30U-M | Battery connector | J8 | 1 | [LCSC C99101](https://www.lcsc.com/product-detail/plug_changzhou-amass-elec-xt30u-m_C99101.html) |
| 629105150521 | USB connector | J18 | 1 | [LCSC C2894326](https://www.lcsc.com/product-detail/usb-connectors_wurth-elektronik-629105150521_C2894326.html) |
| U.FL-R-SMT-1(10) | GPS antenna connector | J17 | 1 | [LCSC C88373](https://www.lcsc.com/product-detail/coaxial-connectors-rf_hrs-hirose-u-fl-r-smt-1-10_C88373.html) |
| 1715721 | Arm switch and parachute terminals | J20, J21, J22 | 3 | [LCSC C480516](https://www.lcsc.com/product-detail/screw-terminal-blocks_phoenix-contact-1715721_C480516.html) |
| PZ254V-11-03P | Servo headers | J1, J9, J10, J11 | 4 | [LCSC C2937625](https://www.lcsc.com/product-detail/pin-headers_xfcn-pz254v-11-03p_C2937625.html) |
| PZ254V-11-10P | ZED-F9P header | J19 | 1 | [LCSC C492409](https://www.lcsc.com/product-detail/pin-headers_xfcn-pz254v-11-10p_C492409.html) |
| PZ254V-12-40P | Raspberry Pi header | UCM4 | 1 | [LCSC C22465944](https://www.lcsc.com/product-detail/pin-headers_xfcn-pz254v-12-40p_C22465944.html) |

### Rocket parts

| Part | What it does | Connects to | Qty | Total (USD) | Link |
|---|---|---|---|---|---|
| KST DS215MG V8.0 | High-voltage servo (6.0–8.4 V) for TVC and fins | S1–S4 | 4 | $139.44 | [Rotor Village](https://rotorvillage.ca/kst-ds215mg-v8-0-digital-metal-gear-micro-servo/) |
| Ovonic 2S 850 mAh 7.4 V LiPo, XT30 | Main battery (sold as a 2-pack) | J8 | 1 | $30.80 | [Ampow](https://www.ampow.com/products/2-ovonic-2s-lipo-battery-850mah-2s1p-120c-7-4v-lipo-battery-with-xt30-plug-for-100mm-to-140mm-brushless-whoop-drones-tinywhoop) |
| Molex flexible GNSS antenna (SparkFun GPS-15246) | GPS antenna, U.FL | J17 | 1 | $6.50 | [SparkFun](https://www.sparkfun.com/molex-flexible-gnss-antenna-u-fl-adhesive.html) |
| LoRa flexible PCB antenna, 860–928 MHz (SparkFun WRL-28767) | LoRa antenna, U.FL | IC2 | 1 | $9.95 | [SparkFun](https://www.sparkfun.com/868-915mhz-ism-lora-compact-flexible-pcb-antenna.html) |
| Schurter 0033.4501 rotary switch | Arm switch for the parachute outputs | J20 | 1 | $6.50 | [G.A.G.](https://shop.gag.com/product/rotary-switch/) |
| Black Cat Rocketry phenolic airframe tube | Rocket body tube | – | 1 | $39.06 | [Black Cat Rocketry](https://www.blackcatrocketry.co.uk/products/phenolic-airframe-tube?variant=17621375221811) |
| **Total** | | | | **$232.25** | |


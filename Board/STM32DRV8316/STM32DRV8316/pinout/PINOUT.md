# Brochage — STM32DRV8316

> Fichier **généré** par `Board/_tools/ioc_pinout.py` : ne pas éditer à la main.
> Régénérer : `python Board/_tools/ioc_pinout.py Board/STM32DRV8316/STM32DRV8316/pinout/STM32DRV8316.ioc Board/STM32DRV8316/STM32DRV8316/STM32DRV8316.kicad_sch`

- MCU dans le `.ioc` : **STM32H743VITx** (LQFP100) — `STM32DRV8316.ioc`
- MCU dans le schéma : **STM32H743VGTx** (`U1`) — `STM32DRV8316.kicad_sch`
- ⚠️ Références différentes : `STM32H743VITx` (ioc) vs `STM32H743VGTx` (schéma). Même boîtier et même brochage si seul le suffixe mémoire change (VG = 1 Mo, VI = 2 Mo).
- Généré le 2026-12-20

| Statut | Nombre | Signification |
|---|---|---|
| ✅ ok | 54 | le net KiCad porte le nom ou la fonction du `.ioc` |
| ⚠️ à vérifier | 0 | les deux sont renseignés mais les noms diffèrent |
| ❌ non câblé | 7 | configurée dans le `.ioc`, sans net dans le schéma |
| ➖ hors .ioc | 1 | branchée dans le schéma, libre dans le `.ioc` |

## À regarder

| Broche | Port | Fonction (.ioc) | Nom (.ioc) | Net (KiCad) | Statut |
|---|---|---|---|---|---|
| 22 | PA0 | S_TIM5_CH1 |  |  | ❌ non câblé |
| 23 | PA1 | S_TIM5_CH2 |  |  | ❌ non câblé |
| 67 | PA8 | GPIO_Output |  |  | ❌ non câblé |
| 68 | PA9 | GPIO_Output |  |  | ❌ non câblé |
| 69 | PA10 | GPIO_Output |  |  | ❌ non câblé |
| 77 | PA15 | S_TIM2_CH1_ETR |  |  | ❌ non câblé |
| 89 | PB3 | S_TIM2_CH2 |  |  | ❌ non câblé |

## Par port

| Port | Broche | Fonction (.ioc) | Nom (.ioc) | Net (KiCad) | Statut |
|---|---|---|---|---|---|
| PA0 | 22 | S_TIM5_CH1 |  |  | ❌ non câblé |
| PA1 | 23 | S_TIM5_CH2 |  |  | ❌ non câblé |
| PA2 | 24 | ADCx_INP14 |  | ADC2_INP14 | ✅ ok |
| PA3 | 25 | ADCx_INP15 |  | ADC2_INP15 | ✅ ok |
| PA4 | 28 |  |  |  |  |
| PA5 | 29 | SPI1_SCK |  | SPI1_SCK | ✅ ok |
| PA6 | 30 | ADCx_INP3 |  | ADC1_INP3 | ✅ ok |
| PA7 | 31 | SPI1_MOSI |  | SPI1_MOSI | ✅ ok |
| PA8 | 67 | GPIO_Output |  |  | ❌ non câblé |
| PA9 | 68 | GPIO_Output |  |  | ❌ non câblé |
| PA10 | 69 | GPIO_Output |  |  | ❌ non câblé |
| PA11 | 70 | USB_OTG_FS_DM |  | USB_OTG_DN | ✅ ok |
| PA12 | 71 | USB_OTG_FS_DP |  | USB_OTG_DP | ✅ ok |
| PA13 | 72 | DEBUG_JTMS-SWDIO |  | SWDIO | ✅ ok |
| PA14 | 76 | DEBUG_JTCK-SWCLK |  | SWCLK | ✅ ok |
| PA15 | 77 | S_TIM2_CH1_ETR |  |  | ❌ non câblé |
| PB0 | 34 |  |  |  |  |
| PB1 | 35 |  |  | LED_STATUS | ➖ hors .ioc |
| PB2 | 36 | SPI3_MOSI |  | SPI3_MOSI | ✅ ok |
| PB3 | 89 | S_TIM2_CH2 |  |  | ❌ non câblé |
| PB4 | 90 | SPI1_MISO |  | SPI1_MISO | ✅ ok |
| PB5 | 91 | S_TIM3_CH2 | BREAK | BREAK | ✅ ok |
| PB6 | 92 | I2C1_SCL |  | I2C1_SCL | ✅ ok |
| PB7 | 93 | I2C1_SDA |  | I2C1_SDA | ✅ ok |
| PB8 | 95 | UART4_RX |  | UART4_RX | ✅ ok |
| PB9 | 96 | UART4_TX |  | UART4_TX | ✅ ok |
| PB10 | 46 | SPI2_SCK |  | SPI2_SCK | ✅ ok |
| PB11 | 47 |  |  |  |  |
| PB12 | 51 | UART5_RX |  | UART5_RX | ✅ ok |
| PB13 | 52 | UART5_TX |  | UART5_TX | ✅ ok |
| PB14 | 53 | SPI2_MISO |  | SPI2_MISO | ✅ ok |
| PB15 | 54 | SPI2_MOSI |  | SPI2_MOSI | ✅ ok |
| PC0 | 15 | ADCx_INP10 |  | ADC3_INP10 | ✅ ok |
| PC1 | 16 |  |  |  |  |
| PC2_C | 17 | ADC3_INP0 |  | ADC3_INP0 | ✅ ok |
| PC3_C | 18 | ADC3_INP1 |  | ADC3_INP1 | ✅ ok |
| PC4 | 32 | ADCx_INP4 |  | ADC1_INP4 | ✅ ok |
| PC5 | 33 |  |  |  |  |
| PC6 | 63 | S_TIM8_CH1 |  | TIM8_CH1 | ✅ ok |
| PC7 | 64 | S_TIM8_CH2 |  | TIM8_CH2 | ✅ ok |
| PC8 | 65 | S_TIM8_CH3 |  | TIM8_CH3 | ✅ ok |
| PC9 | 66 |  |  |  |  |
| PC10 | 78 | SPI3_SCK |  | SPI3_SCK | ✅ ok |
| PC11 | 79 | SPI3_MISO |  | SPI3_MISO | ✅ ok |
| PC12 | 80 |  |  |  |  |
| PC13 | 7 |  |  |  |  |
| PC14 | 8 |  |  |  |  |
| PC15 | 9 |  |  |  |  |
| PD0 | 81 | FDCAN1_RX |  | FDCAN1_RX | ✅ ok |
| PD1 | 82 | FDCAN1_TX |  | FDCAN1_TX | ✅ ok |
| PD2 | 83 |  |  |  |  |
| PD3 | 84 | GPIO_Output | SPI4_CS | SPI4_CS | ✅ ok |
| PD4 | 85 | GPIO_Output | SPI3_CS | SPI3_CS | ✅ ok |
| PD5 | 86 | GPIO_Output | SPI2_CS2 | SPI2_CS2 | ✅ ok |
| PD6 | 87 | GPIO_Output | SPI2_CS1 | SPI2_CS1 | ✅ ok |
| PD7 | 88 | GPIO_Output | SPI1_CS | SPI1_CS | ✅ ok |
| PD8 | 55 | GPXTI8 |  | GPIO_EXTI8 | ✅ ok |
| PD9 | 56 | GPIO_Output | FDCAN_ENABLE | FDCAN_ENABLE | ✅ ok |
| PD10 | 57 | GPIO_Output | DRVOFF2 | DRVOFF2 | ✅ ok |
| PD11 | 58 | GPIO_Output | NSLEEP2 | NSLEEP2 | ✅ ok |
| PD12 | 59 | GPIO_Input | NFAULT2 | NFAULT2 | ✅ ok |
| PD13 | 60 | GPIO_Output | DRVOFF1 | DRVOFF1 | ✅ ok |
| PD14 | 61 | GPIO_Output | NSLEEP1 | NSLEEP1 | ✅ ok |
| PD15 | 62 | GPIO_Input | NFAULT1 | NFAULT1 | ✅ ok |
| PE0 | 97 |  |  |  |  |
| PE1 | 98 |  |  |  |  |
| PE2 | 1 | SPI4_SCK |  | SPI4_SCK | ✅ ok |
| PE3 | 2 |  |  |  |  |
| PE4 | 3 |  |  |  |  |
| PE5 | 4 | SPI4_MISO |  | SPI4_MISO | ✅ ok |
| PE6 | 5 | SPI4_MOSI |  | SPI4_MOSI | ✅ ok |
| PE7 | 37 |  |  |  |  |
| PE8 | 38 | UART7_TX |  | UART7_TX | ✅ ok |
| PE9 | 39 | S_TIM1_CH1 |  | TIM1_CH1 | ✅ ok |
| PE10 | 40 |  |  |  |  |
| PE11 | 41 | S_TIM1_CH2 |  | TIM1_CH2 | ✅ ok |
| PE12 | 42 |  |  |  |  |
| PE13 | 43 | S_TIM1_CH3 |  | TIM1_CH3 | ✅ ok |
| PE14 | 44 |  |  |  |  |
| PE15 | 45 |  |  |  |  |
| PH0 | 12 | RCC_OSC_IN |  | PH0_OSCIN | ✅ ok |
| PH1 | 13 | RCC_OSC_OUT |  | PH1_OSCOUT | ✅ ok |

## Par fonction

| Fonction (.ioc) | Nom (.ioc) | Port | Broche | Net (KiCad) |
|---|---|---|---|---|
| ADC3_INP0 |  | PC2_C | 17 | ADC3_INP0 |
| ADC3_INP1 |  | PC3_C | 18 | ADC3_INP1 |
| ADCx_INP10 |  | PC0 | 15 | ADC3_INP10 |
| ADCx_INP14 |  | PA2 | 24 | ADC2_INP14 |
| ADCx_INP15 |  | PA3 | 25 | ADC2_INP15 |
| ADCx_INP3 |  | PA6 | 30 | ADC1_INP3 |
| ADCx_INP4 |  | PC4 | 32 | ADC1_INP4 |
| DEBUG_JTCK-SWCLK |  | PA14 | 76 | SWCLK |
| DEBUG_JTMS-SWDIO |  | PA13 | 72 | SWDIO |
| FDCAN1_RX |  | PD0 | 81 | FDCAN1_RX |
| FDCAN1_TX |  | PD1 | 82 | FDCAN1_TX |
| GPIO_Input | NFAULT1 | PD15 | 62 | NFAULT1 |
| GPIO_Input | NFAULT2 | PD12 | 59 | NFAULT2 |
| GPIO_Output |  | PA8 | 67 |  |
| GPIO_Output |  | PA9 | 68 |  |
| GPIO_Output |  | PA10 | 69 |  |
| GPIO_Output | DRVOFF1 | PD13 | 60 | DRVOFF1 |
| GPIO_Output | DRVOFF2 | PD10 | 57 | DRVOFF2 |
| GPIO_Output | FDCAN_ENABLE | PD9 | 56 | FDCAN_ENABLE |
| GPIO_Output | NSLEEP1 | PD14 | 61 | NSLEEP1 |
| GPIO_Output | NSLEEP2 | PD11 | 58 | NSLEEP2 |
| GPIO_Output | SPI1_CS | PD7 | 88 | SPI1_CS |
| GPIO_Output | SPI2_CS1 | PD6 | 87 | SPI2_CS1 |
| GPIO_Output | SPI2_CS2 | PD5 | 86 | SPI2_CS2 |
| GPIO_Output | SPI3_CS | PD4 | 85 | SPI3_CS |
| GPIO_Output | SPI4_CS | PD3 | 84 | SPI4_CS |
| GPXTI8 |  | PD8 | 55 | GPIO_EXTI8 |
| I2C1_SCL |  | PB6 | 92 | I2C1_SCL |
| I2C1_SDA |  | PB7 | 93 | I2C1_SDA |
| RCC_OSC_IN |  | PH0 | 12 | PH0_OSCIN |
| RCC_OSC_OUT |  | PH1 | 13 | PH1_OSCOUT |
| SPI1_MISO |  | PB4 | 90 | SPI1_MISO |
| SPI1_MOSI |  | PA7 | 31 | SPI1_MOSI |
| SPI1_SCK |  | PA5 | 29 | SPI1_SCK |
| SPI2_MISO |  | PB14 | 53 | SPI2_MISO |
| SPI2_MOSI |  | PB15 | 54 | SPI2_MOSI |
| SPI2_SCK |  | PB10 | 46 | SPI2_SCK |
| SPI3_MISO |  | PC11 | 79 | SPI3_MISO |
| SPI3_MOSI |  | PB2 | 36 | SPI3_MOSI |
| SPI3_SCK |  | PC10 | 78 | SPI3_SCK |
| SPI4_MISO |  | PE5 | 4 | SPI4_MISO |
| SPI4_MOSI |  | PE6 | 5 | SPI4_MOSI |
| SPI4_SCK |  | PE2 | 1 | SPI4_SCK |
| S_TIM1_CH1 |  | PE9 | 39 | TIM1_CH1 |
| S_TIM1_CH2 |  | PE11 | 41 | TIM1_CH2 |
| S_TIM1_CH3 |  | PE13 | 43 | TIM1_CH3 |
| S_TIM2_CH1_ETR |  | PA15 | 77 |  |
| S_TIM2_CH2 |  | PB3 | 89 |  |
| S_TIM3_CH2 | BREAK | PB5 | 91 | BREAK |
| S_TIM5_CH1 |  | PA0 | 22 |  |
| S_TIM5_CH2 |  | PA1 | 23 |  |
| S_TIM8_CH1 |  | PC6 | 63 | TIM8_CH1 |
| S_TIM8_CH2 |  | PC7 | 64 | TIM8_CH2 |
| S_TIM8_CH3 |  | PC8 | 65 | TIM8_CH3 |
| UART4_RX |  | PB8 | 95 | UART4_RX |
| UART4_TX |  | PB9 | 96 | UART4_TX |
| UART5_RX |  | PB12 | 51 | UART5_RX |
| UART5_TX |  | PB13 | 52 | UART5_TX |
| UART7_TX |  | PE8 | 38 | UART7_TX |
| USB_OTG_FS_DM |  | PA11 | 70 | USB_OTG_DN |
| USB_OTG_FS_DP |  | PA12 | 71 | USB_OTG_DP |
| — |  | PB1 | 35 | LED_STATUS |

## Alimentation et broches spéciales

| Broche | Nom | Net (KiCad) |
|---|---|---|
| 6 | VBAT_6 | +3.3V |
| 10 | VSS_10 | GND |
| 11 | VDD_11 | +3.3V |
| 14 | NRST_14 | NRST |
| 19 | VSSA_19 | GNDA |
| 20 | VREF+_20 | VDDA |
| 21 | VDDA_21 | VDDA |
| 26 | VSS_26 | GND |
| 27 | VDD_27 | +3.3V |
| 48 | VCAP_48 | — |
| 49 | VSS_49 | GND |
| 50 | VDD_50 | +3.3V |
| 73 | VCAP_73 | — |
| 74 | VSS_74 | GND |
| 75 | VDD_75 | +3.3V |
| 94 | BOOT0_94 | BOOT0 |
| 99 | VSS_99 | GND |
| 100 | VDD_100 | +3.3V |

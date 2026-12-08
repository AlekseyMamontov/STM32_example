

<img src="img/MultBridge_can_module.jpg" alt="CAN_bridge" width="400">

<img width="400" alt="multi_canbridg" src="https://github.com/user-attachments/assets/068d03c7-37cb-4d90-b140-c5bd263d6bed" />



# MCU_1

FDCAN1  PB8  rx, PB9  tx -  internal can_bus

FDCAN2  PB12 rx, PB13 tx - CAN bridge 1

FDCAN3  PA8  rx, PA15 tx - CAN bridge 1

usb   PA11,PA12

led_status  PA3

# MCU_2 

FDCAN1  PA11 rx, PA12  tx - CAN bridge 2

FDCAN3  PA8  rx, PA15  tx - CAN bridge 2

FDCAN2  PB5 rx, PB6 tx  -- internal can_bus

led_status  PA3

# MCU_3

FDCAN1  PA11  rx, PA12  tx  - CAN bridge 3

FDCAN3  PA8  rx, PA15 tx    - CAN bridge 3

FDCAN2  PB5 rx, PB6 tx  -- internal can_bus

led_status  PA3

bus mcu3 <-> esp32s3

spi cs   PA4

spi sck  PA5

spi miso PA6

spi mosi PA7

# SWD

  1 - rst
  
  2 - swo
  
  3 - swclk
  
  4 - swdio
  
  5 - +3.3V
  
  6 - GND
  

--------------------------------------


# ESP32-S3 

CAN rx io47 , tx io48 - internal bus

spi mosi io11

spi sck  io12

spi miso io13

spi cs   io14

usb  io19, io20

uart txd0, rxdo

led stat  io1

------------------------------------------------
# Zephyr

## stm32g4
west build -p -b mult_canbridge/stm32g473xx/mcu1 zephyr/samples/basic/blinky

west build -p -b mult_canbridge/stm32g473xx/mcu2 zephyr/samples/basic/blinky

west build -p -b mult_canbridge/stm32g473xx/mcu3 zephyr/samples/basic/blinky

## esp32

west build -p -b mult_canbridge/esp32s3/procpu zephyr/samples/basic/blinky

## Nexys 4 DDR / Nexys A7-100T (XC7A100T-CSG324), 100 MHz  --  for top_expo.v (single exhibition build)

## Clock
set_property -dict { PACKAGE_PIN E3   IOSTANDARD LVCMOS33 } [get_ports clk]
create_clock -period 10.000 -name sys_clk [get_ports clk]

## Reset = centre button BTNC
set_property -dict { PACKAGE_PIN N17  IOSTANDARD LVCMOS33 } [get_ports btn_rst]

## Switches (all 16 constrained; the design uses SW0, SW1, SW2, SW5, SW14, SW15)
##   SW0 = engine 0 (UART TX) on/off     SW1 = engine 1 on/off
##   SW2 = SPI internal loopback MOSI->MISO
##   SW15 SW14 = protocol on engine 1:  00 SPI, 01 I2C, 1x UART RX (echo)
##   SW5 = swap SCL / SDA pads (I2C debug)
set_property -dict { PACKAGE_PIN J15  IOSTANDARD LVCMOS33 } [get_ports {sw[0]}]
set_property -dict { PACKAGE_PIN L16  IOSTANDARD LVCMOS33 } [get_ports {sw[1]}]
set_property -dict { PACKAGE_PIN M13  IOSTANDARD LVCMOS33 } [get_ports {sw[2]}]
set_property -dict { PACKAGE_PIN R15  IOSTANDARD LVCMOS33 } [get_ports {sw[3]}]
set_property -dict { PACKAGE_PIN R17  IOSTANDARD LVCMOS33 } [get_ports {sw[4]}]
set_property -dict { PACKAGE_PIN T18  IOSTANDARD LVCMOS33 } [get_ports {sw[5]}]
set_property -dict { PACKAGE_PIN U18  IOSTANDARD LVCMOS33 } [get_ports {sw[6]}]
set_property -dict { PACKAGE_PIN R13  IOSTANDARD LVCMOS33 } [get_ports {sw[7]}]
set_property -dict { PACKAGE_PIN T8   IOSTANDARD LVCMOS18 } [get_ports {sw[8]}]
set_property -dict { PACKAGE_PIN U8   IOSTANDARD LVCMOS18 } [get_ports {sw[9]}]
set_property -dict { PACKAGE_PIN R16  IOSTANDARD LVCMOS33 } [get_ports {sw[10]}]
set_property -dict { PACKAGE_PIN T13  IOSTANDARD LVCMOS33 } [get_ports {sw[11]}]
set_property -dict { PACKAGE_PIN H6   IOSTANDARD LVCMOS33 } [get_ports {sw[12]}]
set_property -dict { PACKAGE_PIN U12  IOSTANDARD LVCMOS33 } [get_ports {sw[13]}]
set_property -dict { PACKAGE_PIN U11  IOSTANDARD LVCMOS33 } [get_ports {sw[14]}]
set_property -dict { PACKAGE_PIN V10  IOSTANDARD LVCMOS33 } [get_ports {sw[15]}]

## LEDs LD0..LD7: SPI byte read back / whole degrees C / ASCII code of last key
set_property -dict { PACKAGE_PIN H17  IOSTANDARD LVCMOS33 } [get_ports {led[0]}]
set_property -dict { PACKAGE_PIN K15  IOSTANDARD LVCMOS33 } [get_ports {led[1]}]
set_property -dict { PACKAGE_PIN J13  IOSTANDARD LVCMOS33 } [get_ports {led[2]}]
set_property -dict { PACKAGE_PIN N14  IOSTANDARD LVCMOS33 } [get_ports {led[3]}]
set_property -dict { PACKAGE_PIN R18  IOSTANDARD LVCMOS33 } [get_ports {led[4]}]
set_property -dict { PACKAGE_PIN V17  IOSTANDARD LVCMOS33 } [get_ports {led[5]}]
set_property -dict { PACKAGE_PIN U17  IOSTANDARD LVCMOS33 } [get_ports {led[6]}]
set_property -dict { PACKAGE_PIN U16  IOSTANDARD LVCMOS33 } [get_ports {led[7]}]

## LEDs LD8..LD15: not used, driven off
set_property -dict { PACKAGE_PIN V16  IOSTANDARD LVCMOS33 } [get_ports {led_hi[0]}]
set_property -dict { PACKAGE_PIN T15  IOSTANDARD LVCMOS33 } [get_ports {led_hi[1]}]
set_property -dict { PACKAGE_PIN U14  IOSTANDARD LVCMOS33 } [get_ports {led_hi[2]}]
set_property -dict { PACKAGE_PIN T16  IOSTANDARD LVCMOS33 } [get_ports {led_hi[3]}]
set_property -dict { PACKAGE_PIN V15  IOSTANDARD LVCMOS33 } [get_ports {led_hi[4]}]
set_property -dict { PACKAGE_PIN V14  IOSTANDARD LVCMOS33 } [get_ports {led_hi[5]}]
set_property -dict { PACKAGE_PIN V12  IOSTANDARD LVCMOS33 } [get_ports {led_hi[6]}]
set_property -dict { PACKAGE_PIN V11  IOSTANDARD LVCMOS33 } [get_ports {led_hi[7]}]

## USB-UART (PuTTY at 115200 8N1)
set_property -dict { PACKAGE_PIN D4   IOSTANDARD LVCMOS33 } [get_ports usb_tx]
set_property -dict { PACKAGE_PIN C4   IOSTANDARD LVCMOS33 } [get_ports usb_rx]

## On-board ADT7420 temperature sensor (I2C address 0x4B), open drain
set_property -dict { PACKAGE_PIN C14  IOSTANDARD LVCMOS33 PULLUP true } [get_ports tmp_scl]
set_property -dict { PACKAGE_PIN C15  IOSTANDARD LVCMOS33 PULLUP true } [get_ports tmp_sda]

## PMOD JA: JA1 UART TX, JA2 SCK, JA3 MOSI, JA4 MISO, JA7 SDA copy, JA8 SCL copy
set_property -dict { PACKAGE_PIN C17  IOSTANDARD LVCMOS33 PULLUP true } [get_ports {pio[0]}]
set_property -dict { PACKAGE_PIN D18  IOSTANDARD LVCMOS33 PULLUP true } [get_ports {pio[1]}]
set_property -dict { PACKAGE_PIN E18  IOSTANDARD LVCMOS33 PULLUP true } [get_ports {pio[2]}]
set_property -dict { PACKAGE_PIN G17  IOSTANDARD LVCMOS33 PULLUP true } [get_ports {pio[3]}]
set_property -dict { PACKAGE_PIN D17  IOSTANDARD LVCMOS33 PULLUP true } [get_ports {pio[4]}]
set_property -dict { PACKAGE_PIN E17  IOSTANDARD LVCMOS33 PULLUP true } [get_ports {pio[5]}]
set_property -dict { PACKAGE_PIN F18  IOSTANDARD LVCMOS33 PULLUP true } [get_ports {pio[6]}]
set_property -dict { PACKAGE_PIN G18  IOSTANDARD LVCMOS33 PULLUP true } [get_ports {pio[7]}]

## Slow protocol pins driven from registers: don't time them against clk
set_false_path -to   [get_ports {pio[*] usb_tx led[*] led_hi[*] tmp_scl tmp_sda}]
set_false_path -from [get_ports {pio[*] sw[*] btn_rst usb_rx tmp_scl tmp_sda}]

set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]

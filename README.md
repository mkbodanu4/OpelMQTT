# OpelMQTT

Prototype of a simple but useful MQTT client for the Opel Astra H vehicle.
Data collection only from SWCAN (GMLAN).

# Hardware

1. ESP32 dev board
2. MCP2515 CAN controller
3. SIM800L GSM module
4. NEO-6M GPS module 
5. LM2596 DC-DC converter
6. Opel Astra H vehicle

# Software

1. Arduino IDE
2. MQTT broker
3. Home Assistant

# Libraries

1. StreamDebugger library
2. EspSoftwareSerial library
3. TinyGSM library
4. PubSubClient library
5. ArduinoJson library
6. TinyGPS library

# Connections

**MCP2515** SPI bus -> ESP32: SPI bus (CS - 5, INT - 21, SCK - 18, MISO - 19, MOSI - 23)

**SIM800L** UART -> ESP32: UART2 pins (RX - 16, TX - 17)

**NEO-6M** UART -> ESP32: Software UART (RX pin 26, TX pin 27)

# Useful links

1. [Car-CAN-Message-DB](https://github.com/JJToB/Car-CAN-Message-DB)

# Support author

Check the details on how to support the author [HERE](https://diy.manko.pro/en/support-this-blog/). Thanks!

# License

MIT license
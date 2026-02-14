# STM32 Smart Fan Controller

A "Smart Fan" embedded project built on the **STM32G0** microcontroller series. This project implements a temperature-controlled cooling system with a TFT dashboard, current-based stall detection, and user-configurable temperature thresholds. Designed as a hands-on learning experience, this project explores embedded systems development and serves as a practical study in hardware-software integration

## Project Overview
This system monitors ambient temperature using a thermistor and automatically adjusts a DC motor's speed to maintain a target temperature. It features a graphical interface for real-time monitoring and configuration, and safety features to detect motor faults via current sensing.

### Key Features
* **Automatic Speed Control:** Adjusts PWM duty cycle (Low/Medium/High) based on the delta between current temperature and target goal.
* **Stall Detection:** Monitors motor current via **INA219** (I2C). If current exceeds safety thresholds (stall condition), the motor is cut off to prevent damage.
* **Graphical Dashboard:** drive an **ILI9341 TFT Display** (SPI) to show:
    * Current Temperature
    * Target Goal Temperature
    * System Status (Active/Setup)
* **User Interface:** Joystick integration to toggle between "Monitor Mode" and "Setup Mode" and to adjust target temperature.

## Hardware Architecture

* **Microcontroller:** STM32G071RBTx
* **Display:** 2.4" TFT LCD (ILI9341) via SPI
* **Sensors:** * **INA219** High-Side DC Current Sensor (I2C) for motor monitoring.
    * **NTC Thermistor** (ADC) for temperature reading.
* **Actuator:** DC Fan driven using PWM.

### Pin Configuration
| Component | STM32 Pin | Peripheral |
| :--- | :--- | :--- |
| **Motor PWM** | PA8 | TIM1_CH1 |
| **LCD CS** | PC11 | GPIO Output |
| **LCD DC** | PC12 | GPIO Output |
| **LCD RST** | PC10 | GPIO Output |
| **Joystick** | PC3 | GPIO Input (EXTI) |
| **Current Sensor** | PA9/PA10 | I2C1 (SCL/SDA) |

## Software Logic

The system operates as a finite state machine:

1.  **Monitor Mode (`eState = 1`):**
    * Reads ADC values from the thermistor to calculate temperature.
    * Compares actual temp vs. goal temp.
    * Adjusts fan speed (Stop, 50%, 75%, 100%) based on the difference.
    * Continuously polls the INA219 sensor; if current spikes (indicating a physical jam), the motor is stopped.

2.  **Setup Mode (`eState = 0`):**
    * Disables the motor.
    * Reads user input via Joystick/Potentiometer to increment or decrement the target "Goal" temperature.
    * Updates the UI with the new setpoint.

## How to Build
1.  Open **STM32CubeIDE**.
2.  Import the project: `File > Import > General > Existing Projects` into Workspace.
3.  Select the project directory.
4.  Build the project (Hammer icon) to generate the binary.

## Future Improvements
* Implement PID control for smoother fan speed transitions.

## Credits & Acknowledgements
* **ILI9341 Driver:** Adapted from the work by [martnak](https://github.com/martnak/STM32-ILI9341).
* **INA219 Driver:** Authored by Piotr Smolen.
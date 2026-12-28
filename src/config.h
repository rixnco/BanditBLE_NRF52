#ifndef __CONFIG_H__
#define __CONFIG_H__

// ==================== User/Board configuration ====================


// Onboard XIAO LEDs (LED_RED, LED_GREEN)
#define LED_ON      LED_STATE_ON
#define LED_OFF     !LED_STATE_ON

// External "connection state" LED (connector J2), driven by a 2N7002: active high
#define CONN_LED_PIN  2             // D2 (P0.28)
#define CONN_LED_ON   HIGH
#define CONN_LED_OFF  LOW

// Push button SW1, wired to GND: use INPUT_PULLUP, pressed = LOW (not used by the firmware yet)
#define BUTTON_PIN    10            // D10 (P1.15)




// Crankshaft sensor feature.
#define CRANKSHAFT_INT_PIN    6   // D6 (P1.11): MAX9924 COUT, open-drain, 10k pull-up to 3V3
#define CRANKSHAFT_TEETH      22   // number of VRS pulses per crankshaft revolution



// Wheel speed sensor feature.
// Comment to disable.
#define ENABLE_SPEED_SENSOR

#ifdef ENABLE_SPEED_SENSOR
#define WHEEL_INT_PIN          1   // D1 (P0.03) : VSS capteur boîte de vitesses, via 100k + BAT54S

// VSS boîte de vitesses GSF650 : ~4 impulsions / tour arbre secondaire.
// Rapport final GSF650 : 43/17 = 2.529 → ~10.1 impulsions / tour roue.
// !! VALEUR A CALIBRER : compter les impulsions à vitesse connue et ajuster.
// Procédure : rouler à 50 km/h, mesurer fréquence (Hz) → pulses/km = Hz / (50/3.6)
#define WHEEL_ABS_TEETH       10   // impulsions VSS par tour roue (à calibrer !)

#define WHEEL_CIRCUMF_MM    2150   // Circonférence pneu 140/70R17 en mm
#endif

// Accelerometer feature.
// Comment to disable.
#define ENABLE_ACCELEROMETER

#ifdef ENABLE_ACCELEROMETER
#define IMU_INT_PIN            3   // D3 (P0.29): MPU6050 INT (wired on the board, not used by the firmware yet)

// Select IMU type: LSM6DS3 or MPU6050 (DMP mode)
// Uncomment one:
// #define IMU_USE_LSM6DS3
#define IMU_USE_MPU6050_DMP

#ifdef IMU_USE_LSM6DS3
#define IMU_I2C_ADDR          0x6A   // LSM6DS3 I2C address
#define IMU_I2C_BUS           1      // Wire1 (I2C1)
#define IMU_I2C_SDA           7      // P0_07 (SDA for I2C1)
#define IMU_I2C_SCL           27     // P0_27 (SCL for I2C1)
#define IMU_ACCEL_SCALE       2      // ±2g (for optimal precision)
#define IMU_ACCEL_ODR         3      // 104 Hz (close to 100ms BLE period)
#endif

#ifdef IMU_USE_MPU6050_DMP
#define IMU_I2C_BUS           0      // Wire (I2C0)
#define IMU_I2C_SDA           4      // P0_04 (SDA for I2C0)
#define IMU_I2C_SCL           5      // P0_05 (SCL for I2C0)
#define IMU_ACCEL_RANGE       2      // 0=±2g, 1=±4g, 2=±8g, 3=±16g (±8g for motorcycling)
#define IMU_ACCEL_LSB_PER_G   (16384 >> IMU_ACCEL_RANGE)  // raw units per g: 4096 at ±8g
#define IMU_DLPF_BW           4      // DLPF: 0=260Hz, 1=184Hz, 2=94Hz, 3=44Hz, 4=21Hz, 5=10Hz, 6=5Hz
#define IMU_ZERO_CALIB        1      // Enable zero-g calibration at startup (100 samples @ rest)
#endif
#endif

// Gear feature
#define GEAR_PIN              PIN_A0   // D0 (P0.02)

// Default ADC thresholds (8-bit) used to map gearbox sensor value to gears.
// Measured values: G1=90 / G2=114 / G3=149 / G4=179 / G5=212 / G6=227 / N=242
#define DEFAULT_GEAR1         102
#define DEFAULT_GEAR2         131
#define DEFAULT_GEAR3         164
#define DEFAULT_GEAR4         195
#define DEFAULT_GEAR5         219
#define DEFAULT_GEAR6         234


// USB terminal feature: prompt, line editing and history on the USB serial port.
// Comment to get the raw serial protocol, without echo (for a program on the PC).
#define ENABLE_USB_CONSOLE


// Storage feature

// Persist settings in external SPI flash (P25Q16H).
// Comment this define to use BLEBondStore internal storage instead.
#define SETTINGS_USE_EXTERNAL_FLASH

// Address of the settings page in external flash (last 4 KB sector)
#ifdef SETTINGS_USE_EXTERNAL_FLASH
#define SETTINGS_FLASH_ADDR   0x1FF000UL
#endif


// Debug traces feature (Serial1, connector J4).
// Uncomment to enable.
// #define ENABLE_DEBUG_LOG

#define LOG_UART_RX_PIN       7   // D7 (P1.12): J4 pin 2
#define LOG_UART_TX_PIN       8   // D8 (P1.13): J4 pin 3
#define LOG_UART_BAUDRATE     115200

// Trace levels: each level includes the ones above it
#define LOG_LVL_NONE          0
#define LOG_LVL_ERROR         1
#define LOG_LVL_INFO          2
#define LOG_LVL_DEBUG         3
#define LOG_LVL_TRACE         4   // periodic values, every REFRESH_RATE ms

// Level of the modules that keep LOG_LEVEL_DEFAULT below
#ifndef LOG_LEVEL_DEFAULT
#define LOG_LEVEL_DEFAULT     LOG_LVL_INFO
#endif

// Level per module. Can also be set in platformio.ini: -DLOG_LEVEL_GEAR=LOG_LVL_TRACE
#ifndef LOG_LEVEL_MAIN
#define LOG_LEVEL_MAIN        LOG_LEVEL_DEFAULT   // startup
#endif
#ifndef LOG_LEVEL_RPM
#define LOG_LEVEL_RPM         LOG_LEVEL_DEFAULT   // crankshaft sensor
#endif
#ifndef LOG_LEVEL_SPEED
#define LOG_LEVEL_SPEED       LOG_LEVEL_DEFAULT   // speed sensor
#endif
#ifndef LOG_LEVEL_GEAR
#define LOG_LEVEL_GEAR        LOG_LEVEL_DEFAULT   // gear position
#endif
#ifndef LOG_LEVEL_IMU
#define LOG_LEVEL_IMU         LOG_LEVEL_DEFAULT   // accelerometer
#endif
#ifndef LOG_LEVEL_BLE
#define LOG_LEVEL_BLE         LOG_LEVEL_DEFAULT   // connection, notifications
#endif
#ifndef LOG_LEVEL_PROTO
#define LOG_LEVEL_PROTO       LOG_LEVEL_DEFAULT   // serial / BLE UART commands
#endif
#ifndef LOG_LEVEL_SETTINGS
#define LOG_LEVEL_SETTINGS    LOG_LEVEL_DEFAULT   // settings and external flash
#endif



#endif

#![no_std]
#![no_main]

use acs_protocol as protocol;
use defmt::*;
use defmt_rtt as _;
use panic_probe as _;

use embassy_executor::Spawner;
use embassy_stm32::i2c::{self, I2c};
use embassy_stm32::mode::{Async, Blocking};
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::{self, UartTx};
use embassy_time::{with_timeout, Duration, Ticker, Timer};

use crate::madgwick::Madgwick;

mod madgwick;

const UART_TX_PIN: TxPin = TxPin::PA9;
const MPU6050_I2C1_REMAP: bool = false; // false: PB6/PB7, true: PB8/PB9
const UART_BAUD_RATE: u32 = 115_200;
const UART_TX_TIMEOUT_MS: u64 = 5;
const SAMPLE_RATE_HZ: u64 = 100;
const SENSOR_RETRY_MS: u64 = 100;

#[allow(dead_code)]
enum TxPin {
    PA9,  // USART1
    PA2,  // USART2
    PB10, // USART3
}

const MPU6050_ADDR: u8 = 0x68; // Default I2C address (AD0 = GND)
const REG_WHO_AM_I: u8 = 0x75; // Should read 0x68
const REG_PWR_MGMT_1: u8 = 0x6B; // Power management
const REG_ACCEL_XOUT_H: u8 = 0x3B; // Start of 14-byte data block

// Default ranges: Accelerometer 2g, Gyroscope 250deg/s
const ACCEL_SCALE: f32 = 16384.0; // LSB/g
const GYRO_SCALE: f32 = 131.0; // LSB/(°/s)

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_stm32::init(Default::default());
    let mut uart_config = usart::Config::default();
    uart_config.baudrate = UART_BAUD_RATE;
    let tx = match UART_TX_PIN {
        TxPin::PA9 => UartTx::new(p.USART1, p.PA9, p.DMA1_CH4, uart_config),
        TxPin::PA2 => UartTx::new(p.USART2, p.PA2, p.DMA1_CH7, uart_config),
        TxPin::PB10 => UartTx::new(p.USART3, p.PB10, p.DMA1_CH2, uart_config),
    };
    let mut tx = match tx {
        Ok(tx) => Some(tx),
        Err(e) => {
            error!("IMU UART configuration failed: {:?}", e);
            None
        }
    };

    let mut i2c_config = i2c::Config::default();
    i2c_config.timeout = Duration::from_millis(10);
    loop {
        // Reinitialize I2C after an error to clear a partially completed transaction.
        let mut i2c = if MPU6050_I2C1_REMAP {
            I2c::new_blocking(
                &mut p.I2C1,
                &mut p.PB8,
                &mut p.PB9,
                Hertz(400_000),
                i2c_config,
            )
        } else {
            I2c::new_blocking(
                &mut p.I2C1,
                &mut p.PB6,
                &mut p.PB7,
                Hertz(400_000),
                i2c_config,
            )
        };
        if let Err(e) = stream_orientation(&mut i2c, tx.as_mut()).await {
            warn!("MPU6050 I2C error: {:?}. Retrying initialization.", e);
        }
        drop(i2c);
        Timer::after_millis(SENSOR_RETRY_MS).await;
    }
}

async fn stream_orientation(
    i2c: &mut I2c<'_, Blocking>,
    mut tx: Option<&mut UartTx<'_, Async>>,
) -> Result<(), i2c::Error> {
    let mut who_am_i = [0u8];
    i2c.blocking_write_read(MPU6050_ADDR, &[REG_WHO_AM_I], &mut who_am_i)?;
    if who_am_i[0] != 0x68 {
        warn!("Unexpected WHO_AM_I value (was {})", who_am_i[0]);
        return Ok(());
    }

    // Writing 0x00 to PWR_MGMT_1 wakes it up and uses the internal 8MHz oscillator.
    i2c.blocking_write(MPU6050_ADDR, &[REG_PWR_MGMT_1, 0x00])?;
    Timer::after_millis(100).await;
    info!("MPU6050 awakened.");

    let mut ticker = Ticker::every(Duration::from_hz(SAMPLE_RATE_HZ));
    let dt = 1.0 / SAMPLE_RATE_HZ as f32;
    let mut orientation = Madgwick::new(0.1);
    let mut frame = [0; protocol::MAX_FRAME_LEN];

    loop {
        ticker.next().await;
        let mut buf = [0u8; 14];

        // Read from ACCEL_XOUT_H (0x3B) sequentially for 14 bytes.
        // This atomically captures Accel X/Y/Z, Temp, and Gyro X/Y/Z.
        i2c.blocking_write_read(MPU6050_ADDR, &[REG_ACCEL_XOUT_H], &mut buf)?;

        let accel_x_raw = i16::from_be_bytes([buf[0], buf[1]]);
        let accel_y_raw = i16::from_be_bytes([buf[2], buf[3]]);
        let accel_z_raw = i16::from_be_bytes([buf[4], buf[5]]);

        let gyro_x_raw = i16::from_be_bytes([buf[8], buf[9]]);
        let gyro_y_raw = i16::from_be_bytes([buf[10], buf[11]]);
        let gyro_z_raw = i16::from_be_bytes([buf[12], buf[13]]);

        let ax = accel_x_raw as f32 / ACCEL_SCALE;
        let ay = accel_y_raw as f32 / ACCEL_SCALE;
        let az = accel_z_raw as f32 / ACCEL_SCALE;

        let gx = (gyro_x_raw as f32 / GYRO_SCALE).to_radians();
        let gy = (gyro_y_raw as f32 / GYRO_SCALE).to_radians();
        let gz = (gyro_z_raw as f32 / GYRO_SCALE).to_radians();

        orientation.update(gx, gy, gz, ax, ay, az, dt);

        if let Some(tx) = tx.as_deref_mut() {
            let len = protocol::encode(orientation.quaternion().to_euler_degrees(), &mut frame);
            match with_timeout(
                Duration::from_millis(UART_TX_TIMEOUT_MS),
                tx.write(&frame[..len]),
            )
            .await
            {
                Ok(Ok(())) => {}
                Ok(Err(e)) => warn!("IMU UART write failed: {:?}", e),
                Err(_) => warn!("IMU UART write timed out"),
            }
        }
    }
}

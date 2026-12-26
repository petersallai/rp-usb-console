#![no_std]
#![doc = include_str!("../README.md")]
#![warn(missing_docs)]

//! USB CDC logging & command channel for RP2040 (embassy).
//!
//! This crate provides a zero-heap solution for bidirectional USB communication
//! on RP2040 microcontrollers using the Embassy async framework. It enables both
//! logging output and line-buffered command input (terminated by `\r`, `\n`, or
//! `\r\n`) over a standard USB CDC ACM interface.
//!
//! # Quick Start
//!
//! ```rust,no_run
//! use embassy_executor::Spawner;
//! use embassy_sync::channel::Channel;
//! use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
//! use log::info;
//! use rp_usb_console::USB_READ_BUFFER_SIZE;
//!
//! // Create a channel for receiving line-buffered commands from USB
//! static COMMAND_CHANNEL: Channel<CriticalSectionRawMutex, [u8; USB_READ_BUFFER_SIZE], 4> = Channel::new();
//!
//! #[embassy_executor::main]
//! async fn main(spawner: Spawner) {
//!     let p = embassy_rp::init(Default::default());
//!     
//!     // Initialize USB logging with Info level
//!     rp_usb_console::start(
//!         spawner,
//!         log::LevelFilter::Info,
//!         p.USB,
//!         Some(COMMAND_CHANNEL.sender()),
//!     );
//!     
//!     // Now you can use standard log macros
//!     info!("Hello over USB!");
//!     
//!     // Handle incoming commands in a separate task
//!     spawner.spawn(command_handler()).unwrap();
//! }
//!
//! #[embassy_executor::task]
//! async fn command_handler() {
//!     let receiver = COMMAND_CHANNEL.receiver();
//!     loop {
//!         let command = receiver.receive().await;
//!         // Process received command data (trailing zeros may be present)
//!         info!("Received command: {:?}", command);
//!     }
//! }
//! ```
//!
//! # Features
//!
//! - **Zero-heap operation**: All buffers are fixed-size and statically allocated
//! - **Non-blocking logging**: Messages are dropped and counted rather than blocking when channels are full
//! - **USB CDC ACM**: Standard USB serial interface compatible with most terminal programs
//! - **Packet fragmentation**: Large messages are automatically split for reliable transmission
//! - **Bidirectional**: Both log output and line-buffered command input over the same USB connection
//! - **Configurable command sink**: Forward parsed commands to your own channel or disable command forwarding entirely
//! - **Embassy integration**: Designed for Embassy's async executor on RP2040
//!
//! # Design Principles
//!
//! This crate prioritizes:
//! - **Real-time behavior**: Never blocks the caller, even when USB is disconnected
//! - **Memory efficiency**: Fixed buffers with no dynamic allocation
//! - **Reliability**: Fragmented transmission reduces host-side latency issues
//! - **Safety**: Single-core assumptions with proper synchronization primitives

use core::cell::{Cell, RefCell, UnsafeCell};
use core::cmp::min;
use core::fmt::Write;
use critical_section::Mutex as CsMutex;
use embassy_executor::Spawner;
use embassy_rp::peripherals::USB;
use embassy_rp::usb::{Driver, InterruptHandler};
use embassy_rp::{bind_interrupts, Peri};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::{Channel, Sender};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver, Sender as UsbSender, State};
use embassy_usb::{Builder, UsbDevice};
use log::{Level, LevelFilter, Log, Metadata, Record};
use rp2040_hal::rom_data::reset_to_usb_boot;

mod line;
use line::{has_room, LogPrefix};
pub use line::{LogMessage, LOG_PREFIX_CAPACITY};

bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => InterruptHandler<USB>;
});

const MODULE_FILTER_CAPACITY: usize = 255;
/// Size (in bytes) of the receive buffer used to accumulate incoming USB command data before processing.
///
/// Applications that forward commands should allocate their channels using this
/// buffer size to avoid truncation.
pub const USB_READ_BUFFER_SIZE: usize = 255;

#[derive(Copy, Clone)]
struct LogModuleSettings {
    module_filter: [u8; MODULE_FILTER_CAPACITY],
    module_filter_len: usize,
    module_level: LevelFilter,
    other_level: LevelFilter,
}

impl LogModuleSettings {
    fn new(module_name: &str, module_level: LevelFilter, other_level: LevelFilter) -> Self {
        let mut buf = [0u8; MODULE_FILTER_CAPACITY];
        let bytes = module_name.as_bytes();
        let len = min(bytes.len(), MODULE_FILTER_CAPACITY);
        buf[..len].copy_from_slice(&bytes[..len]);

        Self {
            module_filter: buf,
            module_filter_len: len,
            module_level,
            other_level,
        }
    }

    fn module_name(&self) -> &str {
        core::str::from_utf8(&self.module_filter[..self.module_filter_len]).unwrap_or("")
    }
}

/// Channel type for sending log messages from the application to the USB sender task.
///
/// Each `LogMessage` contains a 384-byte buffer, so the total memory usage of this channel is
/// approximately `CAPACITY × 384` bytes plus channel bookkeeping: a balance between buffering
/// bursty logs and conserving RAM on RP2040-class MCUs. Lines that find it full are counted
/// ([`LOST_LINES`]).
type LogChannel = Channel<CriticalSectionRawMutex, LogMessage, 10>;
static LOG_CHANNEL: LogChannel = Channel::new();

// Log settings protected by critical section for dual-core safety.
// RP2040's critical sections use hardware spinlocks to synchronize between cores.
static LOG_SETTINGS: CsMutex<RefCell<Option<LogModuleSettings>>> = CsMutex::new(RefCell::new(None));

/// Read current log settings (inside critical section).
#[inline]
fn get_log_settings() -> Option<LogModuleSettings> {
    critical_section::with(|cs| *LOG_SETTINGS.borrow(cs).borrow())
}

/// Update log settings (inside critical section).
#[inline]
fn set_log_settings(settings: Option<LogModuleSettings>) {
    critical_section::with(|cs| {
        *LOG_SETTINGS.borrow(cs).borrow_mut() = settings;
    });
}

/// Written in front of the text of every line; empty until set.
static LOG_PREFIX: CsMutex<Cell<LogPrefix>> = CsMutex::new(Cell::new(LogPrefix::new()));

/// Lines that found the channel full since the last line that got through.
static LOST_LINES: CsMutex<Cell<u32>> = CsMutex::new(Cell::new(0));

/// Puts `prefix` in front of the text of every following line:
/// `[LEVEL] module: <prefix>text`, for example to tell several devices apart.
/// At most [`LOG_PREFIX_CAPACITY`] bytes; the rest is cut off.
///
/// ```rust,ignore
/// rp_usb_console::set_log_prefix(format_args!("[{}] ", device_id));
/// ```
pub fn set_log_prefix(prefix: core::fmt::Arguments<'_>) {
    let mut text = LogPrefix::new();
    let _ = text.write_fmt(prefix);
    critical_section::with(|cs| LOG_PREFIX.borrow(cs).set(text));
}

/// Counts `lines` more lost lines.
fn count_lost(lines: u32) {
    critical_section::with(|cs| {
        let lost = LOST_LINES.borrow(cs);
        lost.set(lost.get().saturating_add(lines));
    });
}

/// Formats one line and queues it; `false` if the channel is full. Out of
/// line: its frame holds the line twice, and `log` calls it twice.
#[inline(never)]
fn queue_line(level: Level, module: &str, text: core::fmt::Arguments<'_>) -> bool {
    let mut message = LogMessage::new();
    let prefix = critical_section::with(|cs| LOG_PREFIX.borrow(cs).get());
    let _ = write!(message, "[{}] {}: {}", level, module, prefix.as_str());
    let _ = message.write_fmt(text);
    message.end_line();
    LOG_CHANNEL.try_send(message).is_ok()
}

fn parse_level_filter(token: &str) -> Option<LevelFilter> {
    let mut chars = token.chars();
    let ch = chars.next()?.to_ascii_uppercase();
    if chars.next().is_some() {
        return None;
    }
    match ch {
        'T' => Some(LevelFilter::Trace),
        'D' => Some(LevelFilter::Debug),
        'I' => Some(LevelFilter::Info),
        'W' => Some(LevelFilter::Warn),
        'E' => Some(LevelFilter::Error),
        'O' => Some(LevelFilter::Off),
        _ => None,
    }
}

fn level_allowed(filter: LevelFilter, level: Level) -> bool {
    match filter.to_level() {
        Some(max) => level <= max,
        None => false,
    }
}

/// Internal logger implementation that forwards formatted lines to the USB channel.
///
/// This logger formats log records and sends them through the internal channel
/// to be transmitted over USB. If the channel is full, the line is counted
/// instead of formatted, and the next line that gets through is preceded by one
/// that states how many were lost.
struct USBLogger;

impl Log for USBLogger {
    fn enabled(&self, _metadata: &Metadata) -> bool {
        true
    }

    fn log(&self, record: &Record) {
        if self.enabled(record.metadata()) {
            let should_emit = match get_log_settings() {
                Some(settings) => {
                    let module_name = settings.module_name();
                    let target_filter = match record.module_path() {
                        Some(path) if !module_name.is_empty() && path.contains(module_name) => {
                            settings.module_level
                        }
                        _ => settings.other_level,
                    };
                    level_allowed(target_filter, record.level())
                }
                None => true,
            };

            if !should_emit {
                return;
            }

            // Before the formatting: with nobody connected the channel stays full.
            let lost = critical_section::with(|cs| LOST_LINES.borrow(cs).get());
            if !has_room(LOG_CHANNEL.free_capacity(), lost) {
                count_lost(1);
                return;
            }
            let lost = critical_section::with(|cs| LOST_LINES.borrow(cs).replace(0));
            // At the level of the line that follows: it has passed the filter.
            if lost > 0
                && !queue_line(
                    record.level(),
                    module_path!(),
                    format_args!("{} lines lost", lost),
                )
            {
                count_lost(lost);
            }
            if !queue_line(
                record.level(),
                record.module_path().unwrap_or(""),
                *record.args(),
            ) {
                count_lost(1);
            }
        }
    }
    fn flush(&self) {}
}

static LOGGER: USBLogger = USBLogger;

/// USB receive task that handles incoming data from the host.
///
/// This task waits for USB connection, then continuously reads incoming packets
/// and accumulates them into a single buffer until a line terminator (`\r`,
/// `\n`, or `\r\n`) is received. Completed lines are dispatched to the optional
/// command channel for application handling, while built-in control commands
/// (such as `/BS` and `/LM`) are processed internally. If `command_sender` is
/// `None`, application commands are ignored after internal processing.
///
/// The task automatically handles USB disconnection/reconnection cycles.
#[embassy_executor::task]
async fn usb_rx_task(
    mut receiver: Receiver<'static, Driver<'static, USB>>,
    command_sender: Option<Sender<'static, CriticalSectionRawMutex, [u8; USB_READ_BUFFER_SIZE], 4>>,
) {
    let mut buf = [0u8; USB_READ_BUFFER_SIZE];
    let mut buf_position: usize = 0;
    loop {
        receiver.wait_connection().await;
        let mut read_buf = [0u8; USB_READ_BUFFER_SIZE];
        loop {
            match receiver.read_packet(&mut read_buf).await {
                Ok(len) => {
                    if len + buf_position > USB_READ_BUFFER_SIZE {
                        buf_position = 0;
                    }
                    buf[buf_position..buf_position + len].copy_from_slice(&read_buf[..len]);
                    buf_position += len;

                    if !(buf.contains(&b'\n') || buf.contains(&b'\r')) {
                        continue; // Wait for more data
                    }

                    let mut processed = false;
                    if let Ok(command_str) = core::str::from_utf8(&buf[0..3]) {
                        match command_str {
                            "/BS" => {
                                reset_to_usb_boot(0, 0);
                            }
                            "/RS" => {
                                rp2040_hal::reset();
                            }
                            "/LT" => {
                                processed = true;
                                unsafe {
                                    log::set_max_level_racy(LevelFilter::Trace);
                                }
                                log::info!("Log level set to Trace");
                            }
                            "/LD" => {
                                processed = true;
                                unsafe {
                                    log::set_max_level_racy(LevelFilter::Debug);
                                }
                                log::info!("Log level set to Debug");
                            }
                            "/LI" => {
                                processed = true;
                                unsafe {
                                    log::set_max_level_racy(LevelFilter::Info);
                                }
                                log::info!("Log level set to Info");
                            }
                            "/LW" => {
                                processed = true;
                                unsafe {
                                    log::set_max_level_racy(LevelFilter::Warn);
                                }
                                log::warn!("Log level set to Warn");
                            }
                            "/LE" => {
                                processed = true;
                                unsafe {
                                    log::set_max_level_racy(LevelFilter::Error);
                                }
                                log::error!("Log level set to Error");
                            }
                            "/LO" => {
                                processed = true;
                                unsafe {
                                    log::set_max_level_racy(LevelFilter::Off);
                                }
                                // Cannot log here since logging is now off
                            }
                            "/LM" => {
                                processed = true;
                                if let Ok(param_string) = core::str::from_utf8(&buf[4..]) {
                                    let param_string =
                                        param_string.trim_matches(char::from(0)).trim();

                                    let mut parts = param_string.splitn(2, ',');
                                    match (parts.next(), parts.next()) {
                                        (Some(module_filter), Some(module_log_level)) => {
                                            let module_filter = module_filter.trim();
                                            let module_level_str = module_log_level.trim();

                                            if module_filter.is_empty() {
                                                log::error!("Invalid /LM parameters '{}'. Module name cannot be empty", param_string);
                                                buf_position = 0; // Reset buffer for next command
                                                buf = [0u8; USB_READ_BUFFER_SIZE];
                                                continue;
                                            }

                                            if module_level_str == "-" {
                                                log::info!(
                                                    "Module logging override cleared for '{}'",
                                                    module_filter
                                                );
                                                if let Some(settings) = get_log_settings() {
                                                    unsafe {
                                                        log::set_max_level_racy(
                                                            settings.other_level,
                                                        );
                                                    }
                                                }
                                                set_log_settings(None);
                                                buf_position = 0; // Reset buffer for next command
                                                buf = [0u8; USB_READ_BUFFER_SIZE];
                                                continue;
                                            }

                                            let Some(module_level) =
                                                parse_level_filter(module_level_str)
                                            else {
                                                log::error!("Invalid /LM module level '{}'. Use one of T,D,I,W,E,O", module_level_str);
                                                buf_position = 0; // Reset buffer for next command
                                                buf = [0u8; USB_READ_BUFFER_SIZE];
                                                continue;
                                            };
                                            let other_level = log::max_level();

                                            unsafe {
                                                log::set_max_level_racy(module_level);
                                            }

                                            let settings = LogModuleSettings::new(
                                                module_filter,
                                                module_level,
                                                other_level,
                                            );
                                            set_log_settings(Some(settings));

                                            log::info!("Module logging override: module='{}' module_level={:?}", module_filter, module_level);
                                        }
                                        _ => {
                                            log::error!(
                                                "Invalid /LM parameters '{}'. Expected format: /LM <module_filter>,<module_log_level[T|D|I|W|E]>",
                                                param_string
                                            );
                                        }
                                    }
                                }
                            }

                            _ => {}
                        }
                    }
                    if !processed && buf_position > 1 {
                        if let Some(sender) = &command_sender {
                            // Null-terminate the command string
                            if buf_position < USB_READ_BUFFER_SIZE {
                                buf[buf_position] = 0;
                            } else {
                                buf[USB_READ_BUFFER_SIZE - 1] = 0;
                            }
                            // Use try_send to avoid blocking if channel is full
                            let _ = sender.try_send(buf);
                        }
                    }
                    buf_position = 0; // Reset buffer for next command
                    buf = [0u8; USB_READ_BUFFER_SIZE];
                }
                Err(_) => break,
            }
        }
    }
}

/// USB transmit task that sends log messages over USB.
///
/// This task drains the internal log channel and transmits each message by
/// fragmenting it into 64-byte USB packets. Large messages are automatically
/// split across multiple packets for reliable transmission.
///
/// The task handles USB disconnection gracefully and will resume transmission
/// when the connection is restored.
#[embassy_executor::task]
async fn usb_tx_task(mut sender: UsbSender<'static, Driver<'static, USB>>) {
    loop {
        sender.wait_connection().await;
        loop {
            // Wait for a log message from the channel.
            let message = LOG_CHANNEL.receive().await;
            let mut problem = false;
            for i in 0..message.packet_count() {
                let packet = message.as_packet_bytes(i);
                // Send the log message over USB. If sending fails, break to wait for reconnection.
                if sender.write_packet(packet).await.is_err() {
                    problem = true;
                }
            }
            if problem {
                count_lost(1);
                break;
            }
        }
    }
}

/// USB device task that runs the USB device state machine.
///
/// This task handles the low-level USB device protocol and must be spawned
/// for USB communication to function. It manages device enumeration,
/// configuration, and the USB control endpoint.
#[embassy_executor::task]
async fn usb_device_task(mut usb: UsbDevice<'static, Driver<'static, USB>>) {
    usb.run().await;
}

/// Initialize USB CDC logging and command channel, spawning all necessary tasks.
///
/// This function sets up the USB CDC ACM interface for bidirectional communication
/// and spawns three tasks to handle the USB device, transmission, and reception.
/// It also initializes the global logger to forward log messages over USB.
///
/// # Arguments
///
/// * `spawner` - Embassy task spawner for creating the USB tasks
/// * `level` - Maximum log level to transmit (e.g., `LevelFilter::Info`)
/// * `usb_peripheral` - RP2040 USB peripheral instance
/// * `command_sender` - Optional channel sender for receiving line-buffered commands from the host (`None` disables forwarding)
///
/// # Panics
///
/// Panics if called more than once, as it sets the global logger.
///
/// # Examples
///
/// ```rust,no_run
/// use embassy_executor::Spawner;
/// use embassy_sync::channel::Channel;
/// use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
/// use log::LevelFilter;
/// # use rp_usb_console;
///
/// static COMMAND_CHANNEL: Channel<CriticalSectionRawMutex, [u8; rp_usb_console::USB_READ_BUFFER_SIZE], 4> = Channel::new();
///
/// # async fn example(spawner: Spawner, usb_peripheral: embassy_rp::peripherals::USB) {
/// rp_usb_console::start(
///     spawner,
///     LevelFilter::Info,
///     usb_peripheral,
///     Some(COMMAND_CHANNEL.sender()),
/// );
/// # }
/// ```
pub fn start(
    spawner: Spawner,
    level: LevelFilter,
    usb_peripheral: Peri<'static, USB>,
    command_sender: Option<Sender<'static, CriticalSectionRawMutex, [u8; USB_READ_BUFFER_SIZE], 4>>,
) {
    // Initialize the logger (use racy variants on targets without atomic ptr support, e.g. thumbv6m/RP2040)
    unsafe {
        log::set_logger_racy(&LOGGER).unwrap();
        log::set_max_level_racy(level);
    }

    // Simple wrapper to mark our single-threaded statics as Sync. RP2040 + embassy executor: we ensure single-core access.
    struct StaticCell<T>(UnsafeCell<T>);
    unsafe impl<T> Sync for StaticCell<T> {}

    static DEVICE_DESC: StaticCell<[u8; 256]> = StaticCell(UnsafeCell::new([0; 256]));
    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell(UnsafeCell::new([0; 256]));
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell(UnsafeCell::new([0; 256]));
    static CONTROL_BUF: StaticCell<[u8; 128]> = StaticCell(UnsafeCell::new([0; 128]));
    static STATE: StaticCell<State> = StaticCell(UnsafeCell::new(State::new()));

    let driver = Driver::new(usb_peripheral, Irqs);

    let mut config = embassy_usb::Config::new(0xc0de, 0xcafe);
    config.manufacturer = Some("Embassy");
    config.product = Some("Modular USB-Serial");
    config.serial_number = Some("12345678");
    config.max_power = 100;

    let mut builder = Builder::new(
        driver,
        config,
        unsafe { &mut *DEVICE_DESC.0.get() },
        unsafe { &mut *CONFIG_DESC.0.get() },
        unsafe { &mut *BOS_DESC.0.get() },
        unsafe { &mut *CONTROL_BUF.0.get() },
    );

    let class = CdcAcmClass::new(&mut builder, unsafe { &mut *STATE.0.get() }, 64);
    let (sender, receiver) = class.split();
    let usb = builder.build();

    // Spawn all the necessary tasks.
    spawner.spawn(usb_device_task(usb)).unwrap();
    spawner.spawn(usb_tx_task(sender)).unwrap();
    spawner
        .spawn(usb_rx_task(receiver, command_sender))
        .unwrap();
}

//! `frc::DataLogManager`: the robot's on-disk `.wpilog`, named like WPILib's.
//!
//! The log starts as `FRC_TBD_<16 random hex>.wpilog` (older `FRC_TBD_` files in the directory are
//! deleted: they only exist when the robot never saw a Driver Station). Once the Driver Station has
//! been attached for 50 refreshes and the clock is valid it is renamed `FRC_<UTC
//! yyyymmdd_hhmmss>.wpilog`; once the FMS has been attached for 250 refreshes with a match type,
//! `FRC_<time>_<event>_<P|Q|E><match>.wpilog`. Every 250 refreshes the wall clock goes to
//! "systemTime". [`log`] messages go to "messages" and stdout, and NetworkTables is mirrored into
//! the log under "NT:" until [`log_network_tables`]`(false)`.
//!
//! WPILib runs this on a thread woken by each Driver Station update; here the same steps run
//! synchronously at every `DriverStation::refresh_data` (so in a stepped simulation every loop
//! counts, where WPILib's thread could miss some). The free-space cleanup of old logs, pausing
//! after 10 s without the Driver Station and the console-output log are not ported.

use std::cell::RefCell;
use std::sync::Arc;

use wpilog::{DataLog, IntegerLogEntry, StringLogEntry};

use crate::driver_station::{self, MatchType};
use crate::nt::{self, NetworkTableInstance};
use crate::{filesystem, robot_base, robot_controller};

struct Manager {
    log_dir: String,
    log: DataLog,
    message_log: StringLogEntry,
    nt_logger_enabled: bool,
    nt_entry_logger: nt::DataLoggerHandle,
    nt_conn_logger: nt::ConnectionDataLoggerHandle,
    sys_time_entry: IntegerLogEntry,
    ds_attach_count: i32,
    fms_attach_count: i32,
    ds_renamed: bool,
    fms_renamed: bool,
    sys_time_count: i32,
    listener: u32,
}

impl Manager {
    fn start_nt_log(&mut self) {
        if !self.nt_logger_enabled {
            self.nt_logger_enabled = true;
            let inst = NetworkTableInstance::get_default();
            self.nt_entry_logger = inst.start_entry_data_log(&self.log, "", "NT:");
            self.nt_conn_logger = inst.start_connection_data_log(&self.log, "NTConnection");
        }
    }

    fn stop_nt_log(&mut self) {
        if self.nt_logger_enabled {
            self.nt_logger_enabled = false;
            NetworkTableInstance::stop_entry_data_log(self.nt_entry_logger);
            NetworkTableInstance::stop_connection_data_log(self.nt_conn_logger);
        }
    }

    /// One pass of `Thread::Main`'s loop, for a Driver Station update.
    fn on_new_data(&mut self) {
        if !self.ds_renamed {
            // track DS attach
            if driver_station::is_ds_attached() {
                self.ds_attach_count += 1;
            } else {
                self.ds_attach_count = 0;
            }
            if self.ds_attach_count > 50 {
                // 1 second
                if robot_controller::is_system_time_valid() {
                    self.log
                        .set_filename(&format!("FRC_{}.wpilog", utc_timestamp_string()));
                    self.ds_renamed = true;
                } else {
                    self.ds_attach_count = 0; // wait a bit and try again
                }
            }
        }
        if !self.fms_renamed {
            // track FMS attach
            if driver_station::is_fms_attached() {
                self.fms_attach_count += 1;
            } else {
                self.fms_attach_count = 0;
            }
            if self.fms_attach_count > 250 {
                // 5 seconds; match info comes through TCP, so check we've received it
                let match_type = driver_station::get_match_type();
                if match_type != MatchType::None {
                    let c = match match_type {
                        MatchType::Practice => 'P',
                        MatchType::Qualification => 'Q',
                        MatchType::Elimination => 'E',
                        MatchType::None => '_',
                    };
                    self.log.set_filename(&format!(
                        "FRC_{}_{}_{}{}.wpilog",
                        utc_timestamp_string(),
                        driver_station::get_event_name(),
                        c,
                        driver_station::get_match_number()
                    ));
                    self.fms_renamed = true;
                    self.ds_renamed = true; // don't override FMS rename
                }
            }
        }
        // Write system time every ~5 seconds
        self.sys_time_count += 1;
        if self.sys_time_count >= 250 {
            self.sys_time_count = 0;
            if robot_controller::is_system_time_valid() {
                self.sys_time_entry.append(system_time_us(), nt::now());
            }
        }
    }
}

thread_local! {
    static MANAGER: RefCell<Option<Manager>> = const { RefCell::new(None) };
}

/// The wall clock (µs since the Unix epoch), `wpi::GetSystemTime()`.
fn system_time_us() -> i64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_micros() as i64)
        .unwrap_or(0)
}

/// UTC "yyyymmdd_hhmmss" (`fmt::format("{:%Y%m%d_%H%M%S}", *std::gmtime(&now))`).
fn utc_timestamp_string() -> String {
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
    let days = secs.div_euclid(86_400);
    let rem = secs.rem_euclid(86_400);
    // Civil date from days since 1970-01-01 (Howard Hinnant's algorithm).
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    format!(
        "{:04}{:02}{:02}_{:02}{:02}{:02}",
        y,
        m,
        d,
        rem / 3600,
        (rem % 3600) / 60,
        rem % 60
    )
}

/// `MakeLogDir`: `dir`, or by default the USB stick's /u/logs (or /home/lvuser/logs) on a robot
/// and `<operating dir>/logs` in simulation.
fn make_log_dir(dir: &str) -> String {
    if !dir.is_empty() {
        return dir.to_string();
    }
    if robot_base::is_real() {
        if std::path::Path::new("/u").is_dir() {
            let _ = std::fs::create_dir("/u/logs");
            return "/u/logs".to_string();
        }
        crate::errors::report_warning(
            "DataLogManager: Logging to RoboRIO 1 internal storage is not recommended! Plug in a \
             FAT32 formatted flash drive!",
        );
        let _ = std::fs::create_dir("/home/lvuser/logs");
        return "/home/lvuser/logs".to_string();
    }
    let log_dir = format!("{}/logs", filesystem::get_operating_directory());
    let _ = std::fs::create_dir(&log_dir);
    log_dir
}

/// `MakeLogFilename`: `FRC_TBD_` and 16 random hex digits.
fn make_log_filename(filename_override: &str) -> String {
    if !filename_override.is_empty() {
        return filename_override.to_string();
    }
    // Seeded from the wall clock and the thread (std has no RNG; the name only needs to be
    // unlikely to collide).
    use std::hash::{BuildHasher, Hasher};
    let mut h = std::collections::hash_map::RandomState::new().build_hasher();
    h.write_i64(system_time_us());
    let mut x = h.finish();
    let v = b"0123456789abcdef";
    let mut name = String::from("FRC_TBD_");
    for _ in 0..16 {
        name.push(v[(x & 15) as usize] as char);
        x >>= 4;
    }
    name.push_str(".wpilog");
    name
}

/// `DataLogManager::Start(dir, filename, period)`: starts the log (once per robot program; later
/// calls do nothing). `dir` "" picks the default directory, `filename` "" the automatic name,
/// `period` is how often (s) it is written out (WPILib's default 0.25).
pub fn start(dir: &str, filename: &str, period: f64) {
    if MANAGER.with(|m| m.borrow().is_some()) {
        return;
    }
    let log_dir = make_log_dir(dir);
    // Delete all previously existing FRC_TBD_*.wpilog files. These only exist when the robot
    // never connects to the DS, so they are very unlikely to have useful data.
    if let Ok(entries) = std::fs::read_dir(&log_dir) {
        for e in entries.flatten() {
            let name = e.file_name().to_string_lossy().into_owned();
            if name.starts_with("FRC_TBD_") && name.ends_with(".wpilog") {
                if let Err(err) = std::fs::remove_file(e.path()) {
                    eprintln!(
                        "DataLogManager: could not delete {}: {err}",
                        e.path().display()
                    );
                }
            }
        }
    }
    let log = match DataLog::new_file(&log_dir, &make_log_filename(filename), period, "") {
        Ok(l) => l,
        Err(e) => {
            eprintln!("DataLogManager: could not create a log in {log_dir}: {e}");
            DataLog::new_memory("")
        }
    };
    log.set_time_source(Arc::new(nt::now));
    let message_log = StringLogEntry::new(&log, "messages");
    let mut m = Manager {
        log_dir,
        log: log.clone(),
        message_log,
        nt_logger_enabled: false,
        nt_entry_logger: 0,
        nt_conn_logger: 0,
        sys_time_entry: IntegerLogEntry::default(),
        ds_attach_count: 0,
        fms_attach_count: 0,
        ds_renamed: !filename.is_empty(),
        fms_renamed: !filename.is_empty(),
        sys_time_count: 0,
        listener: 0,
    };
    m.start_nt_log();
    m.sys_time_entry = IntegerLogEntry::with_metadata(
        &log,
        "systemTime",
        "{\"source\":\"DataLogManager\",\"format\":\"time_t_us\"}",
        0,
    );
    m.listener = driver_station::add_refreshed_data_listener(Box::new(|| {
        MANAGER.with(|m| {
            if let Ok(mut m) = m.try_borrow_mut() {
                if let Some(m) = m.as_mut() {
                    m.on_new_data();
                }
            }
        })
    }));
    MANAGER.with(|x| *x.borrow_mut() = Some(m));
}

/// `DataLogManager::Stop()`: writes and closes the log.
pub fn stop() {
    let m = MANAGER.with(|m| m.borrow_mut().take());
    if let Some(mut m) = m {
        driver_station::remove_refreshed_data_listener(m.listener);
        m.stop_nt_log();
        m.log.stop();
    }
}

/// `DataLogManager::Log(message)`: appends to "messages" and prints it.
pub fn log(message: &str) {
    let started = MANAGER.with(|m| {
        if let Some(m) = m.borrow().as_ref() {
            m.message_log.append(message, 0);
            true
        } else {
            false
        }
    });
    let _ = started;
    println!("{message}");
}

/// `DataLogManager::GetLog()`: the log, if started.
pub fn get_log() -> Option<DataLog> {
    MANAGER.with(|m| m.borrow().as_ref().map(|m| m.log.clone()))
}

/// `DataLogManager::GetLogDir()`.
pub fn get_log_dir() -> Option<String> {
    MANAGER.with(|m| m.borrow().as_ref().map(|m| m.log_dir.clone()))
}

/// `DataLogManager::LogNetworkTables(enabled)`: mirror NetworkTables into the log (on by default).
pub fn log_network_tables(enabled: bool) {
    MANAGER.with(|m| {
        if let Some(m) = m.borrow_mut().as_mut() {
            if enabled {
                m.start_nt_log();
            } else {
                m.stop_nt_log();
            }
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tbd_names_are_sixteen_hex_digits() {
        let n = make_log_filename("");
        assert!(n.starts_with("FRC_TBD_") && n.ends_with(".wpilog"));
        assert_eq!(n.len(), "FRC_TBD_".len() + 16 + ".wpilog".len());
    }

    #[test]
    fn utc_timestamps_have_the_wpilib_shape() {
        let s = utc_timestamp_string();
        assert_eq!(s.len(), 15);
        assert_eq!(&s[8..9], "_");
        assert!(s.starts_with("20"));
    }
}

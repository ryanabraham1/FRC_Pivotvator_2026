//! The part of photonlib (`photon::PhotonCamera`, v2026.3.4) the robot uses: reading a
//! PhotonVision coprocessor's pipeline results from NetworkTables.
//!
//! This decodes PhotonVision's NetworkTables packet in Rust instead of linking photonlib's C++.
//! photonlib needs wpilibc, ntcore, wpimath and OpenCV of exactly the versions it was built for,
//! and would run a second WPILib (its own ntcore instance and HAL calls) beside the Rust one; the
//! packet, by contrast, is a fixed, versioned format (checked against its schema hash, as
//! photonlib does), so decoding it is a few hundred lines with no native dependency.
//!
//! What it keeps from photonlib:
//! - the topic `/photonvision/<camera>/rawBytes`, subscribed with photonlib's type string and
//!   options (periodic 0.01 s, send all, keep 20), read with `ReadQueue` each loop;
//! - the result timestamp: NT receive time minus latency, as photonlib's C++ computes it (see
//!   [`PhotonPipelineResult::get_timestamp`]);
//! - `IsConnected` from the `heartbeat` topic, and the "PhotonAlerts" disconnect and time-sync
//!   alerts and warnings;
//! - the version check every 5 s (message UUID against the schema hash);
//! - on the roboRIO, photonlib's time-sync server (UDP port 5810), which the coprocessors ping to
//!   learn the robot's clock.

use frc::errors::err;
use frc::nt::{IntegerSubscriber, NetworkTableInstance, PubSubOptions, RawSubscriber};
use frc::{timer, Alert, AlertType};
use wpimath::{Quaternion, Rotation3d, Transform3d, Translation3d};

/// `PhotonPipelineResult`'s schema hash: the "message_uuid" a matching PhotonVision publishes.
pub const PIPELINE_RESULT_UUID: &str = "4b2ff16a964b5e2bf04be0c1454d91c4";
/// photonlib's type string for the raw result topic.
pub const PIPELINE_RESULT_TYPE: &str =
    "photonstruct:PhotonPipelineResult:4b2ff16a964b5e2bf04be0c1454d91c4";

const TABLE_NAME: &str = "photonvision";
const PHOTON_ALERT_GROUP: &str = "PhotonAlerts";
const VERSION_CHECK_INTERVAL: f64 = 5.0;
const HEARTBEAT_DEBOUNCE_SEC: f64 = 0.5;
const WARN_DEBOUNCE_SEC: f64 = 5.0;

// ---- The packet ----------------------------------------------------------------------------

/// `PhotonPipelineMetadata` (coprocessor clock, µs).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PhotonPipelineMetadata {
    pub sequence_id: i64,
    pub capture_timestamp_micros: i64,
    pub publish_timestamp_micros: i64,
    pub time_since_last_pong: i64,
}

/// `TargetCorner` (pixels).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TargetCorner {
    pub x: f64,
    pub y: f64,
}

/// `PhotonTrackedTarget`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PhotonTrackedTarget {
    pub yaw: f64,
    pub pitch: f64,
    pub area: f64,
    pub skew: f64,
    pub fiducial_id: i32,
    pub obj_detect_id: i32,
    pub obj_detect_conf: f32,
    pub best_camera_to_target: Transform3d,
    pub alt_camera_to_target: Transform3d,
    pub pose_ambiguity: f64,
    pub min_area_rect_corners: Vec<TargetCorner>,
    pub detected_corners: Vec<TargetCorner>,
}

impl PhotonTrackedTarget {
    /// `GetFiducialId`.
    pub fn get_fiducial_id(&self) -> i32 {
        self.fiducial_id
    }
    /// `GetBestCameraToTarget`.
    pub fn get_best_camera_to_target(&self) -> Transform3d {
        self.best_camera_to_target
    }
    /// `GetPoseAmbiguity`.
    pub fn get_pose_ambiguity(&self) -> f64 {
        self.pose_ambiguity
    }
}

/// `PnpResult`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PnpResult {
    pub best: Transform3d,
    pub alt: Transform3d,
    pub best_reproj_err: f64,
    pub alt_reproj_err: f64,
    pub ambiguity: f64,
}

/// `MultiTargetPNPResult`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MultiTargetPnpResult {
    pub estimated_pose: PnpResult,
    pub fiducial_ids_used: Vec<i16>,
}

/// `PhotonPipelineResult`, with photonlib's receive timestamp.
#[derive(Clone, Debug, PartialEq)]
pub struct PhotonPipelineResult {
    pub metadata: PhotonPipelineMetadata,
    pub targets: Vec<PhotonTrackedTarget>,
    pub multitag_result: Option<MultiTargetPnpResult>,
    /// (s, FPGA timebase; -1 until set, as photonlib)
    pub nt_receive_timestamp: f64,
}

impl PhotonPipelineResult {
    /// `GetTargets`.
    pub fn get_targets(&self) -> &[PhotonTrackedTarget] {
        &self.targets
    }
    /// `MultiTagResult`.
    pub fn multi_tag_result(&self) -> Option<&MultiTargetPnpResult> {
        self.multitag_result.as_ref()
    }
    /// `GetLatency` (ms): publish minus capture, both on the coprocessor's clock.
    pub fn get_latency_ms(&self) -> f64 {
        // units::microsecond_t{double(publish - capture)} converted to milliseconds.
        (self.metadata.publish_timestamp_micros - self.metadata.capture_timestamp_micros) as f64
            / 1000.0
    }
    /// `GetTimestamp` (s): `ntReceiveTimestamp - GetLatency()`.
    pub fn get_timestamp(&self) -> f64 {
        self.nt_receive_timestamp - self.get_latency_ms() / 1000.0
    }
    /// `SetReceiveTimestamp`.
    pub fn set_receive_timestamp(&mut self, seconds: f64) {
        self.nt_receive_timestamp = seconds;
    }
}

/// `photon::Packet`: little-endian fields read in order. Reading past the end fails the decode
/// (photonlib reads past the end of the buffer).
struct Packet<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Packet<'a> {
    fn bytes<const N: usize>(&mut self) -> Option<[u8; N]> {
        let end = self.pos.checked_add(N)?;
        let out: [u8; N] = self.data.get(self.pos..end)?.try_into().ok()?;
        self.pos = end;
        Some(out)
    }
    fn u8(&mut self) -> Option<u8> {
        Some(self.bytes::<1>()?[0])
    }
    fn i16(&mut self) -> Option<i16> {
        Some(i16::from_le_bytes(self.bytes()?))
    }
    fn i32(&mut self) -> Option<i32> {
        Some(i32::from_le_bytes(self.bytes()?))
    }
    fn i64(&mut self) -> Option<i64> {
        Some(i64::from_le_bytes(self.bytes()?))
    }
    fn f32(&mut self) -> Option<f32> {
        Some(f32::from_le_bytes(self.bytes()?))
    }
    fn f64(&mut self) -> Option<f64> {
        Some(f64::from_le_bytes(self.bytes()?))
    }
    /// `std::vector<T>`: a u8 count, then the items.
    fn vec<T>(&mut self, mut item: impl FnMut(&mut Self) -> Option<T>) -> Option<Vec<T>> {
        let n = self.u8()?;
        (0..n).map(|_| item(self)).collect()
    }
    /// `std::optional<T>`: a u8 1 when present, then the value.
    fn optional<T>(&mut self, item: impl FnOnce(&mut Self) -> Option<T>) -> Option<Option<T>> {
        if self.u8()? == 1 {
            Some(Some(item(self)?))
        } else {
            Some(None)
        }
    }
    /// WPILib's `Transform3d` struct: Translation3d (x, y, z), Rotation3d (quaternion w, x, y, z;
    /// normalized by the Rotation3d constructor).
    fn transform3d(&mut self) -> Option<Transform3d> {
        let translation = Translation3d::new(self.f64()?, self.f64()?, self.f64()?);
        let q = Quaternion::new(self.f64()?, self.f64()?, self.f64()?, self.f64()?);
        Some(Transform3d::new(
            translation,
            Rotation3d::from_quaternion(q),
        ))
    }
    fn target_corner(&mut self) -> Option<TargetCorner> {
        Some(TargetCorner {
            x: self.f64()?,
            y: self.f64()?,
        })
    }
    fn tracked_target(&mut self) -> Option<PhotonTrackedTarget> {
        Some(PhotonTrackedTarget {
            yaw: self.f64()?,
            pitch: self.f64()?,
            area: self.f64()?,
            skew: self.f64()?,
            fiducial_id: self.i32()?,
            obj_detect_id: self.i32()?,
            obj_detect_conf: self.f32()?,
            best_camera_to_target: self.transform3d()?,
            alt_camera_to_target: self.transform3d()?,
            pose_ambiguity: self.f64()?,
            min_area_rect_corners: self.vec(Self::target_corner)?,
            detected_corners: self.vec(Self::target_corner)?,
        })
    }
    fn pnp_result(&mut self) -> Option<PnpResult> {
        Some(PnpResult {
            best: self.transform3d()?,
            alt: self.transform3d()?,
            best_reproj_err: self.f64()?,
            alt_reproj_err: self.f64()?,
            ambiguity: self.f64()?,
        })
    }
    fn multi_target_result(&mut self) -> Option<MultiTargetPnpResult> {
        Some(MultiTargetPnpResult {
            estimated_pose: self.pnp_result()?,
            fiducial_ids_used: self.vec(Self::i16)?,
        })
    }
}

/// `Packet::Unpack<PhotonPipelineResult>()`. `None` if the packet is too short.
pub fn decode_pipeline_result(data: &[u8]) -> Option<PhotonPipelineResult> {
    let mut p = Packet { data, pos: 0 };
    let metadata = PhotonPipelineMetadata {
        sequence_id: p.i64()?,
        capture_timestamp_micros: p.i64()?,
        publish_timestamp_micros: p.i64()?,
        time_since_last_pong: p.i64()?,
    };
    let targets = p.vec(Packet::tracked_target)?;
    let multitag_result = p.optional(Packet::multi_target_result)?;
    Some(PhotonPipelineResult {
        metadata,
        targets,
        multitag_result,
        nt_receive_timestamp: -1.0,
    })
}

// ---- The camera ----------------------------------------------------------------------------

/// `photon::PhotonCamera`: one PhotonVision camera on NetworkTables.
pub struct PhotonCamera {
    path: String,
    raw_bytes: RawSubscriber,
    heartbeat: IntegerSubscriber,
    version: frc::nt::StringSubscriber,
    disconnect_alert: Alert,
    timesync_alert: Alert,
    prev_heartbeat_value: i64,
    prev_heartbeat_change_time: f64,
    prev_time_sync_warn_time: f64,
    last_version_check_time: f64,
    /// The coprocessor's message format is not this one: its results are not decoded.
    incompatible: bool,
}

impl PhotonCamera {
    /// `PhotonCamera(cameraName)` on the default NetworkTables instance.
    pub fn new(camera_name: &str) -> Self {
        let nt = NetworkTableInstance::get_default();
        let path = format!("/{TABLE_NAME}/{camera_name}");
        let raw_bytes = nt.get_raw_topic(&format!("{path}/rawBytes")).subscribe_ex(
            PIPELINE_RESULT_TYPE,
            Vec::new(),
            PubSubOptions {
                periodic: 0.01,
                send_all: true,
                poll_storage: 20,
                ..Default::default()
            },
        );
        let heartbeat = nt
            .get_integer_topic(&format!("{path}/heartbeat"))
            .subscribe(-1);
        let version = nt
            .get_string_topic(&format!("/{TABLE_NAME}/version"))
            .subscribe(String::new());

        // photonlib starts one time-sync server per program for the coprocessors.
        time_sync::start();

        PhotonCamera {
            path,
            raw_bytes,
            heartbeat,
            version,
            disconnect_alert: Alert::with_group(
                PHOTON_ALERT_GROUP,
                &format!("PhotonCamera '{camera_name}' is disconnected."),
                AlertType::Warning,
            ),
            timesync_alert: Alert::with_group(PHOTON_ALERT_GROUP, "", AlertType::Warning),
            prev_heartbeat_value: -1,
            prev_heartbeat_change_time: 0.0,
            prev_time_sync_warn_time: 0.0,
            last_version_check_time: 0.0,
            incompatible: false,
        }
    }

    /// `GetAllUnreadResults`: every result received since the last call, oldest first. Call it
    /// once per loop (the queue keeps 20).
    pub fn get_all_unread_results(&mut self) -> Vec<PhotonPipelineResult> {
        self.verify_version();
        self.update_disconnect_alert();

        let changes = self.raw_bytes.read_queue();
        let mut ret = Vec::with_capacity(changes.len());
        for value in changes {
            if value.value.is_empty() || value.time == 0 || self.incompatible {
                continue;
            }
            let Some(mut result) = decode_pipeline_result(&value.value) else {
                continue;
            };
            self.check_time_sync_or_warn(&result);
            // photonlib (C++): SetReceiveTimestamp(microsecond_t(value.time) - GetLatency()).
            // GetTimestamp() subtracts the latency again; kept as photonlib does it.
            let receive_micros = value.time as f64 - result.get_latency_ms() * 1000.0;
            result.set_receive_timestamp(receive_micros / 1e6);
            ret.push(result);
        }
        ret
    }

    /// `IsConnected`: the coprocessor's heartbeat changed in the last 0.5 s.
    pub fn is_connected(&mut self) -> bool {
        let cur_heartbeat = self.heartbeat.get();
        let now = timer::get_fpga_timestamp();

        if cur_heartbeat < 0 {
            // we have never heard from the camera
            return false;
        }

        if cur_heartbeat != self.prev_heartbeat_value {
            // New heartbeat value from the coprocessor
            self.prev_heartbeat_change_time = now;
            self.prev_heartbeat_value = cur_heartbeat;
        }

        (now - self.prev_heartbeat_change_time) < HEARTBEAT_DEBOUNCE_SEC
    }

    fn update_disconnect_alert(&mut self) {
        let connected = self.is_connected();
        self.disconnect_alert.set(!connected);
    }

    fn check_time_sync_or_warn(&mut self, result: &PhotonPipelineResult) {
        if result.metadata.time_since_last_pong > 5 * 1_000_000 {
            let warning_text = format!(
                "PhotonVision coprocessor at path {} is not connected to the TimeSyncServer? It's \
                 been {:.2}s since the coprocessor last heard a pong.",
                self.path,
                result.metadata.time_since_last_pong as f64 / 1e6
            );
            self.timesync_alert.set_text(&warning_text);
            self.timesync_alert.set(true);

            if timer::get_fpga_timestamp() > self.prev_time_sync_warn_time + WARN_DEBOUNCE_SEC {
                self.prev_time_sync_warn_time = timer::get_fpga_timestamp();
                frc::report_warning(&format!(
                    "{warning_text}\n\nCheck /photonvision/.timesync/{{COPROCESSOR_HOSTNAME}} \
                     for more information."
                ));
            }
        } else {
            // Got a valid packet, reset the last time
            self.prev_time_sync_warn_time = 0.0;
            self.timesync_alert.set(false);
        }
    }

    /// `VerifyVersion`, every 5 s: the camera exists, sends data, and speaks this packet format.
    fn verify_version(&mut self) {
        let now = timer::get_fpga_timestamp();
        if (now - self.last_version_check_time) < VERSION_CHECK_INTERVAL {
            return;
        }
        self.last_version_check_time = now;

        // Heartbeat entry is assumed to always be present. If it's not present, we
        // assume that a camera with that name was never connected in the first place.
        if !self.heartbeat.exists() {
            let camera_names = tables_that_look_like_photon_cameras();
            if camera_names.is_empty() {
                frc::report_error(
                    err::ERROR,
                    "",
                    "Could not find **any** PhotonVision coprocessors on NetworkTables. Double \
                     check that PhotonVision is running, and that your camera is connected!",
                );
            } else {
                frc::report_error(
                    err::ERROR,
                    "",
                    &format!(
                        "PhotonVision coprocessor at path {} not found on NetworkTables. Double \
                         check that your camera names match!",
                        self.path
                    ),
                );
                let names: String = camera_names.iter().map(|c| format!(" ==> {c}\n")).collect();
                frc::report_error(
                    err::ERROR,
                    "",
                    &format!("Found the following PhotonVision cameras on NetworkTables:\n{names}"),
                );
            }
        } else if !self.is_connected() {
            // Check for connection status. Warn if disconnected.
            frc::report_warning(&format!(
                "PhotonVision coprocessor at path {} is not sending new data.",
                self.path
            ));
        }

        // Check mdef UUID
        let property = self.raw_bytes.get_topic().get_property("message_uuid");
        let remote_uuid = property.trim_matches('"');
        if property == "null" || remote_uuid.is_empty() {
            // not connected yet?
            frc::report_warning(&format!(
                "PhotonVision coprocessor at path {} has not reported a message interface UUID - \
                 is your coprocessor's camera started?",
                self.path
            ));
        } else if remote_uuid != PIPELINE_RESULT_UUID {
            // photonlib throws here (the robot program stops). This port reports it and stops
            // decoding this camera's results, so the robot keeps running without its vision.
            self.incompatible = true;
            frc::report_error(
                err::ERROR,
                "",
                &format!(
                    "Photonlib version 2026.3.4 (message {PIPELINE_RESULT_UUID}) does not match \
                     coprocessor version {} (message {remote_uuid}) at path {}. You MUST update \
                     PhotonVision, the robot code, or both; this camera's results are ignored.",
                    self.version.get(),
                    self.path
                ),
            );
        } else {
            self.incompatible = false;
        }
    }
}

/// The camera names under /photonvision that publish results.
fn tables_that_look_like_photon_cameras() -> Vec<String> {
    let prefix = format!("/{TABLE_NAME}/");
    let mut names: Vec<String> = NetworkTableInstance::get_default()
        .get_topic_names()
        .into_iter()
        .filter_map(|t| {
            let rest = t.strip_prefix(&prefix)?;
            let (camera, entry) = rest.split_once('/')?;
            (entry == "rawBytes").then(|| camera.to_string())
        })
        .collect();
    names.sort();
    names.dedup();
    names
}

/// photonlib's `TimeSyncSingleton`: WPILib's time-sync protocol server on UDP port 5810. Each
/// coprocessor pings it and gets the robot's clock (`nt::Now`, the FPGA time in µs) back.
#[cfg(feature = "roborio")]
mod time_sync {
    use std::net::UdpSocket;
    use std::sync::Once;

    const PORT: u16 = 5810;
    const PING_SIZE: usize = 10;

    static START: Once = Once::new();

    /// Starts the server once per program, on its own thread.
    pub fn start() {
        START.call_once(|| {
            let socket = match UdpSocket::bind(("0.0.0.0", PORT)) {
                Ok(s) => s,
                Err(e) => {
                    frc::report_warning(&format!(
                        "PhotonVision time sync server: cannot open UDP port {PORT}: {e}"
                    ));
                    return;
                }
            };
            let spawned = std::thread::Builder::new()
                .name("TimeSyncServer".into())
                .spawn(move || serve(socket));
            if let Err(e) = spawned {
                frc::report_warning(&format!(
                    "PhotonVision time sync server: cannot start its thread: {e}"
                ));
            }
        });
    }

    fn serve(socket: UdpSocket) {
        let mut buf = [0u8; 64];
        loop {
            let Ok((n, sender)) = socket.recv_from(&mut buf) else {
                continue;
            };
            if let Some(pong) = pong_for(&buf[..n], frc::nt::now() as u64) {
                let _ = socket.send_to(&pong, sender);
            }
        }
    }

    /// `TspPing` (u8 version 1, u8 message_id 1, u64 client_time) -> `TspPong` (the same with
    /// message_id 2, then u64 server_time).
    pub fn pong_for(ping: &[u8], server_time: u64) -> Option<[u8; 18]> {
        if ping.len() != PING_SIZE || ping[0] != 1 || ping[1] != 1 {
            return None;
        }
        let mut pong = [0u8; 18];
        pong[0] = 1;
        pong[1] = 2;
        pong[2..10].copy_from_slice(&ping[2..10]);
        pong[10..18].copy_from_slice(&server_time.to_le_bytes());
        Some(pong)
    }
}

/// In simulation there are no coprocessors to sync (the simulated cameras use VisionIOSim).
#[cfg(not(feature = "roborio"))]
mod time_sync {
    pub fn start() {}
}

#[cfg(test)]
mod tests {
    use super::*;

    fn put_transform(out: &mut Vec<u8>, t: [f64; 7]) {
        for v in t {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }

    /// A packet as PhotonVision packs it: one target with two corners, and a multitag result.
    fn sample_packet() -> Vec<u8> {
        let mut p = Vec::new();
        for v in [7i64, 1_000_000, 1_030_000, 200] {
            p.extend_from_slice(&v.to_le_bytes());
        }
        p.push(1); // one target
        for v in [1.5f64, -2.0, 0.3, 0.0] {
            p.extend_from_slice(&v.to_le_bytes());
        }
        p.extend_from_slice(&17i32.to_le_bytes());
        p.extend_from_slice(&(-1i32).to_le_bytes());
        p.extend_from_slice(&(-1.0f32).to_le_bytes());
        put_transform(&mut p, [2.0, 0.5, -0.1, 1.0, 0.0, 0.0, 0.0]);
        put_transform(&mut p, [2.1, 0.4, -0.1, 0.0, 0.0, 0.0, 1.0]);
        p.extend_from_slice(&0.12f64.to_le_bytes());
        p.push(2); // min-area-rect corners
        for v in [1.0f64, 2.0, 3.0, 4.0] {
            p.extend_from_slice(&v.to_le_bytes());
        }
        p.push(0); // detected corners
        p.push(1); // multitag present
        put_transform(&mut p, [5.0, 4.0, 0.3, 1.0, 0.0, 0.0, 0.0]);
        put_transform(&mut p, [5.0, 4.0, 0.3, 1.0, 0.0, 0.0, 0.0]);
        for v in [0.4f64, 0.6, 0.05] {
            p.extend_from_slice(&v.to_le_bytes());
        }
        p.push(2);
        p.extend_from_slice(&17i16.to_le_bytes());
        p.extend_from_slice(&18i16.to_le_bytes());
        p
    }

    #[test]
    fn decodes_a_photonvision_packet() {
        let r = decode_pipeline_result(&sample_packet()).expect("decodes");
        assert_eq!(r.metadata.sequence_id, 7);
        assert_eq!(r.metadata.time_since_last_pong, 200);
        assert_eq!(r.targets.len(), 1);
        let t = &r.targets[0];
        assert_eq!(t.fiducial_id, 17);
        assert_eq!(t.yaw, 1.5);
        assert_eq!(t.pose_ambiguity, 0.12);
        assert_eq!(
            t.best_camera_to_target.translation,
            Translation3d::new(2.0, 0.5, -0.1)
        );
        assert_eq!(
            t.min_area_rect_corners,
            vec![
                TargetCorner { x: 1.0, y: 2.0 },
                TargetCorner { x: 3.0, y: 4.0 }
            ]
        );
        assert!(t.detected_corners.is_empty());
        let m = r.multitag_result.as_ref().expect("multitag");
        assert_eq!(m.fiducial_ids_used, vec![17, 18]);
        assert_eq!(m.estimated_pose.ambiguity, 0.05);
        assert_eq!(
            m.estimated_pose.best.translation,
            Translation3d::new(5.0, 4.0, 0.3)
        );
        assert_eq!(r.get_latency_ms(), 30.0);
    }

    #[test]
    fn a_truncated_packet_is_not_decoded() {
        let p = sample_packet();
        for len in [0, 10, 33, p.len() - 1] {
            assert!(decode_pipeline_result(&p[..len]).is_none(), "length {len}");
        }
    }

    #[test]
    fn no_multitag_when_the_flag_is_zero() {
        let mut p = Vec::new();
        for v in [1i64, 0, 0, 0] {
            p.extend_from_slice(&v.to_le_bytes());
        }
        p.push(0); // no targets
        p.push(0); // no multitag
        let r = decode_pipeline_result(&p).expect("decodes");
        assert!(r.targets.is_empty() && r.multitag_result.is_none());
    }

    #[test]
    fn the_timestamp_subtracts_the_latency_from_the_receive_time() {
        let mut r = decode_pipeline_result(&sample_packet()).unwrap();
        r.set_receive_timestamp(10.0);
        // 30 ms latency.
        assert!((r.get_timestamp() - 9.97).abs() < 1e-12);
    }

    #[cfg(feature = "roborio")]
    #[test]
    fn time_sync_answers_a_ping_with_the_robot_clock() {
        let mut ping = vec![1u8, 1];
        ping.extend_from_slice(&123u64.to_le_bytes());
        let pong = time_sync::pong_for(&ping, 456).unwrap();
        assert_eq!(pong[1], 2);
        assert_eq!(u64::from_le_bytes(pong[2..10].try_into().unwrap()), 123);
        assert_eq!(u64::from_le_bytes(pong[10..18].try_into().unwrap()), 456);
        assert!(time_sync::pong_for(&ping[..9], 1).is_none());
    }
}

// @generated from the CTRE Phoenix 6 v26.3.0 C++ headers (ctre/phoenix/StatusCodes.h). Do not edit by hand.
#![allow(clippy::doc_lazy_continuation)]

use super::StatusCode;

impl StatusCode {
    /// No Error
    pub const OK: StatusCode = StatusCode(0);
    /// Diagnostic Server is busy with another command.
    pub const TASK_IS_BUSY: StatusCode = StatusCode(-100);
    /// InvalidDeviceSpec
    pub const INVALID_DEVICE_SPEC: StatusCode = StatusCode(-101);
    /// Device is not present. Verify the device is connected and powered, and
    /// that the CAN bus is terminated.
    pub const ECU_IS_NOT_PRESENT: StatusCode = StatusCode(-102);
    /// Could not put the device into bootloader mode.
    pub const COULD_NOT_ENTER_BL: StatusCode = StatusCode(-103);
    /// Could not confirm the device has entered the bootloader.
    pub const COULD_NOT_CONFIRM_BL: StatusCode = StatusCode(-104);
    /// Could not erase flash.
    pub const COULD_NOT_ERASE: StatusCode = StatusCode(-105);
    /// Could not field upgrade the device.
    pub const COULD_NOT_SEND_FLASH: StatusCode = StatusCode(-106);
    /// Bootloader could not verify integrity of the flashed application.
    pub const COULD_NOT_VALIDATE: StatusCode = StatusCode(-107);
    /// Could not run the device firmware application.
    pub const COULD_NOT_RUN_APP: StatusCode = StatusCode(-108);
    /// Unable to set ID to this device. Confirm that this action is valid for
    /// this device and the ID is valid (0-62).
    pub const COULD_NOT_REQ_SET_ID: StatusCode = StatusCode(-109);
    /// Could not verify that the changed ID took effect.
    pub const COULD_NOT_CONFIRM_ID: StatusCode = StatusCode(-110);
    /// Device field upgrade was successful.
    pub const FLASH_WAS_GOOD: StatusCode = StatusCode(-111);
    /// Device firmware application is too old.
    pub const APP_TOO_OLD: StatusCode = StatusCode(-112);
    /// Unable to set name to this device.
    pub const COULD_NOT_REQ_SET_DESC: StatusCode = StatusCode(-113);
    /// CompileSzIsWrong
    pub const COMPILE_SZ_IS_WRONG: StatusCode = StatusCode(-114);
    /// Cannot set the ID of a gadgeteer device.
    pub const GADGETEER_DEVICE_NO_SET_ID: StatusCode = StatusCode(-115);
    /// This diagnostic action is not supported.
    pub const INVALID_TASK: StatusCode = StatusCode(-116);
    /// Not Implemented, check latest installer.
    pub const NOT_IMPLEMENTED: StatusCode = StatusCode(-117);
    /// NoDevicesOnBus
    pub const NO_DEVICES_ON_BUS: StatusCode = StatusCode(-118);
    /// MoreThanOneFile
    pub const MORE_THAN_ONE_FILE: StatusCode = StatusCode(-119);
    /// Specified device was not found. Verify the device is connected and
    /// powered, and that the CAN bus is terminated.
    pub const NODE_IS_INVALID: StatusCode = StatusCode(-120);
    /// InvalidDeviceDescriptor
    pub const INVALID_DEVICE_DESCRIPTOR: StatusCode = StatusCode(-121);
    /// CouldNotSendCanFrame
    pub const COULD_NOT_SEND_CAN_FRAME: StatusCode = StatusCode(-123);
    /// NormalModeMsgNotPresent
    pub const NORMAL_MODE_MSG_NOT_PRESENT: StatusCode = StatusCode(-124);
    /// This feature is not supported.
    pub const FEATURE_NOT_SUPPORTED: StatusCode = StatusCode(-125);
    /// The diagnostic server is not field upgrading any devices.
    pub const NOT_UPDATING: StatusCode = StatusCode(-126);
    /// CorruptedPOST
    pub const CORRUPTED_POST: StatusCode = StatusCode(-127);
    /// This device did not report any available configs. Verify firmware and
    /// diagnostics are up-to-date.
    pub const NO_CONFIGS: StatusCode = StatusCode(-128);
    /// ConfigFailed
    pub const CONFIG_FAILED: StatusCode = StatusCode(-129);
    /// Unable to factory default this device.
    pub const COULD_NOT_REQ_FACTORY_DEFAULT: StatusCode = StatusCode(-130);
    /// CustomNameNotSupported
    pub const CUSTOM_NAME_NOT_SUPPORTED: StatusCode = StatusCode(-131);
    /// The configs read from the device do not match the configs that were
    /// written.
    pub const CONFIG_READ_WRITE_MISMATCH: StatusCode = StatusCode(-132);
    /// Could not apply the device configs.
    pub const COULD_NOT_REQ_SET_CONFIGS: StatusCode = StatusCode(-133);
    /// InsufficientSz
    pub const INSUFFICIENT_SZ: StatusCode = StatusCode(-134);
    /// This feature is not supported for this device model.
    pub const INVALID_MODEL: StatusCode = StatusCode(-135);
    /// CouldNotReqDevInfo
    pub const COULD_NOT_REQ_DEV_INFO: StatusCode = StatusCode(-140);
    /// This device does not support new controls.
    pub const NO_CONTROLS: StatusCode = StatusCode(-141);
    /// DeviceIsNull
    pub const DEVICE_IS_NULL: StatusCode = StatusCode(-142);
    /// DeviceDidNotRespondToDiagReq
    pub const DEVICE_DID_NOT_RESPOND_TO_DIAG_REQ: StatusCode = StatusCode(-143);
    /// This feature requires Tuner X.
    pub const ONLY_SUPPORTED_IN_TUNER_X: StatusCode = StatusCode(-144);
    /// Command-line issue with caniv.
    pub const CANIV_CLI_ERROR: StatusCode = StatusCode(-145);
    /// InvalidCrfBadHeader
    pub const INVALID_CRF_BAD_HEADER: StatusCode = StatusCode(-200);
    /// InvalidCrfFileSzInvald
    pub const INVALID_CRF_FILE_SZ_INVALD: StatusCode = StatusCode(-201);
    /// Specified CRF is for the wrong product.
    pub const INVALID_CRF_WRONG_PRODUCT: StatusCode = StatusCode(-202);
    /// InvalidCrfNoSects
    pub const INVALID_CRF_NO_SECTS: StatusCode = StatusCode(-203);
    /// InvalidCrfBadSectHeader
    pub const INVALID_CRF_BAD_SECT_HEADER: StatusCode = StatusCode(-204);
    /// InvalidCrfBadSectSize
    pub const INVALID_CRF_BAD_SECT_SIZE: StatusCode = StatusCode(-205);
    /// Specified CRF file could not be found.
    pub const NO_CRF_FILE: StatusCode = StatusCode(-206);
    /// CouldNotFindDynamicId
    pub const COULD_NOT_FIND_DYNAMIC_ID: StatusCode = StatusCode(-300);
    /// DidNotGetDhcp
    pub const DID_NOT_GET_DHCP: StatusCode = StatusCode(-301);
    /// DidNotGetFullDhcp
    pub const DID_NOT_GET_FULL_DHCP: StatusCode = StatusCode(-302);
    /// InvalidLicenseResp
    pub const INVALID_LICENSE_RESP: StatusCode = StatusCode(-350);
    /// InvalidCanivCache
    pub const INVALID_CANIV_CACHE: StatusCode = StatusCode(-351);
    /// CannotOpenSerialPort
    pub const CANNOT_OPEN_SERIAL_PORT: StatusCode = StatusCode(-500);
    /// CannotWriteSerialPort
    pub const CANNOT_WRITE_SERIAL_PORT: StatusCode = StatusCode(-501);
    /// CannotReadSerialPort
    pub const CANNOT_READ_SERIAL_PORT: StatusCode = StatusCode(-502);
    /// CannotSerialToDevice
    pub const CANNOT_SERIAL_TO_DEVICE: StatusCode = StatusCode(-503);
    /// NoSerialControlFrameResp
    pub const NO_SERIAL_CONTROL_FRAME_RESP: StatusCode = StatusCode(-504);
    /// CannotOpenUdpPort
    pub const CANNOT_OPEN_UDP_PORT: StatusCode = StatusCode(-600);
    /// CannotWriteUdpPort
    pub const CANNOT_WRITE_UDP_PORT: StatusCode = StatusCode(-601);
    /// CannotReadUdpPort
    pub const CANNOT_READ_UDP_PORT: StatusCode = StatusCode(-602);
    /// CannotUdpToDevice
    pub const CANNOT_UDP_TO_DEVICE: StatusCode = StatusCode(-603);
    /// NoUdpControlFrameResp
    pub const NO_UDP_CONTROL_FRAME_RESP: StatusCode = StatusCode(-604);
    /// TimeoutIso15Response
    pub const TIMEOUT_ISO15_RESPONSE: StatusCode = StatusCode(-605);
    /// InvalidJson
    pub const INVALID_JSON: StatusCode = StatusCode(-700);
    /// The user application is shutting down.
    pub const APP_IS_TERMINATING: StatusCode = StatusCode(-800);
    /// CAN message is stale, data is valid but old. Check the CAN bus wiring,
    /// CAN bus utilization, and power to the device.
    pub const CAN_MESSAGE_STALE: StatusCode = StatusCode(1000);
    /// Buffer is full, cannot insert more data.
    pub const BUFFER_FULL: StatusCode = StatusCode(1006);
    /// PulseWidthSensorNotPresent
    pub const PULSE_WIDTH_SENSOR_NOT_PRESENT: StatusCode = StatusCode(1010);
    /// General Warning Occurred.
    pub const GENERAL_WARNING: StatusCode = StatusCode(1100);
    /// Firm Vers could not be retrieved. Use Phoenix Tuner X to check ID and
    /// firmware(CRF) version.
    pub const FIRM_VERSION_COULD_NOT_BE_RETRIEVED: StatusCode = StatusCode(1103);
    /// This feature will be supported in a future update.
    pub const FEATURES_NOT_AVAILABLE_YET: StatusCode = StatusCode(1104);
    /// The control mode is not valid for this function.
    pub const CONTROL_MODE_NOT_VALID: StatusCode = StatusCode(1105);
    /// This control mode is not supported yet.  A future release will
    /// supported this soon.
    pub const CONTROL_MODE_NOT_SUPPORTED_YET: StatusCode = StatusCode(1106);
    /// Motor Controller must have &gt;= 3.2 firmware for motion profile control
    /// mode.
    pub const MOT_PROF_FIRM_THRESHOLD: StatusCode = StatusCode(1109);
    /// Motor Controller must have &gt;= 3.4 firmware for advanced PID0/PID1
    /// features.
    pub const MOT_PROF_FIRM_THRESHOLD2: StatusCode = StatusCode(1110);
    /// SimDeviceNotFound
    pub const SIM_DEVICE_NOT_FOUND: StatusCode = StatusCode(1200);
    /// SimPhysicsTypeNotSupported
    pub const SIM_PHYSICS_TYPE_NOT_SUPPORTED: StatusCode = StatusCode(1201);
    /// SimDeviceAlreadyExists
    pub const SIM_DEVICE_ALREADY_EXISTS: StatusCode = StatusCode(1202);
    /// Could not transmit CAN Frame.
    pub const TX_FAILED: StatusCode = StatusCode(-1001);
    /// An invalid argument was passed into the function/VI, such as a null
    /// pointer.
    pub const INVALID_PARAM_VALUE: StatusCode = StatusCode(-1002);
    /// CAN frame not received/too-stale. Check the CAN bus wiring, CAN bus
    /// utilization, and power to the device.
    pub const RX_TIMEOUT: StatusCode = StatusCode(-1003);
    /// CAN Transmit timed out.
    pub const TX_TIMEOUT: StatusCode = StatusCode(-1004);
    /// ArbID is incorrect.
    pub const UNEXPECTED_ARB_ID: StatusCode = StatusCode(-1005);
    /// CanOverflowed
    pub const CAN_OVERFLOWED: StatusCode = StatusCode(-1006);
    /// Sensor Not Present.
    pub const SENSOR_NOT_PRESENT: StatusCode = StatusCode(-1007);
    /// Firmware Too Old.  Use Phoenix Tuner X to field upgrade your CTRE CAN
    /// device firmware(CRF).  Then restart your robot application to clear
    /// this error.
    pub const FIRMWARE_TOO_OLD: StatusCode = StatusCode(-1008);
    /// Control Frame Period could not be changed.  Most likely it is not
    /// being transmitted.
    pub const COULD_NOT_CHANGE_PERIOD: StatusCode = StatusCode(-1009);
    /// BufferFailure
    pub const BUFFER_FAILURE: StatusCode = StatusCode(-1010);
    /// Firmware is legacy non-FRC version.  Use Phoenix Tuner X to field
    /// upgrade your CTRE CAN device firmware(CRF).  Firmware greater than
    /// 20.0 required.
    pub const FIRMWARE_NON_FRC: StatusCode = StatusCode(-1011);
    /// General Error Occurred.
    pub const GENERAL_ERROR: StatusCode = StatusCode(-1100);
    /// No new response to update signal.
    pub const SIG_NOT_UPDATED: StatusCode = StatusCode(-1200);
    /// NotAllPIDValuesUpdated
    pub const NOT_ALL_P_ID_VALUES_UPDATED: StatusCode = StatusCode(-1201);
    /// GEN_PORT_ERROR
    pub const GEN_PORT_ERROR: StatusCode = StatusCode(-1300);
    /// PORT_MODULE_TYPE_MISMATCH
    pub const PORT_MODULE_TYPE_MISMATCH: StatusCode = StatusCode(-1301);
    /// GEN_MODULE_ERROR
    pub const GEN_MODULE_ERROR: StatusCode = StatusCode(-1400);
    /// MODULE_NOT_INIT_SET_ERROR
    pub const MODULE_NOT_INIT_SET_ERROR: StatusCode = StatusCode(-1401);
    /// MODULE_NOT_INIT_GET_ERROR
    pub const MODULE_NOT_INIT_GET_ERROR: StatusCode = StatusCode(-1402);
    /// Wheel Radius is too small, cannot get distance traveled.
    pub const WHEEL_RADIUS_TOO_SMALL: StatusCode = StatusCode(-1500);
    /// Ticks per revolution is 0, cannot get heading.
    pub const TICKS_PER_REV_ZERO: StatusCode = StatusCode(-1501);
    /// Distance between wheels is too small, cannot get heading.
    pub const DISTANCE_BETWEEN_WHEELS_TOO_SMALL: StatusCode = StatusCode(-1502);
    /// GainsAreNotSet
    pub const GAINS_ARE_NOT_SET: StatusCode = StatusCode(-1503);
    /// Use RemoteLimitSwitchSource instead of LimitSwitchSource.
    pub const WRONG_REMOTE_LIMIT_SWITCH_SOURCE: StatusCode = StatusCode(-1504);
    /// Motor Controller Voltage Compensation should not be used with
    /// setVoltage().  This causes compensation to happen twice.  Disable
    /// Voltage Compensation by calling enableVoltageCompensation(false) in
    /// order to use setVoltage().
    pub const DOUBLE_VOLTAGE_COMPENSATING_WPI: StatusCode = StatusCode(-1505);
    /// CANdleAnimSlotOutOfBounds
    pub const CANDLE_ANIM_SLOT_OUT_OF_BOUNDS: StatusCode = StatusCode(-1506);
    /// IncompatibleMode
    pub const INCOMPATIBLE_MODE: StatusCode = StatusCode(-1600);
    /// Handle passed into function is incorrect.
    pub const INVALID_HANDLE: StatusCode = StatusCode(-1601);
    /// Features requires newer firmware version.
    pub const FEATURE_REQUIRES_HIGHER_FIRM: StatusCode = StatusCode(-1700);
    /// Config factory default features require firmware &gt;=3.10.
    pub const CONFIG_FACTORY_DEFAULT_REQUIRES_HIGHER_FIRM: StatusCode = StatusCode(-1702);
    /// Config Motion S Curve Strength features require firmware &gt;=4.16.
    pub const CONFIG_MOTION_S_CURVE_REQUIRES_HIGHER_FIRM: StatusCode = StatusCode(-1703);
    /// Talon FX(Falcon 500) Firmware Too Old.  Use Phoenix Tuner to field
    /// upgrade your CTRE CAN device firmware(CRF) to &gt;=20.3. Then restart
    /// your robot application to clear this error.
    pub const TALONFX_FIRMWARE_PRE_VBAT_DETECT: StatusCode = StatusCode(-1704);
    /// CANdleAnimationsRequireHigherFirm
    pub const CANDLE_ANIMATIONS_REQUIRE_HIGHER_FIRM: StatusCode = StatusCode(-1705);
    /// LibraryCouldNotBeLoaded
    pub const LIBRARY_COULD_NOT_BE_LOADED: StatusCode = StatusCode(-1800);
    /// MissingRoutineInLibrary
    pub const MISSING_ROUTINE_IN_LIBRARY: StatusCode = StatusCode(-1801);
    /// ResourceNotAvailable
    pub const RESOURCE_NOT_AVAILABLE: StatusCode = StatusCode(-1802);
    /// Could not find music file specified, try specifying an absolute path.
    pub const MUSIC_FILE_NOT_FOUND: StatusCode = StatusCode(-1900);
    /// Music file size is incorrect, could not parse correctly. Ensure you're
    /// using Tuner to generate file.
    pub const MUSIC_FILE_WRONG_SIZE: StatusCode = StatusCode(-1901);
    /// Music file version is too new, update Phoenix to utilize this file.
    pub const MUSIC_FILE_TOO_NEW: StatusCode = StatusCode(-1902);
    /// Music file is invalid. Ensure you're using Tuner to generate file.
    pub const MUSIC_FILE_INVALID: StatusCode = StatusCode(-1903);
    /// An invalid orchestra action occurred. Ensure a music file is loaded.
    pub const INVALID_ORCHESTRA_ACTION: StatusCode = StatusCode(-1904);
    /// This music file version is too old. Regenerate file using Tuner.
    pub const MUSIC_FILE_TOO_OLD: StatusCode = StatusCode(-1905);
    /// Music interrupted due to one of the instruments being commanded a
    /// different control mode. Press Play to resume music.
    pub const MUSIC_INTERRUPTED: StatusCode = StatusCode(-1906);
    /// This device doesn't support MusicTone control mode.
    pub const MUSIC_NOT_SUPPORTED: StatusCode = StatusCode(-1907);
    /// kInvalidInterface
    pub const K_INVALID_INTERFACE: StatusCode = StatusCode(-2000);
    /// kInvalidGuid
    pub const K_INVALID_GUID: StatusCode = StatusCode(-2001);
    /// kInvalidClass
    pub const K_INVALID_CLASS: StatusCode = StatusCode(-2002);
    /// kInvalidProtocol
    pub const K_INVALID_PROTOCOL: StatusCode = StatusCode(-2003);
    /// kInvalidPath
    pub const K_INVALID_PATH: StatusCode = StatusCode(-2004);
    /// kGeneralWinUsbError
    pub const K_GENERAL_WIN_USB_ERROR: StatusCode = StatusCode(-2005);
    /// kFailedSetup
    pub const K_FAILED_SETUP: StatusCode = StatusCode(-2006);
    /// kListenFailed
    pub const K_LISTEN_FAILED: StatusCode = StatusCode(-2007);
    /// kSendFailed
    pub const K_SEND_FAILED: StatusCode = StatusCode(-2008);
    /// kReceiveFailed
    pub const K_RECEIVE_FAILED: StatusCode = StatusCode(-2009);
    /// kInvalidRespFormat
    pub const K_INVALID_RESP_FORMAT: StatusCode = StatusCode(-2010);
    /// kWinUsbInitFailed
    pub const K_WIN_USB_INIT_FAILED: StatusCode = StatusCode(-2011);
    /// kWinUsbQueryFailed
    pub const K_WIN_USB_QUERY_FAILED: StatusCode = StatusCode(-2012);
    /// kWinUsbGeneralError
    pub const K_WIN_USB_GENERAL_ERROR: StatusCode = StatusCode(-2013);
    /// kAccessDenied
    pub const K_ACCESS_DENIED: StatusCode = StatusCode(-2014);
    /// kFirmwareInvalidResponse
    pub const K_FIRMWARE_INVALID_RESPONSE: StatusCode = StatusCode(-2015);
    /// This StatusCode has not been initialized. Make sure the StatusCode is
    /// getting assigned to the return of a method.
    pub const STATUS_CODE_NOT_INITIALIZED: StatusCode = StatusCode(-10000);
    /// WarningNotInitialized
    pub const WARNING_NOT_INITIALIZED: StatusCode = StatusCode(10000);
    /// The timestamp reported by CANivore is at least 10ms older than the
    /// timestamp reported by the system, indicating it's fallen out of sync.
    /// This does not impact the data of this message, only the timing.
    pub const HW_TIMESTAMP_OUT_OF_SYNC: StatusCode = StatusCode(10001);
    /// Do not apply or refresh configs periodically, as configs are blocking.
    pub const FREQUENT_CONFIG_CALLS: StatusCode = StatusCode(10002);
    /// The given network/CAN bus is invalid. Verify that any status signals
    /// provided are on the same network and that the network is present.
    pub const INVALID_NETWORK: StatusCode = StatusCode(-10001);
    /// The CAN bus does not support multi-signal synchronization.
    pub const MULTI_SIGNAL_NOT_SUPPORTED: StatusCode = StatusCode(-10002);
    /// Could not cast from base value to this particular signal's type
    pub const COULD_NOT_CAST: StatusCode = StatusCode(-10003);
    /// Could not find this value when searching for it
    pub const NOT_FOUND: StatusCode = StatusCode(-10004);
    /// This is not supported
    pub const NOT_SUPPORTED: StatusCode = StatusCode(-10005);
    /// Could not determine context from this device hash
    pub const MISSING_CONTEXT: StatusCode = StatusCode(-10006);
    /// Model name in license file does not match model name of selected
    /// device.
    pub const MODEL_MISMATCH: StatusCode = StatusCode(-10007);
    /// Serial Number in license file does not match model name of selected
    /// device.
    pub const SERIAL_MISMATCH: StatusCode = StatusCode(-10008);
    /// Could not find specified file.
    pub const NO_FILE: StatusCode = StatusCode(-10009);
    /// License did not successfully download to Device.
    pub const LICENSE_DOWNLOAD_FAILED: StatusCode = StatusCode(-10010);
    /// Self Test report does not have any values, is the firmware up to date?
    pub const SELF_TEST_IS_EMPTY: StatusCode = StatusCode(-10011);
    /// Failed to lookup signal properties.  This can happen if the fimware is
    /// too new and supports signals that older APIs do not support.
    pub const SIGNAL_LOOKUP_FAILED: StatusCode = StatusCode(-10012);
    /// The current mode of the device is invalid for getting this signal.
    pub const INVALID_MODE_TO_GET_SIGNAL: StatusCode = StatusCode(-10013);
    /// Device is not licensed. Cannot get any data from it.
    pub const UNLICENSED_DEVICE: StatusCode = StatusCode(-10014);
    /// Size is invalid.
    pub const INVALID_SIZE: StatusCode = StatusCode(-10015);
    /// InvalidLicenseResponse
    pub const INVALID_LICENSE_RESPONSE: StatusCode = StatusCode(-10016);
    /// InvalidContext
    pub const INVALID_CONTEXT: StatusCode = StatusCode(-10017);
    /// InternalError
    pub const INTERNAL_ERROR: StatusCode = StatusCode(-10018);
    /// kDeviceResponseIncorrect
    pub const K_DEVICE_RESPONSE_INCORRECT: StatusCode = StatusCode(-10019);
    /// kErrorPollingForDevices
    pub const K_ERROR_POLLING_FOR_DEVICES: StatusCode = StatusCode(-10020);
    /// Device firmware could not be retrieved. Check that the device is
    /// running v6 firmware, the device ID is correct, the specified CAN bus
    /// is correct, and the device is powered.
    pub const COULD_NOT_RETRIEVE_V6_FIRMWARE: StatusCode = StatusCode(-10021);
    /// Device firmware could not be decoded. Check that the device is running
    /// v6 firmware, the device ID is correct, the specified CAN bus is
    /// correct, and the device is powered.
    pub const COULD_NOT_DECODE_DEVICE_FIRMWARE: StatusCode = StatusCode(-10022);
    /// The values specified for master are in valid.  Make sure the Device ID
    /// of master are correct.
    pub const INVALID_ID_TOFOLLOW: StatusCode = StatusCode(-10023);
    /// Using a Pro only feature on an unlicensed device. The device may not
    /// behave as expected if it continues to operate while unlicensed.
    pub const USING_PRO_FEATURE_ON_UNLICENSED_DEVICE: StatusCode = StatusCode(-10024);
    /// Firmware Too New.  Use Phoenix Tuner X to field upgrade your CTRE CAN
    /// device firmware(CRF) to a compatible version.  Then restart your robot
    /// application to clear this error.
    pub const FIRMWARE_TOO_NEW: StatusCode = StatusCode(-10025);
    /// The data frame could not be serialized for transmit.
    pub const COULD_NOT_SERIALIZE: StatusCode = StatusCode(-10026);
    /// The mechanism is disabled due to a fault in one of the devices.
    pub const MECHANISM_FAULTED: StatusCode = StatusCode(-10027);
    /// Firmware version is not compatible with this version of Phoenix. Make
    /// sure your firmware and API major versions match.
    pub const FIRMWARE_VERS_NOT_COMPATIBLE: StatusCode = StatusCode(-10028);
    /// Could not find specified directory.
    pub const DIRECTORY_MISSING: StatusCode = StatusCode(-10029);
    /// This API version is too old for the firmware on the device. Either
    /// upgrade the API to a newer version or downgrade the device firmware to
    /// an older version for correct behavior.
    pub const API_TOO_OLD: StatusCode = StatusCode(-10030);
    /// The signal logger is not running. Start the signal logger before
    /// writing any signals.
    pub const LOGGER_NOT_RUNNING: StatusCode = StatusCode(-10031);
    /// Blocking operations, such as configs, cannot have a timeout of 0. Pass
    /// in a non-zero timeout (typically 0.050+ seconds) for normal operation.
    pub const TIMEOUT_CANNOT_BE_ZERO: StatusCode = StatusCode(-10032);
    /// Device cannot be licensed while it is control enabled. Disable and
    /// neutral the device to apply the licenses.
    pub const CANNOT_LICENSE_WHILE_ENABLED: StatusCode = StatusCode(-10033);
    /// Could not open or read the given file.
    pub const INVALID_FILE: StatusCode = StatusCode(-10034);
    /// The given hoot log requires an older version of Phoenix API.
    pub const HOOT_LOG_TOO_OLD: StatusCode = StatusCode(-10035);
    /// The given hoot log requires a newer version of Phoenix API.
    pub const HOOT_LOG_TOO_NEW: StatusCode = StatusCode(-10036);
    /// Hoot log is not licensed. Cannot get any data from it.
    pub const UNLICENSED_HOOT_LOG: StatusCode = StatusCode(-10037);
    /// The simulation timing cannot be advanced by a time step while
    /// unpaused. Pause the simulator before advancing time.
    pub const CANNOT_STEP_WHILE_UNPAUSED: StatusCode = StatusCode(-10038);
    /// Hoot replay does not support replaying multiple files. Ensure that
    /// only one file is loaded at a time.
    pub const MULTIPLE_REPLAY_NOT_SUPPORTED: StatusCode = StatusCode(-10039);
    /// The maximum number of loggable user signals has been exceeded.
    /// Additional user signals will not be logged.
    pub const USER_SIGNAL_LIMIT_EXCEEDED: StatusCode = StatusCode(-10040);
    /// The provided model was not a valid device type.
    pub const INVALID_DEVICE_MODEL: StatusCode = StatusCode(-10041);
    /// The requested signal is missing or not supported. Verify that the
    /// device firmware is up-to-date.
    pub const SIGNAL_NOT_SUPPORTED_OR_MISSING: StatusCode = StatusCode(-10042);
    /// The schema for the logged user signal is invalid or missing. Ensure
    /// that the schema is written before the user signal.
    pub const MISSING_SCHEMA: StatusCode = StatusCode(-10043);
    /// The device ID is invalid. Ensure the device is constructed with a
    /// valid ID (0-62).
    pub const INVALID_DEVICE_ID: StatusCode = StatusCode(-10044);

    /// The C++ `GetName()`: the code's name, "Unknown" if it has none.
    pub const fn get_name(&self) -> &'static str {
        match self.0 {
            0 => "OK",
            -100 => "TaskIsBusy",
            -101 => "InvalidDeviceSpec",
            -102 => "EcuIsNotPresent",
            -103 => "CouldNotEnterBl",
            -104 => "CouldNotConfirmBl",
            -105 => "CouldNotErase",
            -106 => "CouldNotSendFlash",
            -107 => "CouldNotValidate",
            -108 => "CouldNotRunApp",
            -109 => "CouldNotReqSetId",
            -110 => "CouldNotConfirmId",
            -111 => "FlashWasGood",
            -112 => "AppTooOld",
            -113 => "CouldNotReqSetDesc",
            -114 => "CompileSzIsWrong",
            -115 => "GadgeteerDeviceNoSetId",
            -116 => "InvalidTask",
            -117 => "NotImplemented",
            -118 => "NoDevicesOnBus",
            -119 => "MoreThanOneFile",
            -120 => "NodeIsInvalid",
            -121 => "InvalidDeviceDescriptor",
            -123 => "CouldNotSendCanFrame",
            -124 => "NormalModeMsgNotPresent",
            -125 => "FeatureNotSupported",
            -126 => "NotUpdating",
            -127 => "CorruptedPOST",
            -128 => "NoConfigs",
            -129 => "ConfigFailed",
            -130 => "CouldNotReqFactoryDefault",
            -131 => "CustomNameNotSupported",
            -132 => "ConfigReadWriteMismatch",
            -133 => "CouldNotReqSetConfigs",
            -134 => "InsufficientSz",
            -135 => "InvalidModel",
            -140 => "CouldNotReqDevInfo",
            -141 => "NoControls",
            -142 => "DeviceIsNull",
            -143 => "DeviceDidNotRespondToDiagReq",
            -144 => "OnlySupportedInTunerX",
            -145 => "CanivCliError",
            -200 => "InvalidCrfBadHeader",
            -201 => "InvalidCrfFileSzInvald",
            -202 => "InvalidCrfWrongProduct",
            -203 => "InvalidCrfNoSects",
            -204 => "InvalidCrfBadSectHeader",
            -205 => "InvalidCrfBadSectSize",
            -206 => "NoCrfFile",
            -300 => "CouldNotFindDynamicId",
            -301 => "DidNotGetDhcp",
            -302 => "DidNotGetFullDhcp",
            -350 => "InvalidLicenseResp",
            -351 => "InvalidCanivCache",
            -500 => "CannotOpenSerialPort",
            -501 => "CannotWriteSerialPort",
            -502 => "CannotReadSerialPort",
            -503 => "CannotSerialToDevice",
            -504 => "NoSerialControlFrameResp",
            -600 => "CannotOpenUdpPort",
            -601 => "CannotWriteUdpPort",
            -602 => "CannotReadUdpPort",
            -603 => "CannotUdpToDevice",
            -604 => "NoUdpControlFrameResp",
            -605 => "TimeoutIso15Response",
            -700 => "InvalidJson",
            -800 => "AppIsTerminating",
            1000 => "CanMessageStale",
            1006 => "BufferFull",
            1010 => "PulseWidthSensorNotPresent",
            1100 => "GeneralWarning",
            1103 => "FirmVersionCouldNotBeRetrieved",
            1104 => "FeaturesNotAvailableYet",
            1105 => "ControlModeNotValid",
            1106 => "ControlModeNotSupportedYet",
            1109 => "MotProfFirmThreshold",
            1110 => "MotProfFirmThreshold2",
            1200 => "SimDeviceNotFound",
            1201 => "SimPhysicsTypeNotSupported",
            1202 => "SimDeviceAlreadyExists",
            -1001 => "TxFailed",
            -1002 => "InvalidParamValue",
            -1003 => "RxTimeout",
            -1004 => "TxTimeout",
            -1005 => "UnexpectedArbId",
            -1006 => "CanOverflowed",
            -1007 => "SensorNotPresent",
            -1008 => "FirmwareTooOld",
            -1009 => "CouldNotChangePeriod",
            -1010 => "BufferFailure",
            -1011 => "FirmwareNonFRC",
            -1100 => "GeneralError",
            -1200 => "SigNotUpdated",
            -1201 => "NotAllPIDValuesUpdated",
            -1300 => "GEN_PORT_ERROR",
            -1301 => "PORT_MODULE_TYPE_MISMATCH",
            -1400 => "GEN_MODULE_ERROR",
            -1401 => "MODULE_NOT_INIT_SET_ERROR",
            -1402 => "MODULE_NOT_INIT_GET_ERROR",
            -1500 => "WheelRadiusTooSmall",
            -1501 => "TicksPerRevZero",
            -1502 => "DistanceBetweenWheelsTooSmall",
            -1503 => "GainsAreNotSet",
            -1504 => "WrongRemoteLimitSwitchSource",
            -1505 => "DoubleVoltageCompensatingWPI",
            -1506 => "CANdleAnimSlotOutOfBounds",
            -1600 => "IncompatibleMode",
            -1601 => "InvalidHandle",
            -1700 => "FeatureRequiresHigherFirm",
            -1702 => "ConfigFactoryDefaultRequiresHigherFirm",
            -1703 => "ConfigMotionSCurveRequiresHigherFirm",
            -1704 => "TalonFXFirmwarePreVBatDetect",
            -1705 => "CANdleAnimationsRequireHigherFirm",
            -1800 => "LibraryCouldNotBeLoaded",
            -1801 => "MissingRoutineInLibrary",
            -1802 => "ResourceNotAvailable",
            -1900 => "MusicFileNotFound",
            -1901 => "MusicFileWrongSize",
            -1902 => "MusicFileTooNew",
            -1903 => "MusicFileInvalid",
            -1904 => "InvalidOrchestraAction",
            -1905 => "MusicFileTooOld",
            -1906 => "MusicInterrupted",
            -1907 => "MusicNotSupported",
            -2000 => "kInvalidInterface",
            -2001 => "kInvalidGuid",
            -2002 => "kInvalidClass",
            -2003 => "kInvalidProtocol",
            -2004 => "kInvalidPath",
            -2005 => "kGeneralWinUsbError",
            -2006 => "kFailedSetup",
            -2007 => "kListenFailed",
            -2008 => "kSendFailed",
            -2009 => "kReceiveFailed",
            -2010 => "kInvalidRespFormat",
            -2011 => "kWinUsbInitFailed",
            -2012 => "kWinUsbQueryFailed",
            -2013 => "kWinUsbGeneralError",
            -2014 => "kAccessDenied",
            -2015 => "kFirmwareInvalidResponse",
            -10000 => "StatusCodeNotInitialized",
            10000 => "WarningNotInitialized",
            10001 => "HwTimestampOutOfSync",
            10002 => "FrequentConfigCalls",
            -10001 => "InvalidNetwork",
            -10002 => "MultiSignalNotSupported",
            -10003 => "CouldNotCast",
            -10004 => "NotFound",
            -10005 => "NotSupported",
            -10006 => "MissingContext",
            -10007 => "ModelMismatch",
            -10008 => "SerialMismatch",
            -10009 => "NoFile",
            -10010 => "LicenseDownloadFailed",
            -10011 => "SelfTestIsEmpty",
            -10012 => "SignalLookupFailed",
            -10013 => "InvalidModeToGetSignal",
            -10014 => "UnlicensedDevice",
            -10015 => "InvalidSize",
            -10016 => "InvalidLicenseResponse",
            -10017 => "InvalidContext",
            -10018 => "InternalError",
            -10019 => "kDeviceResponseIncorrect",
            -10020 => "kErrorPollingForDevices",
            -10021 => "CouldNotRetrieveV6Firmware",
            -10022 => "CouldNotDecodeDeviceFirmware",
            -10023 => "InvalidIDToFollow",
            -10024 => "UsingProFeatureOnUnlicensedDevice",
            -10025 => "FirmwareTooNew",
            -10026 => "CouldNotSerialize",
            -10027 => "MechanismFaulted",
            -10028 => "FirmwareVersNotCompatible",
            -10029 => "DirectoryMissing",
            -10030 => "ApiTooOld",
            -10031 => "LoggerNotRunning",
            -10032 => "TimeoutCannotBeZero",
            -10033 => "CannotLicenseWhileEnabled",
            -10034 => "InvalidFile",
            -10035 => "HootLogTooOld",
            -10036 => "HootLogTooNew",
            -10037 => "UnlicensedHootLog",
            -10038 => "CannotStepWhileUnpaused",
            -10039 => "MultipleReplayNotSupported",
            -10040 => "UserSignalLimitExceeded",
            -10041 => "InvalidDeviceModel",
            -10042 => "SignalNotSupportedOrMissing",
            -10043 => "MissingSchema",
            -10044 => "InvalidDeviceId",
            _ => "Unknown",
        }
    }
}

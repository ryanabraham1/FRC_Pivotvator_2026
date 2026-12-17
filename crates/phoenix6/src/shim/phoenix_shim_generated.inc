// @generated: C struct -> Phoenix C++ conversions and per-request SetControl entry points.

static ctre::phoenix6::configs::AudioConfigs to_cpp(const phx_AudioConfigs& c) {
    ctre::phoenix6::configs::AudioConfigs o{};
    o.BeepOnBoot = c.BeepOnBoot != 0;
    o.BeepOnConfig = c.BeepOnConfig != 0;
    o.AllowMusicDurDisable = c.AllowMusicDurDisable != 0;
    return o;
}

static ctre::phoenix6::configs::ClosedLoopGeneralConfigs to_cpp(const phx_ClosedLoopGeneralConfigs& c) {
    ctre::phoenix6::configs::ClosedLoopGeneralConfigs o{};
    o.ContinuousWrap = c.ContinuousWrap != 0;
    o.DifferentialContinuousWrap = c.DifferentialContinuousWrap != 0;
    o.GainSchedErrorThreshold = units::angle::turn_t{c.GainSchedErrorThreshold};
    o.GainSchedKpBehavior = ctre::phoenix6::signals::GainSchedKpBehaviorValue{c.GainSchedKpBehavior};
    return o;
}

static ctre::phoenix6::configs::ClosedLoopRampsConfigs to_cpp(const phx_ClosedLoopRampsConfigs& c) {
    ctre::phoenix6::configs::ClosedLoopRampsConfigs o{};
    o.DutyCycleClosedLoopRampPeriod = units::time::second_t{c.DutyCycleClosedLoopRampPeriod};
    o.VoltageClosedLoopRampPeriod = units::time::second_t{c.VoltageClosedLoopRampPeriod};
    o.TorqueClosedLoopRampPeriod = units::time::second_t{c.TorqueClosedLoopRampPeriod};
    return o;
}

static ctre::phoenix6::configs::CurrentLimitsConfigs to_cpp(const phx_CurrentLimitsConfigs& c) {
    ctre::phoenix6::configs::CurrentLimitsConfigs o{};
    o.StatorCurrentLimit = units::current::ampere_t{c.StatorCurrentLimit};
    o.StatorCurrentLimitEnable = c.StatorCurrentLimitEnable != 0;
    o.SupplyCurrentLimit = units::current::ampere_t{c.SupplyCurrentLimit};
    o.SupplyCurrentLimitEnable = c.SupplyCurrentLimitEnable != 0;
    o.SupplyCurrentLowerLimit = units::current::ampere_t{c.SupplyCurrentLowerLimit};
    o.SupplyCurrentLowerTime = units::time::second_t{c.SupplyCurrentLowerTime};
    return o;
}

static ctre::phoenix6::configs::CustomParamsConfigs to_cpp(const phx_CustomParamsConfigs& c) {
    ctre::phoenix6::configs::CustomParamsConfigs o{};
    o.CustomParam0 = c.CustomParam0;
    o.CustomParam1 = c.CustomParam1;
    return o;
}

static ctre::phoenix6::configs::DifferentialConstantsConfigs to_cpp(const phx_DifferentialConstantsConfigs& c) {
    ctre::phoenix6::configs::DifferentialConstantsConfigs o{};
    o.PeakDifferentialDutyCycle = units::dimensionless::scalar_t{c.PeakDifferentialDutyCycle};
    o.PeakDifferentialVoltage = units::voltage::volt_t{c.PeakDifferentialVoltage};
    o.PeakDifferentialTorqueCurrent = units::current::ampere_t{c.PeakDifferentialTorqueCurrent};
    return o;
}

static ctre::phoenix6::configs::DifferentialSensorsConfigs to_cpp(const phx_DifferentialSensorsConfigs& c) {
    ctre::phoenix6::configs::DifferentialSensorsConfigs o{};
    o.DifferentialSensorSource = ctre::phoenix6::signals::DifferentialSensorSourceValue{c.DifferentialSensorSource};
    o.DifferentialTalonFXSensorID = c.DifferentialTalonFXSensorID;
    o.DifferentialRemoteSensorID = c.DifferentialRemoteSensorID;
    o.SensorToDifferentialRatio = units::dimensionless::scalar_t{c.SensorToDifferentialRatio};
    return o;
}

static ctre::phoenix6::configs::FeedbackConfigs to_cpp(const phx_FeedbackConfigs& c) {
    ctre::phoenix6::configs::FeedbackConfigs o{};
    o.FeedbackRotorOffset = units::angle::turn_t{c.FeedbackRotorOffset};
    o.SensorToMechanismRatio = units::dimensionless::scalar_t{c.SensorToMechanismRatio};
    o.RotorToSensorRatio = units::dimensionless::scalar_t{c.RotorToSensorRatio};
    o.FeedbackSensorSource = ctre::phoenix6::signals::FeedbackSensorSourceValue{c.FeedbackSensorSource};
    o.FeedbackRemoteSensorID = c.FeedbackRemoteSensorID;
    o.VelocityFilterTimeConstant = units::time::second_t{c.VelocityFilterTimeConstant};
    return o;
}

static ctre::phoenix6::configs::FovParamsConfigs to_cpp(const phx_FovParamsConfigs& c) {
    ctre::phoenix6::configs::FovParamsConfigs o{};
    o.FOVCenterX = units::angle::degree_t{c.FOVCenterX};
    o.FOVCenterY = units::angle::degree_t{c.FOVCenterY};
    o.FOVRangeX = units::angle::degree_t{c.FOVRangeX};
    o.FOVRangeY = units::angle::degree_t{c.FOVRangeY};
    return o;
}

static ctre::phoenix6::configs::GyroTrimConfigs to_cpp(const phx_GyroTrimConfigs& c) {
    ctre::phoenix6::configs::GyroTrimConfigs o{};
    o.GyroScalarX = units::dimensionless::scalar_t{c.GyroScalarX};
    o.GyroScalarY = units::dimensionless::scalar_t{c.GyroScalarY};
    o.GyroScalarZ = units::dimensionless::scalar_t{c.GyroScalarZ};
    return o;
}

static ctre::phoenix6::configs::HardwareLimitSwitchConfigs to_cpp(const phx_HardwareLimitSwitchConfigs& c) {
    ctre::phoenix6::configs::HardwareLimitSwitchConfigs o{};
    o.ForwardLimitType = ctre::phoenix6::signals::ForwardLimitTypeValue{c.ForwardLimitType};
    o.ForwardLimitAutosetPositionEnable = c.ForwardLimitAutosetPositionEnable != 0;
    o.ForwardLimitAutosetPositionValue = units::angle::turn_t{c.ForwardLimitAutosetPositionValue};
    o.ForwardLimitEnable = c.ForwardLimitEnable != 0;
    o.ForwardLimitSource = ctre::phoenix6::signals::ForwardLimitSourceValue{c.ForwardLimitSource};
    o.ForwardLimitRemoteSensorID = c.ForwardLimitRemoteSensorID;
    o.ReverseLimitType = ctre::phoenix6::signals::ReverseLimitTypeValue{c.ReverseLimitType};
    o.ReverseLimitAutosetPositionEnable = c.ReverseLimitAutosetPositionEnable != 0;
    o.ReverseLimitAutosetPositionValue = units::angle::turn_t{c.ReverseLimitAutosetPositionValue};
    o.ReverseLimitEnable = c.ReverseLimitEnable != 0;
    o.ReverseLimitSource = ctre::phoenix6::signals::ReverseLimitSourceValue{c.ReverseLimitSource};
    o.ReverseLimitRemoteSensorID = c.ReverseLimitRemoteSensorID;
    return o;
}

static ctre::phoenix6::configs::MagnetSensorConfigs to_cpp(const phx_MagnetSensorConfigs& c) {
    ctre::phoenix6::configs::MagnetSensorConfigs o{};
    o.SensorDirection = ctre::phoenix6::signals::SensorDirectionValue{c.SensorDirection};
    o.MagnetOffset = units::angle::turn_t{c.MagnetOffset};
    o.AbsoluteSensorDiscontinuityPoint = units::angle::turn_t{c.AbsoluteSensorDiscontinuityPoint};
    return o;
}

static ctre::phoenix6::configs::MotionMagicConfigs to_cpp(const phx_MotionMagicConfigs& c) {
    ctre::phoenix6::configs::MotionMagicConfigs o{};
    o.MotionMagicCruiseVelocity = units::angular_velocity::turns_per_second_t{c.MotionMagicCruiseVelocity};
    o.MotionMagicAcceleration = units::angular_acceleration::turns_per_second_squared_t{c.MotionMagicAcceleration};
    o.MotionMagicJerk = units::angular_jerk::turns_per_second_cubed_t{c.MotionMagicJerk};
    o.MotionMagicExpo_kV = ctre::unit::volts_per_turn_per_second_t{c.MotionMagicExpo_kV};
    o.MotionMagicExpo_kA = ctre::unit::volts_per_turn_per_second_squared_t{c.MotionMagicExpo_kA};
    return o;
}

static ctre::phoenix6::configs::MotorOutputConfigs to_cpp(const phx_MotorOutputConfigs& c) {
    ctre::phoenix6::configs::MotorOutputConfigs o{};
    o.Inverted = ctre::phoenix6::signals::InvertedValue{c.Inverted};
    o.NeutralMode = ctre::phoenix6::signals::NeutralModeValue{c.NeutralMode};
    o.DutyCycleNeutralDeadband = units::dimensionless::scalar_t{c.DutyCycleNeutralDeadband};
    o.PeakForwardDutyCycle = units::dimensionless::scalar_t{c.PeakForwardDutyCycle};
    o.PeakReverseDutyCycle = units::dimensionless::scalar_t{c.PeakReverseDutyCycle};
    o.ControlTimesyncFreqHz = units::frequency::hertz_t{c.ControlTimesyncFreqHz};
    return o;
}

static ctre::phoenix6::configs::MountPoseConfigs to_cpp(const phx_MountPoseConfigs& c) {
    ctre::phoenix6::configs::MountPoseConfigs o{};
    o.MountPoseYaw = units::angle::degree_t{c.MountPoseYaw};
    o.MountPosePitch = units::angle::degree_t{c.MountPosePitch};
    o.MountPoseRoll = units::angle::degree_t{c.MountPoseRoll};
    return o;
}

static ctre::phoenix6::configs::OpenLoopRampsConfigs to_cpp(const phx_OpenLoopRampsConfigs& c) {
    ctre::phoenix6::configs::OpenLoopRampsConfigs o{};
    o.DutyCycleOpenLoopRampPeriod = units::time::second_t{c.DutyCycleOpenLoopRampPeriod};
    o.VoltageOpenLoopRampPeriod = units::time::second_t{c.VoltageOpenLoopRampPeriod};
    o.TorqueOpenLoopRampPeriod = units::time::second_t{c.TorqueOpenLoopRampPeriod};
    return o;
}

static ctre::phoenix6::configs::Pigeon2FeaturesConfigs to_cpp(const phx_Pigeon2FeaturesConfigs& c) {
    ctre::phoenix6::configs::Pigeon2FeaturesConfigs o{};
    o.EnableCompass = c.EnableCompass != 0;
    o.DisableTemperatureCompensation = c.DisableTemperatureCompensation != 0;
    o.DisableNoMotionCalibration = c.DisableNoMotionCalibration != 0;
    return o;
}

static ctre::phoenix6::configs::ProximityParamsConfigs to_cpp(const phx_ProximityParamsConfigs& c) {
    ctre::phoenix6::configs::ProximityParamsConfigs o{};
    o.ProximityThreshold = units::length::meter_t{c.ProximityThreshold};
    o.ProximityHysteresis = units::length::meter_t{c.ProximityHysteresis};
    o.MinSignalStrengthForValidMeasurement = units::dimensionless::scalar_t{c.MinSignalStrengthForValidMeasurement};
    return o;
}

static ctre::phoenix6::configs::Slot0Configs to_cpp(const phx_Slot0Configs& c) {
    ctre::phoenix6::configs::Slot0Configs o{};
    o.kP = units::dimensionless::scalar_t{c.kP};
    o.kI = units::dimensionless::scalar_t{c.kI};
    o.kD = units::dimensionless::scalar_t{c.kD};
    o.kS = units::dimensionless::scalar_t{c.kS};
    o.kV = units::dimensionless::scalar_t{c.kV};
    o.kA = units::dimensionless::scalar_t{c.kA};
    o.kG = units::dimensionless::scalar_t{c.kG};
    o.GravityType = ctre::phoenix6::signals::GravityTypeValue{c.GravityType};
    o.StaticFeedforwardSign = ctre::phoenix6::signals::StaticFeedforwardSignValue{c.StaticFeedforwardSign};
    o.GravityArmPositionOffset = units::angle::turn_t{c.GravityArmPositionOffset};
    o.GainSchedBehavior = ctre::phoenix6::signals::GainSchedBehaviorValue{c.GainSchedBehavior};
    return o;
}

static ctre::phoenix6::configs::Slot1Configs to_cpp(const phx_Slot1Configs& c) {
    ctre::phoenix6::configs::Slot1Configs o{};
    o.kP = units::dimensionless::scalar_t{c.kP};
    o.kI = units::dimensionless::scalar_t{c.kI};
    o.kD = units::dimensionless::scalar_t{c.kD};
    o.kS = units::dimensionless::scalar_t{c.kS};
    o.kV = units::dimensionless::scalar_t{c.kV};
    o.kA = units::dimensionless::scalar_t{c.kA};
    o.kG = units::dimensionless::scalar_t{c.kG};
    o.GravityType = ctre::phoenix6::signals::GravityTypeValue{c.GravityType};
    o.StaticFeedforwardSign = ctre::phoenix6::signals::StaticFeedforwardSignValue{c.StaticFeedforwardSign};
    o.GravityArmPositionOffset = units::angle::turn_t{c.GravityArmPositionOffset};
    o.GainSchedBehavior = ctre::phoenix6::signals::GainSchedBehaviorValue{c.GainSchedBehavior};
    return o;
}

static ctre::phoenix6::configs::Slot2Configs to_cpp(const phx_Slot2Configs& c) {
    ctre::phoenix6::configs::Slot2Configs o{};
    o.kP = units::dimensionless::scalar_t{c.kP};
    o.kI = units::dimensionless::scalar_t{c.kI};
    o.kD = units::dimensionless::scalar_t{c.kD};
    o.kS = units::dimensionless::scalar_t{c.kS};
    o.kV = units::dimensionless::scalar_t{c.kV};
    o.kA = units::dimensionless::scalar_t{c.kA};
    o.kG = units::dimensionless::scalar_t{c.kG};
    o.GravityType = ctre::phoenix6::signals::GravityTypeValue{c.GravityType};
    o.StaticFeedforwardSign = ctre::phoenix6::signals::StaticFeedforwardSignValue{c.StaticFeedforwardSign};
    o.GravityArmPositionOffset = units::angle::turn_t{c.GravityArmPositionOffset};
    o.GainSchedBehavior = ctre::phoenix6::signals::GainSchedBehaviorValue{c.GainSchedBehavior};
    return o;
}

static ctre::phoenix6::configs::SoftwareLimitSwitchConfigs to_cpp(const phx_SoftwareLimitSwitchConfigs& c) {
    ctre::phoenix6::configs::SoftwareLimitSwitchConfigs o{};
    o.ForwardSoftLimitEnable = c.ForwardSoftLimitEnable != 0;
    o.ReverseSoftLimitEnable = c.ReverseSoftLimitEnable != 0;
    o.ForwardSoftLimitThreshold = units::angle::turn_t{c.ForwardSoftLimitThreshold};
    o.ReverseSoftLimitThreshold = units::angle::turn_t{c.ReverseSoftLimitThreshold};
    return o;
}

static ctre::phoenix6::configs::ToFParamsConfigs to_cpp(const phx_ToFParamsConfigs& c) {
    ctre::phoenix6::configs::ToFParamsConfigs o{};
    o.UpdateMode = ctre::phoenix6::signals::UpdateModeValue{c.UpdateMode};
    o.UpdateFrequency = units::frequency::hertz_t{c.UpdateFrequency};
    return o;
}

static ctre::phoenix6::configs::TorqueCurrentConfigs to_cpp(const phx_TorqueCurrentConfigs& c) {
    ctre::phoenix6::configs::TorqueCurrentConfigs o{};
    o.PeakForwardTorqueCurrent = units::current::ampere_t{c.PeakForwardTorqueCurrent};
    o.PeakReverseTorqueCurrent = units::current::ampere_t{c.PeakReverseTorqueCurrent};
    o.TorqueNeutralDeadband = units::current::ampere_t{c.TorqueNeutralDeadband};
    return o;
}

static ctre::phoenix6::configs::VoltageConfigs to_cpp(const phx_VoltageConfigs& c) {
    ctre::phoenix6::configs::VoltageConfigs o{};
    o.SupplyVoltageTimeConstant = units::time::second_t{c.SupplyVoltageTimeConstant};
    o.PeakForwardVoltage = units::voltage::volt_t{c.PeakForwardVoltage};
    o.PeakReverseVoltage = units::voltage::volt_t{c.PeakReverseVoltage};
    return o;
}

static ctre::phoenix6::configs::TalonFXConfiguration to_cpp(const phx_TalonFXConfiguration& c) {
    ctre::phoenix6::configs::TalonFXConfiguration o{};
    o.FutureProofConfigs = c.FutureProofConfigs != 0;
    o.MotorOutput = to_cpp(c.MotorOutput);
    o.CurrentLimits = to_cpp(c.CurrentLimits);
    o.Voltage = to_cpp(c.Voltage);
    o.TorqueCurrent = to_cpp(c.TorqueCurrent);
    o.Feedback = to_cpp(c.Feedback);
    o.DifferentialSensors = to_cpp(c.DifferentialSensors);
    o.DifferentialConstants = to_cpp(c.DifferentialConstants);
    o.OpenLoopRamps = to_cpp(c.OpenLoopRamps);
    o.ClosedLoopRamps = to_cpp(c.ClosedLoopRamps);
    o.HardwareLimitSwitch = to_cpp(c.HardwareLimitSwitch);
    o.Audio = to_cpp(c.Audio);
    o.SoftwareLimitSwitch = to_cpp(c.SoftwareLimitSwitch);
    o.MotionMagic = to_cpp(c.MotionMagic);
    o.CustomParams = to_cpp(c.CustomParams);
    o.ClosedLoopGeneral = to_cpp(c.ClosedLoopGeneral);
    o.Slot0 = to_cpp(c.Slot0);
    o.Slot1 = to_cpp(c.Slot1);
    o.Slot2 = to_cpp(c.Slot2);
    return o;
}

static ctre::phoenix6::configs::CANcoderConfiguration to_cpp(const phx_CANcoderConfiguration& c) {
    ctre::phoenix6::configs::CANcoderConfiguration o{};
    o.FutureProofConfigs = c.FutureProofConfigs != 0;
    o.MagnetSensor = to_cpp(c.MagnetSensor);
    o.CustomParams = to_cpp(c.CustomParams);
    return o;
}

static ctre::phoenix6::configs::CANrangeConfiguration to_cpp(const phx_CANrangeConfiguration& c) {
    ctre::phoenix6::configs::CANrangeConfiguration o{};
    o.FutureProofConfigs = c.FutureProofConfigs != 0;
    o.CustomParams = to_cpp(c.CustomParams);
    o.ToFParams = to_cpp(c.ToFParams);
    o.ProximityParams = to_cpp(c.ProximityParams);
    o.FovParams = to_cpp(c.FovParams);
    return o;
}

static ctre::phoenix6::configs::Pigeon2Configuration to_cpp(const phx_Pigeon2Configuration& c) {
    ctre::phoenix6::configs::Pigeon2Configuration o{};
    o.FutureProofConfigs = c.FutureProofConfigs != 0;
    o.MountPose = to_cpp(c.MountPose);
    o.GyroTrim = to_cpp(c.GyroTrim);
    o.Pigeon2Features = to_cpp(c.Pigeon2Features);
    o.CustomParams = to_cpp(c.CustomParams);
    return o;
}

static ctre::phoenix6::controls::CoastOut to_cpp(const phx_CoastOut& c) {
    ctre::phoenix6::controls::CoastOut o{};
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DifferentialDutyCycle to_cpp(const phx_DifferentialDutyCycle& c) {
    ctre::phoenix6::controls::DifferentialDutyCycle o{units::dimensionless::scalar_t{c.AverageOutput}, units::angle::turn_t{c.DifferentialPosition}};
    o.EnableFOC = c.EnableFOC != 0;
    o.DifferentialSlot = c.DifferentialSlot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DifferentialFollower to_cpp(const phx_DifferentialFollower& c) {
    ctre::phoenix6::controls::DifferentialFollower o{c.LeaderID, ctre::phoenix6::signals::MotorAlignmentValue{c.MotorAlignment}};
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DifferentialMotionMagicDutyCycle to_cpp(const phx_DifferentialMotionMagicDutyCycle& c) {
    ctre::phoenix6::controls::DifferentialMotionMagicDutyCycle o{units::angle::turn_t{c.AveragePosition}, units::angle::turn_t{c.DifferentialPosition}};
    o.EnableFOC = c.EnableFOC != 0;
    o.AverageSlot = c.AverageSlot;
    o.DifferentialSlot = c.DifferentialSlot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DifferentialMotionMagicExpoDutyCycle to_cpp(const phx_DifferentialMotionMagicExpoDutyCycle& c) {
    ctre::phoenix6::controls::DifferentialMotionMagicExpoDutyCycle o{units::angle::turn_t{c.AveragePosition}, units::angle::turn_t{c.DifferentialPosition}};
    o.EnableFOC = c.EnableFOC != 0;
    o.AverageSlot = c.AverageSlot;
    o.DifferentialSlot = c.DifferentialSlot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DifferentialMotionMagicExpoVoltage to_cpp(const phx_DifferentialMotionMagicExpoVoltage& c) {
    ctre::phoenix6::controls::DifferentialMotionMagicExpoVoltage o{units::angle::turn_t{c.AveragePosition}, units::angle::turn_t{c.DifferentialPosition}};
    o.EnableFOC = c.EnableFOC != 0;
    o.AverageSlot = c.AverageSlot;
    o.DifferentialSlot = c.DifferentialSlot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DifferentialMotionMagicVelocityDutyCycle to_cpp(const PhoenixDifferentialMotionMagicVelocityDutyCycle& c) {
    ctre::phoenix6::controls::DifferentialMotionMagicVelocityDutyCycle o{units::angular_velocity::turns_per_second_t{c.AverageVelocity}, units::angle::turn_t{c.DifferentialPosition}};
    o.EnableFOC = c.EnableFOC != 0;
    o.AverageSlot = c.AverageSlot;
    o.DifferentialSlot = c.DifferentialSlot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DifferentialMotionMagicVelocityVoltage to_cpp(const phx_DifferentialMotionMagicVelocityVoltage& c) {
    ctre::phoenix6::controls::DifferentialMotionMagicVelocityVoltage o{units::angular_velocity::turns_per_second_t{c.AverageVelocity}, units::angle::turn_t{c.DifferentialPosition}};
    o.EnableFOC = c.EnableFOC != 0;
    o.AverageSlot = c.AverageSlot;
    o.DifferentialSlot = c.DifferentialSlot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DifferentialMotionMagicVoltage to_cpp(const phx_DifferentialMotionMagicVoltage& c) {
    ctre::phoenix6::controls::DifferentialMotionMagicVoltage o{units::angle::turn_t{c.AveragePosition}, units::angle::turn_t{c.DifferentialPosition}};
    o.EnableFOC = c.EnableFOC != 0;
    o.AverageSlot = c.AverageSlot;
    o.DifferentialSlot = c.DifferentialSlot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DifferentialPositionDutyCycle to_cpp(const phx_DifferentialPositionDutyCycle& c) {
    ctre::phoenix6::controls::DifferentialPositionDutyCycle o{units::angle::turn_t{c.AveragePosition}, units::angle::turn_t{c.DifferentialPosition}};
    o.EnableFOC = c.EnableFOC != 0;
    o.AverageSlot = c.AverageSlot;
    o.DifferentialSlot = c.DifferentialSlot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DifferentialPositionVoltage to_cpp(const phx_DifferentialPositionVoltage& c) {
    ctre::phoenix6::controls::DifferentialPositionVoltage o{units::angle::turn_t{c.AveragePosition}, units::angle::turn_t{c.DifferentialPosition}};
    o.EnableFOC = c.EnableFOC != 0;
    o.AverageSlot = c.AverageSlot;
    o.DifferentialSlot = c.DifferentialSlot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DifferentialStrictFollower to_cpp(const phx_DifferentialStrictFollower& c) {
    ctre::phoenix6::controls::DifferentialStrictFollower o{c.LeaderID};
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DifferentialVelocityDutyCycle to_cpp(const phx_DifferentialVelocityDutyCycle& c) {
    ctre::phoenix6::controls::DifferentialVelocityDutyCycle o{units::angular_velocity::turns_per_second_t{c.AverageVelocity}, units::angle::turn_t{c.DifferentialPosition}};
    o.EnableFOC = c.EnableFOC != 0;
    o.AverageSlot = c.AverageSlot;
    o.DifferentialSlot = c.DifferentialSlot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DifferentialVelocityVoltage to_cpp(const phx_DifferentialVelocityVoltage& c) {
    ctre::phoenix6::controls::DifferentialVelocityVoltage o{units::angular_velocity::turns_per_second_t{c.AverageVelocity}, units::angle::turn_t{c.DifferentialPosition}};
    o.EnableFOC = c.EnableFOC != 0;
    o.AverageSlot = c.AverageSlot;
    o.DifferentialSlot = c.DifferentialSlot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DifferentialVoltage to_cpp(const phx_DifferentialVoltage& c) {
    ctre::phoenix6::controls::DifferentialVoltage o{units::voltage::volt_t{c.AverageOutput}, units::angle::turn_t{c.DifferentialPosition}};
    o.EnableFOC = c.EnableFOC != 0;
    o.DifferentialSlot = c.DifferentialSlot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DutyCycleOut to_cpp(const phx_DutyCycleOut& c) {
    ctre::phoenix6::controls::DutyCycleOut o{units::dimensionless::scalar_t{c.Output}};
    o.EnableFOC = c.EnableFOC != 0;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DynamicMotionMagicDutyCycle to_cpp(const phx_DynamicMotionMagicDutyCycle& c) {
    ctre::phoenix6::controls::DynamicMotionMagicDutyCycle o{units::angle::turn_t{c.Position}, units::angular_velocity::turns_per_second_t{c.Velocity}, units::angular_acceleration::turns_per_second_squared_t{c.Acceleration}};
    o.Jerk = units::angular_jerk::turns_per_second_cubed_t{c.Jerk};
    o.EnableFOC = c.EnableFOC != 0;
    o.FeedForward = units::dimensionless::scalar_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DynamicMotionMagicExpoDutyCycle to_cpp(const phx_DynamicMotionMagicExpoDutyCycle& c) {
    ctre::phoenix6::controls::DynamicMotionMagicExpoDutyCycle o{units::angle::turn_t{c.Position}, ctre::unit::volts_per_turn_per_second_t{c.kV}, ctre::unit::volts_per_turn_per_second_squared_t{c.kA}};
    o.Velocity = units::angular_velocity::turns_per_second_t{c.Velocity};
    o.EnableFOC = c.EnableFOC != 0;
    o.FeedForward = units::dimensionless::scalar_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DynamicMotionMagicExpoTorqueCurrentFOC to_cpp(const phx_DynamicMotionMagicExpoTorqueCurrentFOC& c) {
    ctre::phoenix6::controls::DynamicMotionMagicExpoTorqueCurrentFOC o{units::angle::turn_t{c.Position}, ctre::unit::volts_per_turn_per_second_t{c.kV}, ctre::unit::volts_per_turn_per_second_squared_t{c.kA}};
    o.Velocity = units::angular_velocity::turns_per_second_t{c.Velocity};
    o.FeedForward = units::current::ampere_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideCoastDurNeutral = c.OverrideCoastDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DynamicMotionMagicExpoVoltage to_cpp(const phx_DynamicMotionMagicExpoVoltage& c) {
    ctre::phoenix6::controls::DynamicMotionMagicExpoVoltage o{units::angle::turn_t{c.Position}, ctre::unit::volts_per_turn_per_second_t{c.kV}, ctre::unit::volts_per_turn_per_second_squared_t{c.kA}};
    o.Velocity = units::angular_velocity::turns_per_second_t{c.Velocity};
    o.EnableFOC = c.EnableFOC != 0;
    o.FeedForward = units::voltage::volt_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DynamicMotionMagicTorqueCurrentFOC to_cpp(const phx_DynamicMotionMagicTorqueCurrentFOC& c) {
    ctre::phoenix6::controls::DynamicMotionMagicTorqueCurrentFOC o{units::angle::turn_t{c.Position}, units::angular_velocity::turns_per_second_t{c.Velocity}, units::angular_acceleration::turns_per_second_squared_t{c.Acceleration}};
    o.Jerk = units::angular_jerk::turns_per_second_cubed_t{c.Jerk};
    o.FeedForward = units::current::ampere_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideCoastDurNeutral = c.OverrideCoastDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::DynamicMotionMagicVoltage to_cpp(const phx_DynamicMotionMagicVoltage& c) {
    ctre::phoenix6::controls::DynamicMotionMagicVoltage o{units::angle::turn_t{c.Position}, units::angular_velocity::turns_per_second_t{c.Velocity}, units::angular_acceleration::turns_per_second_squared_t{c.Acceleration}};
    o.Jerk = units::angular_jerk::turns_per_second_cubed_t{c.Jerk};
    o.EnableFOC = c.EnableFOC != 0;
    o.FeedForward = units::voltage::volt_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::Follower to_cpp(const phx_Follower& c) {
    ctre::phoenix6::controls::Follower o{c.LeaderID, ctre::phoenix6::signals::MotorAlignmentValue{c.MotorAlignment}};
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::MotionMagicDutyCycle to_cpp(const phx_MotionMagicDutyCycle& c) {
    ctre::phoenix6::controls::MotionMagicDutyCycle o{units::angle::turn_t{c.Position}};
    o.EnableFOC = c.EnableFOC != 0;
    o.FeedForward = units::dimensionless::scalar_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::MotionMagicExpoDutyCycle to_cpp(const phx_MotionMagicExpoDutyCycle& c) {
    ctre::phoenix6::controls::MotionMagicExpoDutyCycle o{units::angle::turn_t{c.Position}};
    o.EnableFOC = c.EnableFOC != 0;
    o.FeedForward = units::dimensionless::scalar_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::MotionMagicExpoTorqueCurrentFOC to_cpp(const phx_MotionMagicExpoTorqueCurrentFOC& c) {
    ctre::phoenix6::controls::MotionMagicExpoTorqueCurrentFOC o{units::angle::turn_t{c.Position}};
    o.FeedForward = units::current::ampere_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideCoastDurNeutral = c.OverrideCoastDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::MotionMagicExpoVoltage to_cpp(const phx_MotionMagicExpoVoltage& c) {
    ctre::phoenix6::controls::MotionMagicExpoVoltage o{units::angle::turn_t{c.Position}};
    o.EnableFOC = c.EnableFOC != 0;
    o.FeedForward = units::voltage::volt_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::MotionMagicTorqueCurrentFOC to_cpp(const phx_MotionMagicTorqueCurrentFOC& c) {
    ctre::phoenix6::controls::MotionMagicTorqueCurrentFOC o{units::angle::turn_t{c.Position}};
    o.FeedForward = units::current::ampere_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideCoastDurNeutral = c.OverrideCoastDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::MotionMagicVelocityDutyCycle to_cpp(const phx_MotionMagicVelocityDutyCycle& c) {
    ctre::phoenix6::controls::MotionMagicVelocityDutyCycle o{units::angular_velocity::turns_per_second_t{c.Velocity}};
    o.Acceleration = units::angular_acceleration::turns_per_second_squared_t{c.Acceleration};
    o.EnableFOC = c.EnableFOC != 0;
    o.FeedForward = units::dimensionless::scalar_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::MotionMagicVelocityTorqueCurrentFOC to_cpp(const phx_MotionMagicVelocityTorqueCurrentFOC& c) {
    ctre::phoenix6::controls::MotionMagicVelocityTorqueCurrentFOC o{units::angular_velocity::turns_per_second_t{c.Velocity}};
    o.Acceleration = units::angular_acceleration::turns_per_second_squared_t{c.Acceleration};
    o.FeedForward = units::current::ampere_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideCoastDurNeutral = c.OverrideCoastDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::MotionMagicVelocityVoltage to_cpp(const phx_MotionMagicVelocityVoltage& c) {
    ctre::phoenix6::controls::MotionMagicVelocityVoltage o{units::angular_velocity::turns_per_second_t{c.Velocity}};
    o.Acceleration = units::angular_acceleration::turns_per_second_squared_t{c.Acceleration};
    o.EnableFOC = c.EnableFOC != 0;
    o.FeedForward = units::voltage::volt_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::MotionMagicVoltage to_cpp(const phx_MotionMagicVoltage& c) {
    ctre::phoenix6::controls::MotionMagicVoltage o{units::angle::turn_t{c.Position}};
    o.EnableFOC = c.EnableFOC != 0;
    o.FeedForward = units::voltage::volt_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::MusicTone to_cpp(const phx_MusicTone& c) {
    ctre::phoenix6::controls::MusicTone o{units::frequency::hertz_t{c.AudioFrequency}};
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::NeutralOut to_cpp(const phx_NeutralOut& c) {
    ctre::phoenix6::controls::NeutralOut o{};
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::PositionDutyCycle to_cpp(const phx_PositionDutyCycle& c) {
    ctre::phoenix6::controls::PositionDutyCycle o{units::angle::turn_t{c.Position}};
    o.Velocity = units::angular_velocity::turns_per_second_t{c.Velocity};
    o.EnableFOC = c.EnableFOC != 0;
    o.FeedForward = units::dimensionless::scalar_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::PositionTorqueCurrentFOC to_cpp(const phx_PositionTorqueCurrentFOC& c) {
    ctre::phoenix6::controls::PositionTorqueCurrentFOC o{units::angle::turn_t{c.Position}};
    o.Velocity = units::angular_velocity::turns_per_second_t{c.Velocity};
    o.FeedForward = units::current::ampere_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideCoastDurNeutral = c.OverrideCoastDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::PositionVoltage to_cpp(const phx_PositionVoltage& c) {
    ctre::phoenix6::controls::PositionVoltage o{units::angle::turn_t{c.Position}};
    o.Velocity = units::angular_velocity::turns_per_second_t{c.Velocity};
    o.EnableFOC = c.EnableFOC != 0;
    o.FeedForward = units::voltage::volt_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::StaticBrake to_cpp(const phx_StaticBrake& c) {
    ctre::phoenix6::controls::StaticBrake o{};
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::StrictFollower to_cpp(const phx_StrictFollower& c) {
    ctre::phoenix6::controls::StrictFollower o{c.LeaderID};
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::TorqueCurrentFOC to_cpp(const phx_TorqueCurrentFOC& c) {
    ctre::phoenix6::controls::TorqueCurrentFOC o{units::current::ampere_t{c.Output}};
    o.MaxAbsDutyCycle = units::dimensionless::scalar_t{c.MaxAbsDutyCycle};
    o.Deadband = units::current::ampere_t{c.Deadband};
    o.OverrideCoastDurNeutral = c.OverrideCoastDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::VelocityDutyCycle to_cpp(const phx_VelocityDutyCycle& c) {
    ctre::phoenix6::controls::VelocityDutyCycle o{units::angular_velocity::turns_per_second_t{c.Velocity}};
    o.Acceleration = units::angular_acceleration::turns_per_second_squared_t{c.Acceleration};
    o.EnableFOC = c.EnableFOC != 0;
    o.FeedForward = units::dimensionless::scalar_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::VelocityTorqueCurrentFOC to_cpp(const phx_VelocityTorqueCurrentFOC& c) {
    ctre::phoenix6::controls::VelocityTorqueCurrentFOC o{units::angular_velocity::turns_per_second_t{c.Velocity}};
    o.Acceleration = units::angular_acceleration::turns_per_second_squared_t{c.Acceleration};
    o.FeedForward = units::current::ampere_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideCoastDurNeutral = c.OverrideCoastDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::VelocityVoltage to_cpp(const phx_VelocityVoltage& c) {
    ctre::phoenix6::controls::VelocityVoltage o{units::angular_velocity::turns_per_second_t{c.Velocity}};
    o.Acceleration = units::angular_acceleration::turns_per_second_squared_t{c.Acceleration};
    o.EnableFOC = c.EnableFOC != 0;
    o.FeedForward = units::voltage::volt_t{c.FeedForward};
    o.Slot = c.Slot;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix6::controls::VoltageOut to_cpp(const phx_VoltageOut& c) {
    ctre::phoenix6::controls::VoltageOut o{units::voltage::volt_t{c.Output}};
    o.EnableFOC = c.EnableFOC != 0;
    o.OverrideBrakeDurNeutral = c.OverrideBrakeDurNeutral != 0;
    o.LimitForwardMotion = c.LimitForwardMotion != 0;
    o.LimitReverseMotion = c.LimitReverseMotion != 0;
    o.IgnoreHardwareLimits = c.IgnoreHardwareLimits != 0;
    o.IgnoreSoftwareLimits = c.IgnoreSoftwareLimits != 0;
    o.UseTimesync = c.UseTimesync != 0;
    o.UpdateFreqHz = units::frequency::hertz_t{c.UpdateFreqHz};
    (void)c;
    return o;
}

static ctre::phoenix::StatusCode set_control(ctre::phoenix6::hardware::TalonFX& t, int32_t kind, const void* req) {
    switch (kind) {
        case PHX_EmptyControl: return t.SetControl(ctre::phoenix6::controls::EmptyControl{});
        case PHX_CoastOut: return t.SetControl(to_cpp(*static_cast<const phx_CoastOut*>(req)));
        case PHX_DifferentialDutyCycle: return t.SetControl(to_cpp(*static_cast<const phx_DifferentialDutyCycle*>(req)));
        case PHX_DifferentialFollower: return t.SetControl(to_cpp(*static_cast<const phx_DifferentialFollower*>(req)));
        case PHX_DifferentialMotionMagicDutyCycle: return t.SetControl(to_cpp(*static_cast<const phx_DifferentialMotionMagicDutyCycle*>(req)));
        case PHX_DifferentialMotionMagicExpoDutyCycle: return t.SetControl(to_cpp(*static_cast<const phx_DifferentialMotionMagicExpoDutyCycle*>(req)));
        case PHX_DifferentialMotionMagicExpoVoltage: return t.SetControl(to_cpp(*static_cast<const phx_DifferentialMotionMagicExpoVoltage*>(req)));
        case PHX_DifferentialMotionMagicVelocityDutyCycle: return t.SetControl(to_cpp(*static_cast<const PhoenixDifferentialMotionMagicVelocityDutyCycle*>(req)));
        case PHX_DifferentialMotionMagicVelocityVoltage: return t.SetControl(to_cpp(*static_cast<const phx_DifferentialMotionMagicVelocityVoltage*>(req)));
        case PHX_DifferentialMotionMagicVoltage: return t.SetControl(to_cpp(*static_cast<const phx_DifferentialMotionMagicVoltage*>(req)));
        case PHX_DifferentialPositionDutyCycle: return t.SetControl(to_cpp(*static_cast<const phx_DifferentialPositionDutyCycle*>(req)));
        case PHX_DifferentialPositionVoltage: return t.SetControl(to_cpp(*static_cast<const phx_DifferentialPositionVoltage*>(req)));
        case PHX_DifferentialStrictFollower: return t.SetControl(to_cpp(*static_cast<const phx_DifferentialStrictFollower*>(req)));
        case PHX_DifferentialVelocityDutyCycle: return t.SetControl(to_cpp(*static_cast<const phx_DifferentialVelocityDutyCycle*>(req)));
        case PHX_DifferentialVelocityVoltage: return t.SetControl(to_cpp(*static_cast<const phx_DifferentialVelocityVoltage*>(req)));
        case PHX_DifferentialVoltage: return t.SetControl(to_cpp(*static_cast<const phx_DifferentialVoltage*>(req)));
        case PHX_DutyCycleOut: return t.SetControl(to_cpp(*static_cast<const phx_DutyCycleOut*>(req)));
        case PHX_DynamicMotionMagicDutyCycle: return t.SetControl(to_cpp(*static_cast<const phx_DynamicMotionMagicDutyCycle*>(req)));
        case PHX_DynamicMotionMagicExpoDutyCycle: return t.SetControl(to_cpp(*static_cast<const phx_DynamicMotionMagicExpoDutyCycle*>(req)));
        case PHX_DynamicMotionMagicExpoTorqueCurrentFOC: return t.SetControl(to_cpp(*static_cast<const phx_DynamicMotionMagicExpoTorqueCurrentFOC*>(req)));
        case PHX_DynamicMotionMagicExpoVoltage: return t.SetControl(to_cpp(*static_cast<const phx_DynamicMotionMagicExpoVoltage*>(req)));
        case PHX_DynamicMotionMagicTorqueCurrentFOC: return t.SetControl(to_cpp(*static_cast<const phx_DynamicMotionMagicTorqueCurrentFOC*>(req)));
        case PHX_DynamicMotionMagicVoltage: return t.SetControl(to_cpp(*static_cast<const phx_DynamicMotionMagicVoltage*>(req)));
        case PHX_Follower: return t.SetControl(to_cpp(*static_cast<const phx_Follower*>(req)));
        case PHX_MotionMagicDutyCycle: return t.SetControl(to_cpp(*static_cast<const phx_MotionMagicDutyCycle*>(req)));
        case PHX_MotionMagicExpoDutyCycle: return t.SetControl(to_cpp(*static_cast<const phx_MotionMagicExpoDutyCycle*>(req)));
        case PHX_MotionMagicExpoTorqueCurrentFOC: return t.SetControl(to_cpp(*static_cast<const phx_MotionMagicExpoTorqueCurrentFOC*>(req)));
        case PHX_MotionMagicExpoVoltage: return t.SetControl(to_cpp(*static_cast<const phx_MotionMagicExpoVoltage*>(req)));
        case PHX_MotionMagicTorqueCurrentFOC: return t.SetControl(to_cpp(*static_cast<const phx_MotionMagicTorqueCurrentFOC*>(req)));
        case PHX_MotionMagicVelocityDutyCycle: return t.SetControl(to_cpp(*static_cast<const phx_MotionMagicVelocityDutyCycle*>(req)));
        case PHX_MotionMagicVelocityTorqueCurrentFOC: return t.SetControl(to_cpp(*static_cast<const phx_MotionMagicVelocityTorqueCurrentFOC*>(req)));
        case PHX_MotionMagicVelocityVoltage: return t.SetControl(to_cpp(*static_cast<const phx_MotionMagicVelocityVoltage*>(req)));
        case PHX_MotionMagicVoltage: return t.SetControl(to_cpp(*static_cast<const phx_MotionMagicVoltage*>(req)));
        case PHX_MusicTone: return t.SetControl(to_cpp(*static_cast<const phx_MusicTone*>(req)));
        case PHX_NeutralOut: return t.SetControl(to_cpp(*static_cast<const phx_NeutralOut*>(req)));
        case PHX_PositionDutyCycle: return t.SetControl(to_cpp(*static_cast<const phx_PositionDutyCycle*>(req)));
        case PHX_PositionTorqueCurrentFOC: return t.SetControl(to_cpp(*static_cast<const phx_PositionTorqueCurrentFOC*>(req)));
        case PHX_PositionVoltage: return t.SetControl(to_cpp(*static_cast<const phx_PositionVoltage*>(req)));
        case PHX_StaticBrake: return t.SetControl(to_cpp(*static_cast<const phx_StaticBrake*>(req)));
        case PHX_StrictFollower: return t.SetControl(to_cpp(*static_cast<const phx_StrictFollower*>(req)));
        case PHX_TorqueCurrentFOC: return t.SetControl(to_cpp(*static_cast<const phx_TorqueCurrentFOC*>(req)));
        case PHX_VelocityDutyCycle: return t.SetControl(to_cpp(*static_cast<const phx_VelocityDutyCycle*>(req)));
        case PHX_VelocityTorqueCurrentFOC: return t.SetControl(to_cpp(*static_cast<const phx_VelocityTorqueCurrentFOC*>(req)));
        case PHX_VelocityVoltage: return t.SetControl(to_cpp(*static_cast<const phx_VelocityVoltage*>(req)));
        case PHX_VoltageOut: return t.SetControl(to_cpp(*static_cast<const phx_VoltageOut*>(req)));
        default: return ctre::phoenix::StatusCode::InvalidParamValue;
    }
}

// @generated: apply a flattened config of a given kind to a device.

enum phx_ConfigKind {
    PHX_CFG_AudioConfigs = 0,
    PHX_CFG_ClosedLoopGeneralConfigs = 1,
    PHX_CFG_ClosedLoopRampsConfigs = 2,
    PHX_CFG_CurrentLimitsConfigs = 3,
    PHX_CFG_CustomParamsConfigs = 4,
    PHX_CFG_DifferentialConstantsConfigs = 5,
    PHX_CFG_DifferentialSensorsConfigs = 6,
    PHX_CFG_FeedbackConfigs = 7,
    PHX_CFG_FovParamsConfigs = 8,
    PHX_CFG_GyroTrimConfigs = 9,
    PHX_CFG_HardwareLimitSwitchConfigs = 10,
    PHX_CFG_MagnetSensorConfigs = 11,
    PHX_CFG_MotionMagicConfigs = 12,
    PHX_CFG_MotorOutputConfigs = 13,
    PHX_CFG_MountPoseConfigs = 14,
    PHX_CFG_OpenLoopRampsConfigs = 15,
    PHX_CFG_Pigeon2FeaturesConfigs = 16,
    PHX_CFG_ProximityParamsConfigs = 17,
    PHX_CFG_Slot0Configs = 18,
    PHX_CFG_Slot1Configs = 19,
    PHX_CFG_Slot2Configs = 20,
    PHX_CFG_SoftwareLimitSwitchConfigs = 21,
    PHX_CFG_ToFParamsConfigs = 22,
    PHX_CFG_TorqueCurrentConfigs = 23,
    PHX_CFG_VoltageConfigs = 24,
    PHX_CFG_TalonFXConfiguration = 25,
    PHX_CFG_CANcoderConfiguration = 26,
    PHX_CFG_CANrangeConfiguration = 27,
    PHX_CFG_Pigeon2Configuration = 28,
};

static int32_t apply_config(int32_t device_kind, void* device, int32_t kind, const void* cfg, double timeout) {
    const units::time::second_t t{timeout};
    switch (device_kind) {
    case 0: {
        auto& d = *static_cast<ctre::phoenix6::hardware::TalonFX*>(device);
        switch (kind) {
        case PHX_CFG_TalonFXConfiguration: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_TalonFXConfiguration*>(cfg)), t);
        case PHX_CFG_MotorOutputConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_MotorOutputConfigs*>(cfg)), t);
        case PHX_CFG_CurrentLimitsConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_CurrentLimitsConfigs*>(cfg)), t);
        case PHX_CFG_VoltageConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_VoltageConfigs*>(cfg)), t);
        case PHX_CFG_TorqueCurrentConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_TorqueCurrentConfigs*>(cfg)), t);
        case PHX_CFG_FeedbackConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_FeedbackConfigs*>(cfg)), t);
        case PHX_CFG_DifferentialSensorsConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_DifferentialSensorsConfigs*>(cfg)), t);
        case PHX_CFG_DifferentialConstantsConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_DifferentialConstantsConfigs*>(cfg)), t);
        case PHX_CFG_OpenLoopRampsConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_OpenLoopRampsConfigs*>(cfg)), t);
        case PHX_CFG_ClosedLoopRampsConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_ClosedLoopRampsConfigs*>(cfg)), t);
        case PHX_CFG_HardwareLimitSwitchConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_HardwareLimitSwitchConfigs*>(cfg)), t);
        case PHX_CFG_AudioConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_AudioConfigs*>(cfg)), t);
        case PHX_CFG_SoftwareLimitSwitchConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_SoftwareLimitSwitchConfigs*>(cfg)), t);
        case PHX_CFG_MotionMagicConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_MotionMagicConfigs*>(cfg)), t);
        case PHX_CFG_CustomParamsConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_CustomParamsConfigs*>(cfg)), t);
        case PHX_CFG_ClosedLoopGeneralConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_ClosedLoopGeneralConfigs*>(cfg)), t);
        case PHX_CFG_Slot0Configs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_Slot0Configs*>(cfg)), t);
        case PHX_CFG_Slot1Configs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_Slot1Configs*>(cfg)), t);
        case PHX_CFG_Slot2Configs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_Slot2Configs*>(cfg)), t);
        default: return ctre::phoenix::StatusCode::InvalidParamValue;
        }
    }
    case 1: {
        auto& d = *static_cast<ctre::phoenix6::hardware::CANcoder*>(device);
        switch (kind) {
        case PHX_CFG_CANcoderConfiguration: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_CANcoderConfiguration*>(cfg)), t);
        case PHX_CFG_MagnetSensorConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_MagnetSensorConfigs*>(cfg)), t);
        case PHX_CFG_CustomParamsConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_CustomParamsConfigs*>(cfg)), t);
        default: return ctre::phoenix::StatusCode::InvalidParamValue;
        }
    }
    case 2: {
        auto& d = *static_cast<ctre::phoenix6::hardware::CANrange*>(device);
        switch (kind) {
        case PHX_CFG_CANrangeConfiguration: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_CANrangeConfiguration*>(cfg)), t);
        case PHX_CFG_CustomParamsConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_CustomParamsConfigs*>(cfg)), t);
        case PHX_CFG_ToFParamsConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_ToFParamsConfigs*>(cfg)), t);
        case PHX_CFG_ProximityParamsConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_ProximityParamsConfigs*>(cfg)), t);
        case PHX_CFG_FovParamsConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_FovParamsConfigs*>(cfg)), t);
        default: return ctre::phoenix::StatusCode::InvalidParamValue;
        }
    }
    case 3: {
        auto& d = *static_cast<ctre::phoenix6::hardware::Pigeon2*>(device);
        switch (kind) {
        case PHX_CFG_Pigeon2Configuration: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_Pigeon2Configuration*>(cfg)), t);
        case PHX_CFG_MountPoseConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_MountPoseConfigs*>(cfg)), t);
        case PHX_CFG_GyroTrimConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_GyroTrimConfigs*>(cfg)), t);
        case PHX_CFG_Pigeon2FeaturesConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_Pigeon2FeaturesConfigs*>(cfg)), t);
        case PHX_CFG_CustomParamsConfigs: return d.GetConfigurator().Apply(to_cpp(*static_cast<const phx_CustomParamsConfigs*>(cfg)), t);
        default: return ctre::phoenix::StatusCode::InvalidParamValue;
        }
    }
    default: return ctre::phoenix::StatusCode::InvalidParamValue;
    }
}

// @generated: signal index -> the device's StatusSignal (same order as the Rust getters).

static ctre::phoenix6::BaseStatusSignal* signal_of(ctre::phoenix6::hardware::TalonFX& d, int32_t index) {
    switch (index) {
        case 0: return &d.GetVersionMajor(false);
        case 1: return &d.GetVersionMinor(false);
        case 2: return &d.GetVersionBugfix(false);
        case 3: return &d.GetVersionBuild(false);
        case 4: return &d.GetVersion(false);
        case 5: return &d.GetFaultField(false);
        case 6: return &d.GetStickyFaultField(false);
        case 7: return &d.GetMotorVoltage(false);
        case 8: return &d.GetForwardLimit(false);
        case 9: return &d.GetReverseLimit(false);
        case 10: return &d.GetAppliedRotorPolarity(false);
        case 11: return &d.GetDutyCycle(false);
        case 12: return &d.GetTorqueCurrent(false);
        case 13: return &d.GetStatorCurrent(false);
        case 14: return &d.GetSupplyCurrent(false);
        case 15: return &d.GetSupplyVoltage(false);
        case 16: return &d.GetDeviceTemp(false);
        case 17: return &d.GetProcessorTemp(false);
        case 18: return &d.GetRotorVelocity(false);
        case 19: return &d.GetRotorPosition(false);
        case 20: return &d.GetVelocity(false);
        case 21: return &d.GetPosition(false);
        case 22: return &d.GetAcceleration(false);
        case 23: return &d.GetControlMode(false);
        case 24: return &d.GetMotionMagicAtTarget(false);
        case 25: return &d.GetMotionMagicIsRunning(false);
        case 26: return &d.GetRobotEnable(false);
        case 27: return &d.GetDeviceEnable(false);
        case 28: return &d.GetClosedLoopSlot(false);
        case 29: return &d.GetMotorOutputStatus(false);
        case 30: return &d.GetDifferentialControlMode(false);
        case 31: return &d.GetDifferentialAverageVelocity(false);
        case 32: return &d.GetDifferentialAveragePosition(false);
        case 33: return &d.GetDifferentialDifferenceVelocity(false);
        case 34: return &d.GetDifferentialDifferencePosition(false);
        case 35: return &d.GetDifferentialClosedLoopSlot(false);
        case 36: return &d.GetMotorKT(false);
        case 37: return &d.GetMotorKV(false);
        case 38: return &d.GetMotorStallCurrent(false);
        case 39: return &d.GetBridgeOutput(false);
        case 40: return &d.GetIsProLicensed(false);
        case 41: return &d.GetAncillaryDeviceTemp(false);
        case 42: return &d.GetConnectedMotor(false);
        case 43: return &d.GetFault_Hardware(false);
        case 44: return &d.GetStickyFault_Hardware(false);
        case 45: return &d.GetFault_ProcTemp(false);
        case 46: return &d.GetStickyFault_ProcTemp(false);
        case 47: return &d.GetFault_DeviceTemp(false);
        case 48: return &d.GetStickyFault_DeviceTemp(false);
        case 49: return &d.GetFault_Undervoltage(false);
        case 50: return &d.GetStickyFault_Undervoltage(false);
        case 51: return &d.GetFault_BootDuringEnable(false);
        case 52: return &d.GetStickyFault_BootDuringEnable(false);
        case 53: return &d.GetFault_UnlicensedFeatureInUse(false);
        case 54: return &d.GetStickyFault_UnlicensedFeatureInUse(false);
        case 55: return &d.GetFault_BridgeBrownout(false);
        case 56: return &d.GetStickyFault_BridgeBrownout(false);
        case 57: return &d.GetFault_RemoteSensorReset(false);
        case 58: return &d.GetStickyFault_RemoteSensorReset(false);
        case 59: return &d.GetFault_MissingDifferentialFX(false);
        case 60: return &d.GetStickyFault_MissingDifferentialFX(false);
        case 61: return &d.GetFault_RemoteSensorPosOverflow(false);
        case 62: return &d.GetStickyFault_RemoteSensorPosOverflow(false);
        case 63: return &d.GetFault_OverSupplyV(false);
        case 64: return &d.GetStickyFault_OverSupplyV(false);
        case 65: return &d.GetFault_UnstableSupplyV(false);
        case 66: return &d.GetStickyFault_UnstableSupplyV(false);
        case 67: return &d.GetFault_ReverseHardLimit(false);
        case 68: return &d.GetStickyFault_ReverseHardLimit(false);
        case 69: return &d.GetFault_ForwardHardLimit(false);
        case 70: return &d.GetStickyFault_ForwardHardLimit(false);
        case 71: return &d.GetFault_ReverseSoftLimit(false);
        case 72: return &d.GetStickyFault_ReverseSoftLimit(false);
        case 73: return &d.GetFault_ForwardSoftLimit(false);
        case 74: return &d.GetStickyFault_ForwardSoftLimit(false);
        case 75: return &d.GetFault_MissingSoftLimitRemote(false);
        case 76: return &d.GetStickyFault_MissingSoftLimitRemote(false);
        case 77: return &d.GetFault_MissingHardLimitRemote(false);
        case 78: return &d.GetStickyFault_MissingHardLimitRemote(false);
        case 79: return &d.GetFault_RemoteSensorDataInvalid(false);
        case 80: return &d.GetStickyFault_RemoteSensorDataInvalid(false);
        case 81: return &d.GetFault_FusedSensorOutOfSync(false);
        case 82: return &d.GetStickyFault_FusedSensorOutOfSync(false);
        case 83: return &d.GetFault_StatorCurrLimit(false);
        case 84: return &d.GetStickyFault_StatorCurrLimit(false);
        case 85: return &d.GetFault_SupplyCurrLimit(false);
        case 86: return &d.GetStickyFault_SupplyCurrLimit(false);
        case 87: return &d.GetFault_UsingFusedCANcoderWhileUnlicensed(false);
        case 88: return &d.GetStickyFault_UsingFusedCANcoderWhileUnlicensed(false);
        case 89: return &d.GetFault_StaticBrakeDisabled(false);
        case 90: return &d.GetStickyFault_StaticBrakeDisabled(false);
        case 91: return &d.GetFault_RotorFault1(false);
        case 92: return &d.GetStickyFault_RotorFault1(false);
        case 93: return &d.GetFault_RotorFault2(false);
        case 94: return &d.GetStickyFault_RotorFault2(false);
        case 95: return &d.GetClosedLoopProportionalOutput(false);
        case 96: return &d.GetClosedLoopIntegratedOutput(false);
        case 97: return &d.GetClosedLoopFeedForward(false);
        case 98: return &d.GetClosedLoopDerivativeOutput(false);
        case 99: return &d.GetClosedLoopOutput(false);
        case 100: return &d.GetClosedLoopReference(false);
        case 101: return &d.GetClosedLoopReferenceSlope(false);
        case 102: return &d.GetClosedLoopError(false);
        case 103: return &d.GetDifferentialOutput(false);
        case 104: return &d.GetDifferentialClosedLoopProportionalOutput(false);
        case 105: return &d.GetDifferentialClosedLoopIntegratedOutput(false);
        case 106: return &d.GetDifferentialClosedLoopFeedForward(false);
        case 107: return &d.GetDifferentialClosedLoopDerivativeOutput(false);
        case 108: return &d.GetDifferentialClosedLoopOutput(false);
        case 109: return &d.GetDifferentialClosedLoopReference(false);
        case 110: return &d.GetDifferentialClosedLoopReferenceSlope(false);
        case 111: return &d.GetDifferentialClosedLoopError(false);
        default: return nullptr;
    }
}

static ctre::phoenix6::BaseStatusSignal* signal_of(ctre::phoenix6::hardware::CANcoder& d, int32_t index) {
    switch (index) {
        case 0: return &d.GetVersionMajor(false);
        case 1: return &d.GetVersionMinor(false);
        case 2: return &d.GetVersionBugfix(false);
        case 3: return &d.GetVersionBuild(false);
        case 4: return &d.GetVersion(false);
        case 5: return &d.GetFaultField(false);
        case 6: return &d.GetStickyFaultField(false);
        case 7: return &d.GetVelocity(false);
        case 8: return &d.GetPosition(false);
        case 9: return &d.GetAbsolutePosition(false);
        case 10: return &d.GetUnfilteredVelocity(false);
        case 11: return &d.GetPositionSinceBoot(false);
        case 12: return &d.GetSupplyVoltage(false);
        case 13: return &d.GetMagnetHealth(false);
        case 14: return &d.GetIsProLicensed(false);
        case 15: return &d.GetFault_Hardware(false);
        case 16: return &d.GetStickyFault_Hardware(false);
        case 17: return &d.GetFault_Undervoltage(false);
        case 18: return &d.GetStickyFault_Undervoltage(false);
        case 19: return &d.GetFault_BootDuringEnable(false);
        case 20: return &d.GetStickyFault_BootDuringEnable(false);
        case 21: return &d.GetFault_UnlicensedFeatureInUse(false);
        case 22: return &d.GetStickyFault_UnlicensedFeatureInUse(false);
        case 23: return &d.GetFault_BadMagnet(false);
        case 24: return &d.GetStickyFault_BadMagnet(false);
        default: return nullptr;
    }
}

static ctre::phoenix6::BaseStatusSignal* signal_of(ctre::phoenix6::hardware::CANrange& d, int32_t index) {
    switch (index) {
        case 0: return &d.GetVersionMajor(false);
        case 1: return &d.GetVersionMinor(false);
        case 2: return &d.GetVersionBugfix(false);
        case 3: return &d.GetVersionBuild(false);
        case 4: return &d.GetVersion(false);
        case 5: return &d.GetFaultField(false);
        case 6: return &d.GetStickyFaultField(false);
        case 7: return &d.GetIsProLicensed(false);
        case 8: return &d.GetSupplyVoltage(false);
        case 9: return &d.GetDistance(false);
        case 10: return &d.GetMeasurementTime(false);
        case 11: return &d.GetSignalStrength(false);
        case 12: return &d.GetIsDetected(false);
        case 13: return &d.GetMeasurementHealth(false);
        case 14: return &d.GetAmbientSignal(false);
        case 15: return &d.GetDistanceStdDev(false);
        case 16: return &d.GetRealFOVCenterX(false);
        case 17: return &d.GetRealFOVCenterY(false);
        case 18: return &d.GetRealFOVRangeX(false);
        case 19: return &d.GetRealFOVRangeY(false);
        case 20: return &d.GetFault_Hardware(false);
        case 21: return &d.GetStickyFault_Hardware(false);
        case 22: return &d.GetFault_Undervoltage(false);
        case 23: return &d.GetStickyFault_Undervoltage(false);
        case 24: return &d.GetFault_BootDuringEnable(false);
        case 25: return &d.GetStickyFault_BootDuringEnable(false);
        case 26: return &d.GetFault_UnlicensedFeatureInUse(false);
        case 27: return &d.GetStickyFault_UnlicensedFeatureInUse(false);
        default: return nullptr;
    }
}

static ctre::phoenix6::BaseStatusSignal* signal_of(ctre::phoenix6::hardware::Pigeon2& d, int32_t index) {
    switch (index) {
        case 0: return &d.GetVersionMajor(false);
        case 1: return &d.GetVersionMinor(false);
        case 2: return &d.GetVersionBugfix(false);
        case 3: return &d.GetVersionBuild(false);
        case 4: return &d.GetVersion(false);
        case 5: return &d.GetFaultField(false);
        case 6: return &d.GetStickyFaultField(false);
        case 7: return &d.GetYaw(false);
        case 8: return &d.GetPitch(false);
        case 9: return &d.GetRoll(false);
        case 10: return &d.GetQuatW(false);
        case 11: return &d.GetQuatX(false);
        case 12: return &d.GetQuatY(false);
        case 13: return &d.GetQuatZ(false);
        case 14: return &d.GetGravityVectorX(false);
        case 15: return &d.GetGravityVectorY(false);
        case 16: return &d.GetGravityVectorZ(false);
        case 17: return &d.GetTemperature(false);
        case 18: return &d.GetNoMotionEnabled(false);
        case 19: return &d.GetNoMotionCount(false);
        case 20: return &d.GetTemperatureCompensationDisabled(false);
        case 21: return &d.GetUpTime(false);
        case 22: return &d.GetAccumGyroX(false);
        case 23: return &d.GetAccumGyroY(false);
        case 24: return &d.GetAccumGyroZ(false);
        case 25: return &d.GetAngularVelocityXWorld(false);
        case 26: return &d.GetAngularVelocityYWorld(false);
        case 27: return &d.GetAngularVelocityZWorld(false);
        case 28: return &d.GetAccelerationX(false);
        case 29: return &d.GetAccelerationY(false);
        case 30: return &d.GetAccelerationZ(false);
        case 31: return &d.GetSupplyVoltage(false);
        case 32: return &d.GetAngularVelocityXDevice(false);
        case 33: return &d.GetAngularVelocityYDevice(false);
        case 34: return &d.GetAngularVelocityZDevice(false);
        case 35: return &d.GetMagneticFieldX(false);
        case 36: return &d.GetMagneticFieldY(false);
        case 37: return &d.GetMagneticFieldZ(false);
        case 38: return &d.GetRawMagneticFieldX(false);
        case 39: return &d.GetRawMagneticFieldY(false);
        case 40: return &d.GetRawMagneticFieldZ(false);
        case 41: return &d.GetIsProLicensed(false);
        case 42: return &d.GetFault_Hardware(false);
        case 43: return &d.GetStickyFault_Hardware(false);
        case 44: return &d.GetFault_Undervoltage(false);
        case 45: return &d.GetStickyFault_Undervoltage(false);
        case 46: return &d.GetFault_BootDuringEnable(false);
        case 47: return &d.GetStickyFault_BootDuringEnable(false);
        case 48: return &d.GetFault_UnlicensedFeatureInUse(false);
        case 49: return &d.GetStickyFault_UnlicensedFeatureInUse(false);
        case 50: return &d.GetFault_BootupAccelerometer(false);
        case 51: return &d.GetStickyFault_BootupAccelerometer(false);
        case 52: return &d.GetFault_BootupGyroscope(false);
        case 53: return &d.GetStickyFault_BootupGyroscope(false);
        case 54: return &d.GetFault_BootupMagnetometer(false);
        case 55: return &d.GetStickyFault_BootupMagnetometer(false);
        case 56: return &d.GetFault_BootIntoMotion(false);
        case 57: return &d.GetStickyFault_BootIntoMotion(false);
        case 58: return &d.GetFault_DataAcquiredLate(false);
        case 59: return &d.GetStickyFault_DataAcquiredLate(false);
        case 60: return &d.GetFault_LoopTimeSlow(false);
        case 61: return &d.GetStickyFault_LoopTimeSlow(false);
        case 62: return &d.GetFault_SaturatedMagnetometer(false);
        case 63: return &d.GetStickyFault_SaturatedMagnetometer(false);
        case 64: return &d.GetFault_SaturatedAccelerometer(false);
        case 65: return &d.GetStickyFault_SaturatedAccelerometer(false);
        case 66: return &d.GetFault_SaturatedGyroscope(false);
        case 67: return &d.GetStickyFault_SaturatedGyroscope(false);
        default: return nullptr;
    }
}


// @generated from the CTRE Phoenix 6 v26.3.0 headers by the phoenix6 crate's generator.
// Flattened, C-compatible mirrors of the Phoenix configs and control requests.
#pragma once
#include <stdint.h>

typedef struct phx_AudioConfigs {
    int32_t BeepOnBoot;
    int32_t BeepOnConfig;
    int32_t AllowMusicDurDisable;
} phx_AudioConfigs;

typedef struct phx_ClosedLoopGeneralConfigs {
    int32_t ContinuousWrap;
    int32_t DifferentialContinuousWrap;
    double GainSchedErrorThreshold;
    int32_t GainSchedKpBehavior;
} phx_ClosedLoopGeneralConfigs;

typedef struct phx_ClosedLoopRampsConfigs {
    double DutyCycleClosedLoopRampPeriod;
    double VoltageClosedLoopRampPeriod;
    double TorqueClosedLoopRampPeriod;
} phx_ClosedLoopRampsConfigs;

typedef struct phx_CurrentLimitsConfigs {
    double StatorCurrentLimit;
    int32_t StatorCurrentLimitEnable;
    double SupplyCurrentLimit;
    int32_t SupplyCurrentLimitEnable;
    double SupplyCurrentLowerLimit;
    double SupplyCurrentLowerTime;
} phx_CurrentLimitsConfigs;

typedef struct phx_CustomParamsConfigs {
    int32_t CustomParam0;
    int32_t CustomParam1;
} phx_CustomParamsConfigs;

typedef struct phx_DifferentialConstantsConfigs {
    double PeakDifferentialDutyCycle;
    double PeakDifferentialVoltage;
    double PeakDifferentialTorqueCurrent;
} phx_DifferentialConstantsConfigs;

typedef struct phx_DifferentialSensorsConfigs {
    int32_t DifferentialSensorSource;
    int32_t DifferentialTalonFXSensorID;
    int32_t DifferentialRemoteSensorID;
    double SensorToDifferentialRatio;
} phx_DifferentialSensorsConfigs;

typedef struct phx_FeedbackConfigs {
    double FeedbackRotorOffset;
    double SensorToMechanismRatio;
    double RotorToSensorRatio;
    int32_t FeedbackSensorSource;
    int32_t FeedbackRemoteSensorID;
    double VelocityFilterTimeConstant;
} phx_FeedbackConfigs;

typedef struct phx_FovParamsConfigs {
    double FOVCenterX;
    double FOVCenterY;
    double FOVRangeX;
    double FOVRangeY;
} phx_FovParamsConfigs;

typedef struct phx_GyroTrimConfigs {
    double GyroScalarX;
    double GyroScalarY;
    double GyroScalarZ;
} phx_GyroTrimConfigs;

typedef struct phx_HardwareLimitSwitchConfigs {
    int32_t ForwardLimitType;
    int32_t ForwardLimitAutosetPositionEnable;
    double ForwardLimitAutosetPositionValue;
    int32_t ForwardLimitEnable;
    int32_t ForwardLimitSource;
    int32_t ForwardLimitRemoteSensorID;
    int32_t ReverseLimitType;
    int32_t ReverseLimitAutosetPositionEnable;
    double ReverseLimitAutosetPositionValue;
    int32_t ReverseLimitEnable;
    int32_t ReverseLimitSource;
    int32_t ReverseLimitRemoteSensorID;
} phx_HardwareLimitSwitchConfigs;

typedef struct phx_MagnetSensorConfigs {
    int32_t SensorDirection;
    double MagnetOffset;
    double AbsoluteSensorDiscontinuityPoint;
} phx_MagnetSensorConfigs;

typedef struct phx_MotionMagicConfigs {
    double MotionMagicCruiseVelocity;
    double MotionMagicAcceleration;
    double MotionMagicJerk;
    double MotionMagicExpo_kV;
    double MotionMagicExpo_kA;
} phx_MotionMagicConfigs;

typedef struct phx_MotorOutputConfigs {
    int32_t Inverted;
    int32_t NeutralMode;
    double DutyCycleNeutralDeadband;
    double PeakForwardDutyCycle;
    double PeakReverseDutyCycle;
    double ControlTimesyncFreqHz;
} phx_MotorOutputConfigs;

typedef struct phx_MountPoseConfigs {
    double MountPoseYaw;
    double MountPosePitch;
    double MountPoseRoll;
} phx_MountPoseConfigs;

typedef struct phx_OpenLoopRampsConfigs {
    double DutyCycleOpenLoopRampPeriod;
    double VoltageOpenLoopRampPeriod;
    double TorqueOpenLoopRampPeriod;
} phx_OpenLoopRampsConfigs;

typedef struct phx_Pigeon2FeaturesConfigs {
    int32_t EnableCompass;
    int32_t DisableTemperatureCompensation;
    int32_t DisableNoMotionCalibration;
} phx_Pigeon2FeaturesConfigs;

typedef struct phx_ProximityParamsConfigs {
    double ProximityThreshold;
    double ProximityHysteresis;
    double MinSignalStrengthForValidMeasurement;
} phx_ProximityParamsConfigs;

typedef struct phx_Slot0Configs {
    double kP;
    double kI;
    double kD;
    double kS;
    double kV;
    double kA;
    double kG;
    int32_t GravityType;
    int32_t StaticFeedforwardSign;
    double GravityArmPositionOffset;
    int32_t GainSchedBehavior;
} phx_Slot0Configs;

typedef struct phx_Slot1Configs {
    double kP;
    double kI;
    double kD;
    double kS;
    double kV;
    double kA;
    double kG;
    int32_t GravityType;
    int32_t StaticFeedforwardSign;
    double GravityArmPositionOffset;
    int32_t GainSchedBehavior;
} phx_Slot1Configs;

typedef struct phx_Slot2Configs {
    double kP;
    double kI;
    double kD;
    double kS;
    double kV;
    double kA;
    double kG;
    int32_t GravityType;
    int32_t StaticFeedforwardSign;
    double GravityArmPositionOffset;
    int32_t GainSchedBehavior;
} phx_Slot2Configs;

typedef struct phx_SoftwareLimitSwitchConfigs {
    int32_t ForwardSoftLimitEnable;
    int32_t ReverseSoftLimitEnable;
    double ForwardSoftLimitThreshold;
    double ReverseSoftLimitThreshold;
} phx_SoftwareLimitSwitchConfigs;

typedef struct phx_ToFParamsConfigs {
    int32_t UpdateMode;
    double UpdateFrequency;
} phx_ToFParamsConfigs;

typedef struct phx_TorqueCurrentConfigs {
    double PeakForwardTorqueCurrent;
    double PeakReverseTorqueCurrent;
    double TorqueNeutralDeadband;
} phx_TorqueCurrentConfigs;

typedef struct phx_VoltageConfigs {
    double SupplyVoltageTimeConstant;
    double PeakForwardVoltage;
    double PeakReverseVoltage;
} phx_VoltageConfigs;

typedef struct phx_TalonFXConfiguration {
    int32_t FutureProofConfigs;
    phx_MotorOutputConfigs MotorOutput;
    phx_CurrentLimitsConfigs CurrentLimits;
    phx_VoltageConfigs Voltage;
    phx_TorqueCurrentConfigs TorqueCurrent;
    phx_FeedbackConfigs Feedback;
    phx_DifferentialSensorsConfigs DifferentialSensors;
    phx_DifferentialConstantsConfigs DifferentialConstants;
    phx_OpenLoopRampsConfigs OpenLoopRamps;
    phx_ClosedLoopRampsConfigs ClosedLoopRamps;
    phx_HardwareLimitSwitchConfigs HardwareLimitSwitch;
    phx_AudioConfigs Audio;
    phx_SoftwareLimitSwitchConfigs SoftwareLimitSwitch;
    phx_MotionMagicConfigs MotionMagic;
    phx_CustomParamsConfigs CustomParams;
    phx_ClosedLoopGeneralConfigs ClosedLoopGeneral;
    phx_Slot0Configs Slot0;
    phx_Slot1Configs Slot1;
    phx_Slot2Configs Slot2;
} phx_TalonFXConfiguration;

typedef struct phx_CANcoderConfiguration {
    int32_t FutureProofConfigs;
    phx_MagnetSensorConfigs MagnetSensor;
    phx_CustomParamsConfigs CustomParams;
} phx_CANcoderConfiguration;

typedef struct phx_CANrangeConfiguration {
    int32_t FutureProofConfigs;
    phx_CustomParamsConfigs CustomParams;
    phx_ToFParamsConfigs ToFParams;
    phx_ProximityParamsConfigs ProximityParams;
    phx_FovParamsConfigs FovParams;
} phx_CANrangeConfiguration;

typedef struct phx_Pigeon2Configuration {
    int32_t FutureProofConfigs;
    phx_MountPoseConfigs MountPose;
    phx_GyroTrimConfigs GyroTrim;
    phx_Pigeon2FeaturesConfigs Pigeon2Features;
    phx_CustomParamsConfigs CustomParams;
} phx_Pigeon2Configuration;

/* Control requests. */
typedef struct phx_CoastOut {
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_CoastOut;

typedef struct phx_DifferentialDutyCycle {
    double AverageOutput;
    double DifferentialPosition;
    int32_t EnableFOC;
    int32_t DifferentialSlot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DifferentialDutyCycle;

typedef struct phx_DifferentialFollower {
    int32_t LeaderID;
    int32_t MotorAlignment;
    double UpdateFreqHz;
} phx_DifferentialFollower;

typedef struct phx_DifferentialMotionMagicDutyCycle {
    double AveragePosition;
    double DifferentialPosition;
    int32_t EnableFOC;
    int32_t AverageSlot;
    int32_t DifferentialSlot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DifferentialMotionMagicDutyCycle;

typedef struct phx_DifferentialMotionMagicExpoDutyCycle {
    double AveragePosition;
    double DifferentialPosition;
    int32_t EnableFOC;
    int32_t AverageSlot;
    int32_t DifferentialSlot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DifferentialMotionMagicExpoDutyCycle;

typedef struct phx_DifferentialMotionMagicExpoVoltage {
    double AveragePosition;
    double DifferentialPosition;
    int32_t EnableFOC;
    int32_t AverageSlot;
    int32_t DifferentialSlot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DifferentialMotionMagicExpoVoltage;

typedef struct PhoenixDifferentialMotionMagicVelocityDutyCycle {
    double AverageVelocity;
    double DifferentialPosition;
    int32_t EnableFOC;
    int32_t AverageSlot;
    int32_t DifferentialSlot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} PhoenixDifferentialMotionMagicVelocityDutyCycle;

typedef struct phx_DifferentialMotionMagicVelocityVoltage {
    double AverageVelocity;
    double DifferentialPosition;
    int32_t EnableFOC;
    int32_t AverageSlot;
    int32_t DifferentialSlot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DifferentialMotionMagicVelocityVoltage;

typedef struct phx_DifferentialMotionMagicVoltage {
    double AveragePosition;
    double DifferentialPosition;
    int32_t EnableFOC;
    int32_t AverageSlot;
    int32_t DifferentialSlot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DifferentialMotionMagicVoltage;

typedef struct phx_DifferentialPositionDutyCycle {
    double AveragePosition;
    double DifferentialPosition;
    int32_t EnableFOC;
    int32_t AverageSlot;
    int32_t DifferentialSlot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DifferentialPositionDutyCycle;

typedef struct phx_DifferentialPositionVoltage {
    double AveragePosition;
    double DifferentialPosition;
    int32_t EnableFOC;
    int32_t AverageSlot;
    int32_t DifferentialSlot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DifferentialPositionVoltage;

typedef struct phx_DifferentialStrictFollower {
    int32_t LeaderID;
    double UpdateFreqHz;
} phx_DifferentialStrictFollower;

typedef struct phx_DifferentialVelocityDutyCycle {
    double AverageVelocity;
    double DifferentialPosition;
    int32_t EnableFOC;
    int32_t AverageSlot;
    int32_t DifferentialSlot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DifferentialVelocityDutyCycle;

typedef struct phx_DifferentialVelocityVoltage {
    double AverageVelocity;
    double DifferentialPosition;
    int32_t EnableFOC;
    int32_t AverageSlot;
    int32_t DifferentialSlot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DifferentialVelocityVoltage;

typedef struct phx_DifferentialVoltage {
    double AverageOutput;
    double DifferentialPosition;
    int32_t EnableFOC;
    int32_t DifferentialSlot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DifferentialVoltage;

typedef struct phx_DutyCycleOut {
    double Output;
    int32_t EnableFOC;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DutyCycleOut;

typedef struct phx_DynamicMotionMagicDutyCycle {
    double Position;
    double Velocity;
    double Acceleration;
    double Jerk;
    int32_t EnableFOC;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DynamicMotionMagicDutyCycle;

typedef struct phx_DynamicMotionMagicExpoDutyCycle {
    double Position;
    double kV;
    double kA;
    double Velocity;
    int32_t EnableFOC;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DynamicMotionMagicExpoDutyCycle;

typedef struct phx_DynamicMotionMagicExpoTorqueCurrentFOC {
    double Position;
    double kV;
    double kA;
    double Velocity;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideCoastDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DynamicMotionMagicExpoTorqueCurrentFOC;

typedef struct phx_DynamicMotionMagicExpoVoltage {
    double Position;
    double kV;
    double kA;
    double Velocity;
    int32_t EnableFOC;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DynamicMotionMagicExpoVoltage;

typedef struct phx_DynamicMotionMagicTorqueCurrentFOC {
    double Position;
    double Velocity;
    double Acceleration;
    double Jerk;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideCoastDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DynamicMotionMagicTorqueCurrentFOC;

typedef struct phx_DynamicMotionMagicVoltage {
    double Position;
    double Velocity;
    double Acceleration;
    double Jerk;
    int32_t EnableFOC;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_DynamicMotionMagicVoltage;

typedef struct phx_Follower {
    int32_t LeaderID;
    int32_t MotorAlignment;
    double UpdateFreqHz;
} phx_Follower;

typedef struct phx_MotionMagicDutyCycle {
    double Position;
    int32_t EnableFOC;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_MotionMagicDutyCycle;

typedef struct phx_MotionMagicExpoDutyCycle {
    double Position;
    int32_t EnableFOC;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_MotionMagicExpoDutyCycle;

typedef struct phx_MotionMagicExpoTorqueCurrentFOC {
    double Position;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideCoastDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_MotionMagicExpoTorqueCurrentFOC;

typedef struct phx_MotionMagicExpoVoltage {
    double Position;
    int32_t EnableFOC;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_MotionMagicExpoVoltage;

typedef struct phx_MotionMagicTorqueCurrentFOC {
    double Position;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideCoastDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_MotionMagicTorqueCurrentFOC;

typedef struct phx_MotionMagicVelocityDutyCycle {
    double Velocity;
    double Acceleration;
    int32_t EnableFOC;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_MotionMagicVelocityDutyCycle;

typedef struct phx_MotionMagicVelocityTorqueCurrentFOC {
    double Velocity;
    double Acceleration;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideCoastDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_MotionMagicVelocityTorqueCurrentFOC;

typedef struct phx_MotionMagicVelocityVoltage {
    double Velocity;
    double Acceleration;
    int32_t EnableFOC;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_MotionMagicVelocityVoltage;

typedef struct phx_MotionMagicVoltage {
    double Position;
    int32_t EnableFOC;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_MotionMagicVoltage;

typedef struct phx_MusicTone {
    double AudioFrequency;
    double UpdateFreqHz;
} phx_MusicTone;

typedef struct phx_NeutralOut {
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_NeutralOut;

typedef struct phx_PositionDutyCycle {
    double Position;
    double Velocity;
    int32_t EnableFOC;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_PositionDutyCycle;

typedef struct phx_PositionTorqueCurrentFOC {
    double Position;
    double Velocity;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideCoastDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_PositionTorqueCurrentFOC;

typedef struct phx_PositionVoltage {
    double Position;
    double Velocity;
    int32_t EnableFOC;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_PositionVoltage;

typedef struct phx_StaticBrake {
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_StaticBrake;

typedef struct phx_StrictFollower {
    int32_t LeaderID;
    double UpdateFreqHz;
} phx_StrictFollower;

typedef struct phx_TorqueCurrentFOC {
    double Output;
    double MaxAbsDutyCycle;
    double Deadband;
    int32_t OverrideCoastDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_TorqueCurrentFOC;

typedef struct phx_VelocityDutyCycle {
    double Velocity;
    double Acceleration;
    int32_t EnableFOC;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_VelocityDutyCycle;

typedef struct phx_VelocityTorqueCurrentFOC {
    double Velocity;
    double Acceleration;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideCoastDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_VelocityTorqueCurrentFOC;

typedef struct phx_VelocityVoltage {
    double Velocity;
    double Acceleration;
    int32_t EnableFOC;
    double FeedForward;
    int32_t Slot;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_VelocityVoltage;

typedef struct phx_VoltageOut {
    double Output;
    int32_t EnableFOC;
    int32_t OverrideBrakeDurNeutral;
    int32_t LimitForwardMotion;
    int32_t LimitReverseMotion;
    int32_t IgnoreHardwareLimits;
    int32_t IgnoreSoftwareLimits;
    int32_t UseTimesync;
    double UpdateFreqHz;
} phx_VoltageOut;

/* Which phx_<Request> a phx_talonfx_set_control call carries. */
enum phx_ControlKind {
    PHX_EmptyControl = 0,
    PHX_CoastOut = 1,
    PHX_DifferentialDutyCycle = 2,
    PHX_DifferentialFollower = 3,
    PHX_DifferentialMotionMagicDutyCycle = 4,
    PHX_DifferentialMotionMagicExpoDutyCycle = 5,
    PHX_DifferentialMotionMagicExpoVoltage = 6,
    PHX_DifferentialMotionMagicVelocityDutyCycle = 7,
    PHX_DifferentialMotionMagicVelocityVoltage = 8,
    PHX_DifferentialMotionMagicVoltage = 9,
    PHX_DifferentialPositionDutyCycle = 10,
    PHX_DifferentialPositionVoltage = 11,
    PHX_DifferentialStrictFollower = 12,
    PHX_DifferentialVelocityDutyCycle = 13,
    PHX_DifferentialVelocityVoltage = 14,
    PHX_DifferentialVoltage = 15,
    PHX_DutyCycleOut = 16,
    PHX_DynamicMotionMagicDutyCycle = 17,
    PHX_DynamicMotionMagicExpoDutyCycle = 18,
    PHX_DynamicMotionMagicExpoTorqueCurrentFOC = 19,
    PHX_DynamicMotionMagicExpoVoltage = 20,
    PHX_DynamicMotionMagicTorqueCurrentFOC = 21,
    PHX_DynamicMotionMagicVoltage = 22,
    PHX_Follower = 23,
    PHX_MotionMagicDutyCycle = 24,
    PHX_MotionMagicExpoDutyCycle = 25,
    PHX_MotionMagicExpoTorqueCurrentFOC = 26,
    PHX_MotionMagicExpoVoltage = 27,
    PHX_MotionMagicTorqueCurrentFOC = 28,
    PHX_MotionMagicVelocityDutyCycle = 29,
    PHX_MotionMagicVelocityTorqueCurrentFOC = 30,
    PHX_MotionMagicVelocityVoltage = 31,
    PHX_MotionMagicVoltage = 32,
    PHX_MusicTone = 33,
    PHX_NeutralOut = 34,
    PHX_PositionDutyCycle = 35,
    PHX_PositionTorqueCurrentFOC = 36,
    PHX_PositionVoltage = 37,
    PHX_StaticBrake = 38,
    PHX_StrictFollower = 39,
    PHX_TorqueCurrentFOC = 40,
    PHX_VelocityDutyCycle = 41,
    PHX_VelocityTorqueCurrentFOC = 42,
    PHX_VelocityVoltage = 43,
    PHX_VoltageOut = 44,
};

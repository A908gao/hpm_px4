*(.text.*estimator*)
*(.text.*Ekf*)
*(.text.*EKF*)
*(.text.ekf2_main*)
*(.text.*BiasEstimator*)
*(.text.*ZeroVelocityUpdate*)
*(.text.*ZeroGyroUpdate*)
*(.text.*PositionBiasEstimator*)
*(.text.*HeightBiasEstimator*)
*(.text.*updateYawInRotMat*)
*(.text.*EstimatorInterface*)
*(.text.*ImuDownSampler*)
*(.text.*OutputPredictor*)
*(.text.*PredictCovariance*)
*(.text.*rotateVectorInverse*)
*(.text.*ComputeYawInnovVarAndH*)
*(.text.*_ZN6matrix9constrainIfLj3ELj1EEENS_6MatrixIT_XT0_EXT1_EEERKS3_S2_S2_*)
*modules__sensors.a:*(.text.*Sensors8adc_pollEv)
*modules__sensors.a:*(.text.*Sensors3RunEv)
*modules__sensors.a:*(.text.*VotedSensorsUpdate*)
*modules__sensors.a:*(.text.*SubscriptionCallbackWorkItem*)
*modules__sensors.a:*(.text.*Subscription6update*)
*modules__sensors.a:*(.text.*ModuleParams16updateParamsImplEv)
/* Shared matrix leaves use the mangled-name selections in
 * ilm_code_includes.ld. Demangled forms such as "matrix.*...operator*"
 * do not match GCC's .text._ZN... section names. */
/* PositionControl's periodic core is selected by ilm_code_includes.ld. */
*PositionControl.a:*(.text.*_ZN11ControlMath*)                      /* ControlMath工具函数 */
*ActuatorEffectiveness.a:*(.text.*updateSetpoint*)           /* updateSetpoint - 核心函数 */
*ActuatorEffectiveness.a:*(.text.*getEffectivenessMatrix*)   /* getEffectivenessMatrix */
*ActuatorEffectiveness.a:*(.text.*setFlightPhase*)          /* setFlightPhase */
*ActuatorEffectiveness.a:*(.text.*getUnallocatedControl*)   /* getUnallocatedControl */
*ActuatorEffectiveness.a:*(.text.*allocateAuxilaryControls*) /* allocateAuxilaryControls */
*ControlAllocation.a:*(.text*)
*modules__flight_mode_manager.a:*(.text*)
*modules__mc_pos_control.a:*(.text*)

/* FlightTask libraries are separate archives from flight_mode_manager.
 * Their per-cycle helpers previously fell through to Flash. Common/task
 * entry points selected by ILM take precedence over these mode helpers. */
*FlightTaskManual*.a:*(.text.*_update* .text.*_scaleSticks* .text.*_respect* .text.*_terrainFollowing*)

/* Task construction/destruction runs on the FMM cycle whenever the active
 * task changes or a task is rebuilt. Keep the parameter-loading leaves and
 * destructors in RAM instead of leaving them in Flash. */
*FlightTask*.a:*(.text.*updateParamsImpl*)
*FlightTask*.a:*(.text._ZN*FlightTask*D[012]Ev)

/* Actual SEKORM IMU hot path. Startup/configuration/status stay in Flash;
 * RunImpl and DRDY are selected into ILM before this file is processed. */
*drivers__imu__invensense__icm42688p.a:*(.text.*ICM42688P*FIFO* .text.*ICM42688P*Process*)
*drivers__imu__invensense__icm42688p.a:*(.text.*ICM42688P*RegisterRead* .text.*ICM42688P*RegisterWrite*)
*drivers__imu__invensense__icm42688p.a:*(.text.*ICM42688P*RegisterCheck* .text.*ICM42688P*SelectRegisterBank*)

/* rc.board_sensors starts MMC5983MA on I2C2 and MS5611 on I2C1, not the
 * EVK's BMM350/BMP388. Select recurring paths, not entire driver archives.
 * Match the I2CSPIDriver::Run wrappers as well as each driver's RunImpl. */
*drivers__magnetometer__memsic__mmc5983ma.a:*(.text.*I2CSPIDriverI9MMC5983MAE3Run*)
*drivers__magnetometer__memsic__mmc5983ma.a:*(.text.*MMC5983MA7RunImpl* .text.*MMC5983MA12publish_data*)
*drivers__magnetometer__memsic__mmc5983ma.a:*(.text.*MMC5983MA13read_register* .text.*MMC5983MA19read_register_block* .text.*MMC5983MA14write_register*)
*drivers__magnetometer__memsic__mmc5983ma.a:*(.text.*MMC5983MA_I2C4read* .text.*MMC5983MA_I2C5write*)
*drivers_magnetometer.a:*(.text.*PX4Magnetometer6update*)

*drivers__barometer__ms5611.a:*(.text.*I2CSPIDriverI6MS5611E3Run*)
*drivers__barometer__ms5611.a:*(.text.*MS56117RunImpl* .text.*MS56117measure* .text.*MS56117collect*)
*drivers__barometer__ms5611.a:*(.text.*MS5611_I2C4read* .text.*MS5611_I2C5ioctl* .text.*MS5611_I2C8_measure*)

/* These buses service hundreds of sensor transactions per second. Place
 * the NuttX adapter and the SDK's recurring DMA/phase paths here as well
 * as the sensor-level methods above. Probe and bus initialization stay XIP. */
*hpm_i2c_master.o(.text.hpm_i2c_transfer* .text.hpm_i2c_init .text.hpm_i2c_init.*)
*hpm_i2c_master.o(.text.hpm_i2c_wait_for_dma_complete* .text.hpm_i2c_dma_tc_callback*)
*hpm_i2c.o(.text.hpm_i2c_master_*_nonblocking*)
*hpm_i2c.o(.text.hpm_i2c_read_trigger_dma* .text.hpm_i2c_write_trigger_dma* .text.hpm_i2c_master_phase_config*)
*hpm_clock_drv.o(.text.clock_get_frequency*)

*data_validator.a:*(.text.*DataValidator*put*)
*data_validator.a:*(.text.*DataValidator*confidence*)
*data_validator.a:*(.text.*DataValidatorGroup*put*)
*data_validator.a:*(.text.*DataValidatorGroup*get_best*)
*data_validator.a:*(.text.*DataValidatorGroup*get_sensor_priority*)
*data_validator.a:*(.text.*DataValidatorGroup*get_sensor_state*)
*data_validator.a:*(.text.*DataValidatorGroup*add_new_validator*)
*data_validator.a:*(.text.*DataValidatorGroup*failover_index*)
*data_validator.a:*(.text.*DataValidatorGroup*set_timeout*)
*data_validator.a:*(.text.*DataValidatorGroup*set_equal_value_threshold*)
*vehicle_imu.a:*(.text .text*)

*parameters.a:*(.text.param_get*)
*parameters.a:*(.text.param_find*)
*parameters.a:*(.text.param_type*)
*parameters.a:*(.text.param_name*)
*parameters.a:*(.text.param_is_volatile*)
*parameters.a:*(.text.param_count*)
*parameters.a:*(.text.param_used*)
*parameters.a:*(.text.param_value_unsaved*)
*parameters.a:*(.text.param_count_used*)
*parameters.a:*(.text.param_set_used*)
*parameters.a:*(.text.param_set*)
*parameters.a:*(.text.param_set_no_notification*)
*parameters.a:*(.text.param_reset*)
*parameters.a:*(.text.param_reset_no_notification*)
*parameters.a:*(.text.param_notify_changes*)  /* called from sensors per-tick (magnetometer in-flight cal) */
*parameters.a:*(.text._ZN36do_not_explicitly_use_this_namespace5Param*)
*parameters.a:*(.text._GLOBAL__sub_I_param_count*)

*libm.a:*(.text .text*)

/* Mavlink receiver + core send path */
*modules__mavlink.a:*(.text.*MavlinkReceiver3runEv*)
*modules__mavlink.a:*(.text.*MavlinkReceiver14handle_message*)
*modules__mavlink.a:*(.text.*MavlinkReceiver15CheckHeartbeats*)
*modules__mavlink.a:*(.text.*MavlinkReceiver25update_message_statistics*)
*modules__mavlink.a:*(.text.*MavlinkReceiver16start_trampoline*)
*modules__mavlink.a:*(.text.*MavlinkReceiver11fill_thrust*)
*modules__mavlink.a:*(.text.*MavlinkReceiver18component_was_seen*)
*modules__mavlink.a:*(.text.*MavlinkReceiver18evaluate_target_ok*)
*modules__mavlink.a:*(.text.*MavlinkReceiver16updateParamsImpl*)
*modules__mavlink.a:*(.text.*Mavlink9task_main*)
*modules__mavlink.a:*(.text.*Mavlink10send_bytes*)
*modules__mavlink.a:*(.text.*Mavlink12pass_message*)
*modules__mavlink.a:*(.text.*Mavlink14handleCommands*)
*modules__mavlink.a:*(.text.*MavlinkStream6update*)
*modules__mavlink.a:*(.text.*MavlinkStream11update_data*)
*modules__mavlink.a:*(.text.*4sendEv*)
*modules__mavlink.a:*(.text.*MavlinkStream4send*)
*modules__mavlink.a:*(.text.*_mav_finalize_message_chan_send*)
*modules__mavlink.a:*(.text.*mavlink_start_uart_send*)
*modules__mavlink.a:*(.text.*mavlink_end_uart_send*)
*modules__mavlink.a:*(.text.*mavlink_send_uart_bytes*)
*modules__mavlink.a:*(.text.*mavlink_update_checksum*)
*modules__mavlink.a:*(.text.*send_struct*)

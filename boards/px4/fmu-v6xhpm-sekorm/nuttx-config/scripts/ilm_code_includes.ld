*(.text.spi3_select)
/* SEKORM's actual IMU: DRDY and the FIFO service state machine run at the
 * sensor work-queue rate. Keep bulk FIFO conversion in AXI SRAM. */
*drivers__imu__invensense__icm42688p.a:*(.text.*I2CSPIDriverI9ICM42688PE3Run*)
*drivers__imu__invensense__icm42688p.a:*(.text.*ICM42688P7RunImpl* .text.*ICM42688P9DataReady*)
*drivers__imu__invensense__icm42688p.a:*(.text.*ICM42688P26DataReadyInterruptCallback*)

/* Profile-guided replacement for the cold paths selected into .flash_cold.
 * Only recurring sensor IO is promoted, not whole driver archives. */
*drivers__magnetometer__memsic__mmc5983ma.a:*(.text.*I2CSPIDriverI9MMC5983MAE3Run*)
*drivers__magnetometer__memsic__mmc5983ma.a:*(.text.*MMC5983MA7RunImpl* .text.*MMC5983MA12publish_data*)
*drivers__magnetometer__memsic__mmc5983ma.a:*(.text.*MMC5983MA13read_register* .text.*MMC5983MA19read_register_block* .text.*MMC5983MA14write_register*)
*drivers__magnetometer__memsic__mmc5983ma.a:*(.text.*MMC5983MA_I2C4read* .text.*MMC5983MA_I2C5write*)
*drivers_magnetometer.a:*(.text.*PX4Magnetometer6update*)
*hpm_i2c_master.o(.text.hpm_i2c_transfer* .text.hpm_i2c_init .text.hpm_i2c_init.*)
*hpm_i2c_master.o(.text.hpm_i2c_wait_for_dma_complete* .text.hpm_i2c_dma_tc_callback*)
*hpm_i2c.o(.text.hpm_i2c_master_*_nonblocking* .text.hpm_i2c_read_trigger_dma* .text.hpm_i2c_write_trigger_dma* .text.hpm_i2c_master_phase_config* .text.hpm_i2c_initialize*)
*hpm_i2c_drv.o(.text.i2c_init_master* .text.i2c_configure_timing*)
*hpm_clock_drv.o(.text.clock_get_frequency*)

/* nav_and_controllers is a shared queue, not the navigator module. Promote
 * measured FMM dispatch and common setpoint-generation paths explicitly. */
*modules__flight_mode_manager.a:*(.text.*FlightModeManager3RunEv* .text.*FlightModeManager17start_flight_task*)
*modules__flight_mode_manager.a:*(.text.*FlightModeManager*switchTask* .text.*FlightModeManager*generateTrajectorySetpoint*)
*modules__flight_mode_manager.a:*(.text.*FlightModeManager*tryApplyCommandIfAny* .text.*FlightModeManager*handleCommand*)
*FlightTask.a:*(.text.*FlightTask*updateInitialize* .text.*FlightTask6updateEv*)
*FlightTask.a:*(.text.*FlightTask*_evaluate* .text.*FlightTask*_checkEkfResetCounters*)
*FlightTask.a:*(.text.*FlightTask*getTrajectorySetpoint* .text.*FlightTask*_resetSetpoints*)
*FlightTask.a:*(.text.*FlightTask*activate* .text.*FlightTask*reActivate* .text.*FlightTask*_setDefaultConstraints* .text.*FlightTask*_checkTakeoff*)
/* Task-specific entry points are hot; larger mode-specific helpers stay in
 * AXI so the common sensor/control/ISR paths retain ILM headroom. */
*FlightTaskManual*.a:*(.text.*updateInitialize* .text.*6updateEv*)
*FlightTaskUtility.a:*(.text.*Sticks*checkAndUpdateStickInputs* .text.*Sticks*limitStickUnitLengthXY* .text.*Sticks*rotateIntoHeadingFrameXY*)
*vehicle_magnetometer.a:*(.text.*VehicleMagnetometer3RunEv*)

/* perf reported 358k param_get calls in about 53 seconds. The virtual
 * lookup leaves otherwise remain in Flash despite param_get being in RAM. */
*parameters.a:*(.text.param_get .text.param_get.* .text.param_type .text.param_type.* .text.param_set_used)
*parameters.a:*(.text.*ConstLayer3get* .text.*DynamicSparseLayer3get* .text.*DynamicSparseLayer8contains*)

*(.text.spi_control_init)
*(.text.spi_setfrequency)
*(.text.spi_wait_idle)
*(.text.spi_setmode)
*(.text.spi_setbits)
*(.text.spi_exchange)
*(.text.spi_timing_init)
*(.text.spi_rx_dma_channel_tc_callback)
*(.text.spi_write_data)
*(.text.spi_setup_dma_transfer)
*(.text.spi_tx_dma_channel_tc_callback)
*libarch_hrt.a:*(.text .text*)
/* Arch DShot hot path, including compiler clones/out-of-line SDK helpers.
 * Initialization, deinitialization and status printing stay in Flash so the
 * upper-layer per-frame code below also fits in the 128 KiB ILM. */
*libarch_dshot.a:*(.text.bdshot_* .text.decode_* .text.nibbles_from_mapped*)
*libarch_dshot.a:*(.text.dshot_arm_tx_dma* .text.dshot_dma_tc_callback*)
*libarch_dshot.a:*(.text.reset_pwm_counter* .text.dshot_cancel_transfers*)
*libarch_dshot.a:*(.text.dshot_compute_frame* .text.dshot_fill_dma_buffer*)
*libarch_dshot.a:*(.text.dshot_motor_data_set* .text.up_dshot_trigger* .text.up_dshot_arm*)
*libarch_dshot.a:*(.text.up_bdshot_num_erpm_ready* .text.up_bdshot_get_erpm* .text.up_bdshot_channel_status*)
*libarch_dshot.a:*(.text.dma_* .text.pwm_* .text.gptmr_* .text.trgm_* .text.core_local_mem_to_sys_address*)
/* DShot's upper-layer per-frame path and virtual-call thunks. The arch
 * library above already covers TX/RX, decoding, direction switching and ISR. */
*drivers__dshot.a:*(.text.*DShot3RunEv*)
*drivers__dshot.a:*(.text.*DShot13updateOutputs*)
*drivers__dshot.a:*(.text.*DShot22handle_new_bdshot_erpm*)
*drivers__dshot.a:*(.text.*DShot18publish_esc_status*)
*drivers__dshot.a:*(.text.*DShot23handle_vehicle_commands*)
/* Output mixing/limiting is inside the measured DShot cycle as well. */
*mixer_module.a:*(.text.*MixingOutput6updateEv*)
*mixer_module.a:*(.text.*MixingOutput19updateSubscriptions*)
*mixer_module.a:*(.text.*MixingOutput21limitAndUpdateOutputs*)
*mixer_module.a:*(.text.*MixingOutput17output_limit_calc*)
*mixer_module.a:*(.text.*MixingOutput24output_limit_calc_single*)
*mixer_module.a:*(.text.*MixingOutput19actualFailsafeValue*)
*mixer_module.a:*(.text.*MixingOutput28setAndPublishActuatorOutputs*)
*mixer_module.a:*(.text.*MixingOutput24updateLatencyPerfCounter*)
*mixer_module.a:*(.text.*FunctionMotors*)
*mixer_module.a:*(.text.*ActuatorTest6update*)
*mixer_module.a:*(.text.*ActuatorTest14overrideValues*)
/* These counters execute on every DShot/control/sensor cycle. */
*libperf.a:*(.text.perf_begin .text.perf_end .text.perf_set_elapsed)
*libperf.a:*(.text.perf_count .text.perf_count_interval)
/* Do not spend ILM on orb message printing or the uorb top/status commands.
 * Keep the periodic C API wrappers and DeviceMaster topic lookup/advertise
 * paths explicitly; other uORB objects retain their existing placement. */
*libuORB.a:*(EXCLUDE_FILE (*uORB.cpp.obj *uORBDeviceMaster.cpp.obj) .text*)
*libuORB.a:uORB.cpp.obj(.text.orb_advertise* .text.orb_unadvertise*)
*libuORB.a:uORB.cpp.obj(.text.orb_publish* .text.orb_subscribe* .text.orb_unsubscribe*)
*libuORB.a:uORB.cpp.obj(.text.orb_copy* .text.orb_check* .text.orb_exists*)
*libuORB.a:uORB.cpp.obj(.text.orb_group_count* .text.orb_set_interval* .text.orb_get_interval* .text.orb_get_queue_size*)
/* Preserve shared C++ helpers instantiated in uORB.cpp (e.g. matrix Euler). */
*libuORB.a:uORB.cpp.obj(.text._Z*)
*libuORB.a:uORBDeviceMaster.cpp.obj(.text.*DeviceMaster13getDeviceNode*)
*libuORB.a:uORBDeviceMaster.cpp.obj(.text.*DeviceMaster19getDeviceNodeLocked*)
*libuORB.a:uORBDeviceMaster.cpp.obj(.text.*DeviceMaster9advertise*)
*drivers__device.a:*(.text .text*)
*drivers_gyroscope.a:*(.text .text*)
*drivers_accelerometer.a:*(.text .text*)
*(.text.sq_*)
*(.text.dq_*)
*riscv_saveusercontext.o*(.text .text*)
*riscv_swint.o*(.text .text*)
*riscv_mtimer.o*(.text .text*)
*riscv_blocktask.o*(.text .text*)
*riscv_reprioritizertr.o*(.text .text*)
*riscv_unblocktask.o*(.text .text*)
*riscv_idle.o*(.text .text*)
*riscv_doirq.o*(.text .text*)
*riscv_fpu.o*(.text .text*)
*riscv_fpucmp.o*(.text .text*)
*hpm_dma_mgr.o(.text .text*)
*(.text.dma_check_transfer_status)
*(.text.dma_mgr_isr_handler)
*(.text.hpm_dmainterrupt)
*(.text.hpm_gpio_interrupt)
*uorb_msgs.a:*(.text .text*)
/* D3: work_queue hot only — cold (print/status ~1.8KB) to FLASH */
*work_queue.a:*(.text.*WorkQueue*Run*)
*work_queue.a:*(.text.*WorkQueue*Attach*)
*work_queue.a:*(.text.*WorkQueue*Detach*)
*work_queue.a:*(.text.*WorkQueue*Add*)
*work_queue.a:*(.text.*WorkQueue*Remove*)
*work_queue.a:*(.text.*WorkQueue*FindOrCreate*)
*work_queue.a:*(.text.*WorkQueueC2*)
*work_queue.a:*(.text.*WorkQueueManagerRun*)
*work_queue.a:*(.text.*WorkItem*Schedule*)
*work_queue.a:*(.text.*WorkItem*Init*)
*work_queue.a:*(.text.*WorkItem*Deinit*)
*work_queue.a:*(.text.*WorkItem*C2*)
*work_queue.a:*(.text.*WorkItem*average_*)
*work_queue.a:*(.text.*WorkItemSingleShot*Run*)
*work_queue.a:*(.text.*WorkItemSingleShot*wait*)
*work_queue.a:*(.text.*WorkItemSingleShotC2*)
*work_queue.a:*(.text.*WorkQueueRunner*)
*work_queue.a:*(.text.*schedule_trampoline*)
*work_queue.a:*(.text.work_queue_main*)
*(*.text.l1c_dc_invalidate)
*(*.text.l1c_dc_writeback)
*(*.text.up_clean_dcache)
*(*.text.up_invalidate_dcache)
/* Preserve these libraries' existing methods/helpers, but leave their module
 * constructors (C1/C2) in Flash. Numeric member names and D0/D1/D2 remain in
 * ILM; this intentionally does not demote matrix temporary constructors. */
*vehicle_angular_velocity.a:*(.text .text._ZN12ModuleParams* .text._ZN4*)
*vehicle_angular_velocity.a:*(.text._ZNK* .text._ZTh*)
*vehicle_angular_velocity.a:*(.text._ZN7sensors22VehicleAngularVelocity[0-9D]*)
*modules__mc_att_control.a:*(.text .text.startup.* .text.mc_att_control_main)
*modules__mc_att_control.a:*(.text._ZN10ModuleBase* .text._ZN12ModuleParams* .text._ZN4*)
*modules__mc_att_control.a:*(.text._ZN6matrix* .text._ZN8StickYaw* .text._ZN19AttitudeControlMath*)
*modules__mc_att_control.a:*(.text._ZNK* .text._ZTh* .text._ZN26MulticopterAttitudeControl[0-9D]*)
*modules__mc_rate_control.a:*(.text .text.startup.* .text.mc_rate_control_main)
*modules__mc_rate_control.a:*(.text._ZN10ModuleBase* .text._ZN12ModuleParams* .text._ZN4*)
*modules__mc_rate_control.a:*(.text._ZNK* .text._ZTh* .text._ZN22MulticopterRateControl[0-9D]*)
/* D1: control_allocator hot only — cold (ctor/dtor/print ~4.1KB) to FLASH */
*modules__control_allocator.a:*(.text.*ControlAllocator*RunEv*)
*modules__control_allocator.a:*(.text.*ControlAllocator*update_*)
*modules__control_allocator.a:*(.text.*ControlAllocator*publish_*)
*modules__control_allocator.a:*(.text.*ControlAllocator*check_for_motor*)
*modules__control_allocator.a:*(.text.*ControlAllocator*parameters_updated*)
*modules__control_allocator.a:*(.text.*ControlAllocator*initEv*)
*modules__control_allocator.a:*(.text.*getStoppedMotors*)
*libgcc.a:*(.text .text*)
*libgeo.a:*(.text .text*)
*libsched.a:*(.text .text*)
*(.text.memset)
/* Mixer array copies compile to memmove even though its callers are in ILM. */
*(.text.memmove .text.memmove.*)
/* Called once per header/payload byte by the AXI-resident MAVLink sender. */
*modules__mavlink.a:*(.text.crc_accumulate .text.crc_accumulate.*)
/* Keep memcpy in Flash: c_startup's copy loops compile to memcpy calls,
 * including the vector/ILM copies before ILM code is initialized. */
*(.text.nxsem_get_value*)
*(.text.sem_getvalue*)
*(.text._ZN4cdevL9cdev_readEP4filePcj)
*(.text._ZN4cdev4CDev11poll_notifyEm)
*(.text._ZN4cdev4CDev15poll_notify_oneEP6pollfdm)
*(.text._ZN4cdevL10cdev_ioctlEP4fileim)
*(.text.modifyreg32)
*(.text.up_udelay)
*(.text.up_mdelay)

/* nav */
/* D2: vehicle_acceleration hot only — cold (ctor/dtor/start ~2.1KB) to FLASH */
*vehicle_acceleration.a:*(.text.*VehicleAcceleration*RunEv*)
*vehicle_acceleration.a:*(.text.*VehicleAcceleration*SensorSelectionUpdate*)
*vehicle_acceleration.a:*(.text.*VehicleAcceleration*CheckAndUpdateFilters*)
*vehicle_acceleration.a:*(.text.*VehicleAcceleration*SensorBiasUpdate*)
*vehicle_acceleration.a:*(.text.*VehicleAcceleration*ParametersUpdate*)
*vehicle_acceleration.a:*(.text.*LowPassFilter2p*apply*)

/* H: EKF innovation functions — per IMU sample (back from FLASH) */
*(.text.*ComputeBodyVelInnovVarH*)
*(.text.*ComputeDragXInnovVarAndH*)
*(.text.*ComputeDragYInnovVarAndH*)
*(.text.*ComputeSideslipInnov*)
*(.text.*ComputeFlowYInnovVarAndH*)
/* J: conversion.a rotate — per IMU sample sensor rotation */
*conversion.a:*(.text*)
/* B3: land_detector Run() + _update_* — per cycle */
*modules__land_detector.a:*(.text.*LandDetector3RunEv*)
*modules__land_detector.a:*(.text.*MulticopterLandDetector14_update*)
/* ISR/delay — moved from AXI */
*hpm_irq.o*(.text*)
*hpm_delay.o*(.text*)
/* RateControl — inner loop hot, moved from AXI */
*RateControl.a:*(.text .text*)
/* PositionControl has a 15-character mangled class name. Keep the periodic
 * core here rather than overflowing AXI SRAM; include const getters/clones. */
*PositionControl.a:*(.text._ZN15PositionControl6updateEf*)
*PositionControl.a:*(.text._ZN15PositionControl16_velocityControlEf*)
*PositionControl.a:*(.text._ZN15PositionControl16_positionControlEv*)
*PositionControl.a:*(.text._ZN15PositionControl20_accelerationControlEv*)
*PositionControl.a:*(.text._ZN15PositionControl11_inputValidEv*)
*PositionControl.a:*(.text._ZN15PositionControl8setStateE*)
*PositionControl.a:*(.text._ZN15PositionControl17updateHoverThrustEf*)
*PositionControl.a:*(.text._ZN15PositionControl16setInputSetpointE*)
*PositionControl.a:*(.text._ZN15PositionControl17setVelocityLimitsE*)
*PositionControl.a:*(.text._ZN15PositionControl15setThrustLimitsE*)
*PositionControl.a:*(.text._ZNK15PositionControl19getAttitudeSetpointE*)
*PositionControl.a:*(.text._ZNK15PositionControl24getLocalPositionSetpointE*)
/* AttitudeControl + EKF2Utility — moved from AXI, inner loop */
*AttitudeControl.a:*(.text*)
*EKF2Utility.a:*(.text*)
/* vehicle_air_data hot — per cycle */
*vehicle_air_data.a:*(.text.*VehicleAirData3Run*)
*vehicle_air_data.a:*(.text.*VehicleAirData16ParametersUpdate*)

/* modules brought from FLASH */
*vehicle_gps_position.a:*(.text.*RunEv*)
*vehicle_gps_position.a:*(.text.*ParametersUpdate*)
*modules__mc_hover_thrust_estimator.a:*(.text.*RunEv*)
*modules__rc_update.a:*(.text.*RunEv*)
*modules__manual_control.a:*(.text .text.startup.* .text.manual_control_main)
*modules__manual_control.a:*(.text._ZN10ModuleBase* .text._ZN12ModuleParams* .text._ZN3px4* .text._ZN4*)
*modules__manual_control.a:*(.text._ZN10MovingDiff* .text._ZN21ManualControlSelector*)
*modules__manual_control.a:*(.text._ZN36do_not_explicitly_use_this_namespace* .text._ZNK* .text._ZTh*)
*modules__manual_control.a:*(.text._ZN13ManualControl[0-9D]*)
*hysteresis.a:*(.text*)

*libarch_spi.a:*(.text .text*)

/* Keep these additional SDK hot paths after the existing ILM selections,
 * rather than inserting them ahead of the timing-sensitive DShot code. */
*(.text.hpm_spi_setup_dma_transfer .text.hpm_spi_setup_dma_transfer.*)
*(.text.spi_master_get_default_control_config .text.spi_master_get_default_control_config.*)
*(.text.spi_wait_for_idle_status .text.spi_wait_for_idle_status.*)

/* Per-transfer TX/RX DMA setup called by the SPI SDK entry above. These are
 * defined in libarch, so libarch_dshot's .text.dma_* rule does not cover them. */
*(.text.dma_default_handshake_config .text.dma_default_handshake_config.*)
*(.text.dma_setup_handshake .text.dma_setup_handshake.*)
*(.text.dma_default_channel_config .text.dma_default_channel_config.*)
*(.text.dma_setup_channel .text.dma_setup_channel.*)

/* Measured MAVLink TX loop: about 274 Hz. Keep the recurring bandwidth
 * scan and per-packet send envelope in ILM, after the existing hot paths. */
*modules__mavlink.a:*(.text._ZN7Mavlink16update_rate_multEv*)
*modules__mavlink.a:*(.text._ZN7Mavlink10send_startEi*)
*modules__mavlink.a:*(.text._ZN7Mavlink11send_finishEv*)
*modules__mavlink.a:*(.text._ZN7Mavlink15get_free_tx_bufEv*)
*modules__mavlink.a:*(.text.*MavlinkStream12get_size_avgEv*)
*modules__mavlink.a:*(.text.*MavlinkStream10const_rateEv*)

/* Virtual accessors reached by the configured Onboard stream scan. Select
 * these small methods rather than moving complete stream implementations. */
*modules__mavlink.a:*(.text.*MavlinkStreamHeartbeat8get_sizeEv* .text.*MavlinkStreamHeartbeat10const_rateEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamStatustext8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamCommandLong8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamTimesync8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamCameraTrigger8get_sizeEv* .text.*MavlinkStreamCameraTrigger10const_rateEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamHighresIMU8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamLocalPositionNED8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamAttitude8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamAltitude8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamDistanceSensor8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamESCInfo8get_sizeEv* .text.*MavlinkStreamESCStatus8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamMountOrientation8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamObstacleDistance8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamOdometry8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamADSBVehicle8get_sizeEv* .text.*MavlinkStreamADSBVehicle10const_rateEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamAttitudeQuaternion8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamAttitudeTarget8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamAvailableModes8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamBatteryStatus8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamCameraImageCaptured8get_sizeEv* .text.*MavlinkStreamCameraImageCaptured10const_rateEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamCurrentMode8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamEfiStatus8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamEstimatorStatus8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamExtendedSysState8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamGimbalDeviceAttitudeStatus8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamGimbalDeviceSetAttitude8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamGimbalManagerStatus8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamGlobalPositionInt8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamGPS2Raw8get_sizeEv* .text.*MavlinkStreamGPSRawInt8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamGpsGlobalOrigin8get_sizeEv* .text.*MavlinkStreamGPSStatus8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamHomePosition8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamHygrometerSensor8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamNavControllerOutput8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamOpenDroneIdLocation8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamOpenDroneIdSystem8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamOpenDroneIdArmStatus8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamOpticalFlowRad8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamOrbitStatus8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamPing8get_sizeEv* .text.*MavlinkStreamPing10const_rateEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamPositionTargetGlobalInt8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamPositionTargetLocalNed8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamRawRpm8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamRCChannels8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamScaledPressure8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamServoOutputRaw*8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamSysStatus8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamSystemTime8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamTimeEstimateToTarget8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamVFRHUD8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamVibration8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamWindCov8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamDebug8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamDebugFloatArray8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamDebugVect8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamNamedValueFloat8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamLinkNodeStatus8get_sizeEv*)
*modules__mavlink.a:*(.text.*MavlinkStreamFuelStatus8get_sizeEv*)

/* Recurring MAVLink management and command traffic: TX loop checks run at
 * about 274 Hz; this setup receives COMMAND_LONG at about 90 Hz. Move the
 * actual long-command handler/template, not all optional message handlers. */
*modules__mavlink.a:*(.text._ZN7Mavlink12handleStatusEv*)
*modules__mavlink.a:*(.text._ZN7Mavlink29check_requested_subscriptionsEv*)
*modules__mavlink.a:*(.text._ZN7Mavlink29handleAndGetCurrentCommandAckEv*)
*modules__mavlink.a:*(.text._ZN15MavlinkReceiver27handle_message_command_longE*)
*modules__mavlink.a:*(.text._ZN15MavlinkReceiver27handle_message_command_bothI24__mavlink_command_long_t*)

/* Commander repeatedly executes this monitor/dispatch loop. Constructors,
 * command-line handlers and the large optional command switch stay in Flash. */
*modules__commander.a:*(.text._ZN9Commander3runEv*)

/* Shared arithmetic leaves reached from RAM-resident output prediction,
 * control and telemetry paths. Select operations/dimensions explicitly:
 * broad matrix class globs would also collect larger/unused instantiations. */
*(.text._ZN6matrix6MatrixIfLj3ELj1EEC[12]ERKS1_*)
*(.text._ZN6matrix6MatrixIfLj3ELj1EEC[12]EPKf*)
*(.text._ZN6matrix6MatrixIfLj3ELj1EEaSERKS1_*)
*(.text._ZN6matrix6MatrixIfLj3ELj1EEpLERKS1_*)
*(.text._ZN6matrix6MatrixIfLj3ELj1EEmIERKS1_*)
*(.text._ZN6matrix6MatrixIfLj3ELj1EEdVEf*)
*(.text._ZN6matrix6MatrixIfLj3ELj1EE7setZeroEv*)
*(.text._ZNK6matrix6MatrixIfLj3ELj1EEmlEf*)
*(.text._ZNK6matrix6MatrixIfLj3ELj1EEdvEf*)
*(.text._ZNK6matrix6MatrixIfLj3ELj1EEmiERKS1_*)
*(.text._ZNK6matrix6MatrixIfLj3ELj1EEplERKS1_*)
*(.text._ZNK6matrix6MatrixIfLj3ELj1EE5emultERKS1_*)
*(.text._ZNK6matrix6MatrixIfLj3ELj1EE11isAllFiniteEv*)
*(.text._ZNK6matrix6MatrixIfLj3ELj1EE6copyToEPf*)
*(.text._ZNK6matrix7Vector3IfEmlEf*)
*(.text._ZNK6matrix7Vector3IfEmiES1_*)
*(.text._ZNK6matrix7Vector3IfEplES1_*)
*(.text._ZNK6matrix7Vector3IfEngEv*)
*(.text._ZNK6matrix7Vector3IfE5crossERKNS_6MatrixIfLj3ELj1EEE*)
*(.text._ZNK6matrix6VectorIfLj3EE4normEv*)
*(.text._ZNK6matrix6VectorIfLj3EE3dotERKNS_6MatrixIfLj3ELj1EEE*)
*(.text._ZN6matrix6VectorIfLj3EE9normalizeEv*)
*(.text._ZNK6matrix10QuaternionIfEmlERKS1_*)
*(.text._ZN6matrix5EulerIfEC[12]ERKNS_10QuaternionIfEE*)

/* Shared 3D rotation continuation: RAM output-prediction/attitude paths
 * still call these Flash leaves. Select exact operations, not whole classes. */
*(.text._ZNK6matrix6MatrixIfLj3ELj3EEmlILj1EE*)
*(.text._ZN6matrix6MatrixIfLj3ELj3EEaSERKS1_*)
*(.text._ZN6matrix6MatrixIfLj4ELj1EEaSERKS1_*)
*(.text._ZN6matrix6MatrixIfLj4ELj1EEC[12]ERKS1_*)
*(.text._ZN6matrix6MatrixIfLj4ELj1EEC[12]EPKf*)
*(.text._ZN6matrix6MatrixIfLj4ELj1EEC[12]Ev*)
*(.text._ZNK6matrix6MatrixIfLj4ELj1EE6copyToEPf*)
*(.text._ZNK6matrix6VectorIfLj4EE3dotERKNS_6MatrixIfLj4ELj1EEE*)
*(.text._ZN6matrix6VectorIfLj4EE9normalizeEv*)
*(.text._ZNK6matrix6VectorIfLj4EE4unitEv*)
*(.text._ZN6matrix3DcmIfEC[12]ERKNS_10QuaternionIfEE*)
*(.text._ZN6matrix9AxisAngleIfEC[12]ERKNS_10QuaternionIfEE*)
*(.text._ZN6matrix10QuaternionIfEC[12]ERKNS_9AxisAngleIfEE*)
*(.text._ZN6matrix10QuaternionIfEC[12]ERKNS_7Vector3IfEES5_f*)
*(.text._ZNK6matrix10QuaternionIfE8inversedEv*)

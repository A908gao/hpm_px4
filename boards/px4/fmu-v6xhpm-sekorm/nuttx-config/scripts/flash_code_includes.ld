/* These lifecycle/diagnostic paths are selected before the ILM/AXI globs.
 * Keep periodic Run/update/fusion/prediction, sensor IO and MAVLink data
 * streams in their RAM sections. No function is removed or rate changed. */

/* Free ILM occupied by broad libsched/device/work-queue selections. These
 * are boot, task construction or diagnostic paths, not context switching,
 * interrupt dispatch, semaphore operations or the work-queue run loop. */
*libsched.a:*(.text.nx_start .text.nx_bringup .text.nxtask_create .text.nxtask_init)
*libsched.a:*(.text.nxtask_setup* .text.nxtask_assign_pid* .text.nx_pthread_create)
*libsched.a:*(.text.pthread_create .text.pthread_start .text.pthread_setup_scheduler)
*libsched.a:*(.text.task_create .text.kthread_create .text.task_spawn)
*libsched.a:*(.text.group_setup* .text.group_initialize .text.group_allocate)
*libsched.a:*(.text.env_* .text.getenv .text.setenv .text.unsetenv .text.clearenv)
*libuORB.a:*(.text.*MessageFormatReader* .text.*DeviceNode*print_statistics*)
*work_queue.a:*(.text.*WorkQueueFindOrCreate* .text.*WorkQueueManagerRun* .text.*WorkQueueRunner*)
*work_queue.a:*(.text.work_queue_main* .text.*WorkItem*average_*)
*libarch_hrt.a:*(.text.hrt_init)
*riscv_mtimer.o*(.text.riscv_mtimer_initialize)
*libarch_spi.a:*(.text.hpm_spiinitialize .text.board_control_spi_sensors_power)
*hpm_dma_mgr.o(.text.dma_mgr_init .text.dma_mgr_reserve* .text.dma_mgr_request*)
*hpm_dma_mgr.o(.text.dma_mgr_release* .text.dma_mgr_install* .text.dma_mgr_enable_dma_irq_with_priority)

*modules__manual_control.a:*(.text.*print_status* .text.*print_usage* .text.*task_spawn* .text.*ManualControlD[012]* .text.manual_control_main)
*modules__mc_att_control.a:*(.text.*print_usage* .text.*task_spawn* .text.*MulticopterAttitudeControl4initEv .text.*MulticopterAttitudeControlD[012]* .text.mc_att_control_main)
*modules__mc_rate_control.a:*(.text.*print_usage* .text.*task_spawn* .text.*MulticopterRateControl4initEv .text.*MulticopterRateControlD[012]* .text.mc_rate_control_main)
*modules__manual_control.a:*(.text.*ModuleBase*4main* .text.*ModuleBase*12stop_command* .text.*ModuleBase*14status_command* .text.*ModuleBase*12print_status*)
*modules__mc_att_control.a:*(.text.*ModuleBase*4main* .text.*ModuleBase*12stop_command* .text.*ModuleBase*14status_command* .text.*ModuleBase*12print_status*)
*modules__mc_rate_control.a:*(.text.*ModuleBase*4main* .text.*ModuleBase*12stop_command* .text.*ModuleBase*14status_command* .text.*ModuleBase*12print_status*)
*vehicle_angular_velocity.a:*(.text.*VehicleAngularVelocity*PrintStatus* .text.*VehicleAngularVelocityD[012]*)
*vehicle_angular_velocity.a:*(.text.*VehicleAngularVelocity*Start* .text.*VehicleAngularVelocity*Stop*)
*modules__control_allocator.a:*(.text.*ControlAllocator4initEv .text.*ControlAllocator18parameters_updated*)
*modules__control_allocator.a:*(.text.*ControlAllocator27update_effectiveness_source* .text.*ControlAllocator24update_allocation_method*)

*modules__ekf2.a:*(.text.*EKF2C[12]* .text.*EKF2D[012]*)
*modules__ekf2.a:*(.text.*EKF2SelectorC[12]* .text.*EKF2SelectorD[012]*)
*modules__ekf2.a:*(.text.*print_status* .text.*print_usage* .text.*task_spawn* .text.*custom_command*)
*modules__ekf2.a:*(.text.*AdvertiseTopics* .text.*multi_init* .text.ekf2_main*)

*vehicle_imu.a:*(.text.*VehicleIMUC[12]* .text.*VehicleIMUD[012]*)
*vehicle_imu.a:*(.text.*print_status* .text.*print_usage*)
*modules__sensors.a:*(.text.*VotedSensorsUpdateC[12]* .text.*VotedSensorsUpdateD[012]*)

*modules__mc_pos_control.a:*(.text.*MulticopterPositionControlC[12]* .text.*MulticopterPositionControlD[012]*)
*modules__mc_pos_control.a:*(.text.*print_status* .text.*print_usage* .text.*task_spawn* .text.*custom_command*)
*modules__mc_pos_control.a:*(.text.*parameters_update*)
*modules__flight_mode_manager.a:*(.text.*FlightModeManagerC[12]* .text.*FlightModeManagerD[012]*)
*modules__flight_mode_manager.a:*(.text.*print_status* .text.*print_usage* .text.*task_spawn* .text.*custom_command*)

/* Parameter lookup stays hot; saving/resetting and bookkeeping are cold. */
*parameters.a:*(.text.param_reset* .text.param_value_unsaved* .text.param_count_used*)
*parameters.a:*(.text._GLOBAL__sub_I_param_count*)

/* Event-driven/version/calibration and low-rate status streams. Leave the
 * transport, dispatch, stream scheduler and attitude/IMU/ESC send path hot. */
*modules__mavlink.a:*(.text.*MavlinkReceiver16start_trampoline*)
*modules__mavlink.a:*(.text.*MavlinkReceiver16updateParamsImpl*)
*modules__mavlink.a:*(.text.*MavlinkStreamAutopilotVersion4send* .text.*MavlinkStreamProtocolVersion4send*)
*modules__mavlink.a:*(.text.*MavlinkStreamComponentInformation4send* .text.*MavlinkStreamComponentMetadata4send*)
*modules__mavlink.a:*(.text.*MavlinkStreamHighLatency24send* .text.*MavlinkStreamStorageInformation4send*)
*modules__mavlink.a:*(.text.*MavlinkStreamMagCalReport4send* .text.*MavlinkStreamHomePosition4send*)
*modules__mavlink.a:*(.text.*MavlinkStreamSysStatus4send* .text.*MavlinkStreamBatteryInfo4send*)
*modules__mavlink.a:*(.text.*MavlinkStreamBatteryStatus4send* .text.*MavlinkStreamHeartbeat4send*)

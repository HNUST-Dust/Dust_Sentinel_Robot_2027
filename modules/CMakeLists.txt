# 用户层 modules 装配 — 门禁 DUST_MOD_DEV_XXX
# 本文件由 project/CMakeLists.txt 的 add_subdirectory(${APP_MODULES}) 引入
#
# 新增内容时照这块追加：
#
# if(CONFIG_DUST_MOD_DEV_XXX)
# 	target_sources(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/xxx/xxx.cpp)
# 	target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/xxx)
# endif()

if(CONFIG_DUST_SVC_REMOTE)
	target_sources(app PRIVATE
		${CMAKE_CURRENT_SOURCE_DIR}/remotes/remote_map_dr16.cpp
		${CMAKE_CURRENT_SOURCE_DIR}/remotes/remote_map_sbus.cpp
	)
	target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/remotes)
endif()

if(CONFIG_DUST_MOD_DEV_CHASSIS)
	target_sources(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/chassis/chassis.cpp)
	target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/chassis)
endif()

if(CONFIG_DUST_MOD_DEV_FRICTION)
	target_sources(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/friction/friction.cpp)
	target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/friction)
endif()

if(CONFIG_DUST_MOD_DEV_FEEDER)
	target_sources(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/feeder/feeder.cpp)
	target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/feeder)
endif()

if(CONFIG_DUST_MOD_DEV_GIMBAL)
	target_sources(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/gimbal/gimbal.cpp)
	target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/gimbal)
endif()

if(CONFIG_DUST_MOD_DEV_IMU_RAW)
	target_sources(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/imu/imu_raw.cpp)
	target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/imu)
endif()

if(CONFIG_DUST_MOD_BOOT_CONFIRM)
	target_sources(app PRIVATE
		${CMAKE_CURRENT_SOURCE_DIR}/boot_confirm/boot_confirm.cpp
		${CMAKE_CURRENT_SOURCE_DIR}/../../../../Zephyr_HPMicro/sdk_env/hpm_sdk/drivers/src/hpm_ewdg_drv.c
	)
	target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/boot_confirm)
endif()

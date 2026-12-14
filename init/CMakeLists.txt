# 用户层 init 装配 — 门禁 DUST_INIT_XXX
# 本文件由 project/CMakeLists.txt 的 add_subdirectory(${APP_INIT}) 引入
#
# 新增内容时照这块追加：
#
# if(CONFIG_DUST_INIT_XXX)
# 	target_sources(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/xxx/xxx.cpp)
# 	target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/xxx)
# endif()

if(CONFIG_DUST_INIT_CAN_RX_IRQ)
	target_sources(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/irq/Irq_handlers.cpp)
	target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/irq)
	zephyr_linker_sources(ROM_SECTIONS ../cmd/linker/can_rx.ld)
endif()

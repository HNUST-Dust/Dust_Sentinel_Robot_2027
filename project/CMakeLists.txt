cmake_minimum_required(VERSION 3.20.0)

# ============================================================================
#
# 路径规划
#
# ============================================================================

# 当前项目（<用户区>/project）
set(PROJECT_ROOT 	"${CMAKE_CURRENT_SOURCE_DIR}/..")              # <用户区>/
# 子树（zephyr_user，架构层）
set(ZEPHYR_USER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../zephyr_user")
set(FW_ROOT         "${ZEPHYR_USER_DIR}/framework")
set(MIDLAYER_ROOT   "${ZEPHYR_USER_DIR}/midlayer")
set(BOTTOM_ROOT     "${ZEPHYR_USER_DIR}/zephyr")                    # 底层（不可用 ZEPHYR_ROOT，与 CMake 保留变量冲突）
# 用户工作区内部目录（用户层，framework 六模块平铺用户区根）
set(APP_ALGORITHM   "${PROJECT_ROOT}/algorithm")                   # <用户区>/algorithm
set(APP_CMD         "${PROJECT_ROOT}/cmd")                         # <用户区>/cmd
set(APP_DRIVERS     "${PROJECT_ROOT}/drivers")                     # <用户区>/drivers
set(APP_INIT        "${PROJECT_ROOT}/init")                        # <用户区>/init
set(APP_MODULES     "${PROJECT_ROOT}/modules")                     # <用户区>/modules
set(APP_TOPIC       "${PROJECT_ROOT}/topic")                       # <用户区>/topic
set(APP_THREAD      "${CMAKE_CURRENT_SOURCE_DIR}/thread")          # <用户区>/project/thread/

# 业务门禁符号
set(CONFIG_SYM PRJ_MAIN)

# ============================================================================
#
# Zephyr 树自带
#
# ============================================================================

# 板级 overlay / conf / board.cmake
if(NOT DEFINED BOARD_CFG)
  	set(BOARD_CFG ${BOARD})
endif()

file(GLOB OVERLAY_FILES  ${CMAKE_CURRENT_SOURCE_DIR}/boards/*/${BOARD_CFG}/${BOARD}.overlay)
if(OVERLAY_FILES)
  	list(POP_FRONT OVERLAY_FILES DTC_OVERLAY_FILE)
endif()

file(GLOB PRJ_CONF_FILES ${CMAKE_CURRENT_SOURCE_DIR}/boards/*/${BOARD_CFG}/${BOARD}.conf)
if(PRJ_CONF_FILES)
  	list(POP_FRONT PRJ_CONF_FILES EXTRA_CONF_FILE)
endif()

file(GLOB BOARD_CMAKE   ${CMAKE_CURRENT_SOURCE_DIR}/boards/*/${BOARD_CFG}/board.cmake)
if(BOARD_CMAKE)
  	include(${BOARD_CMAKE})
endif()

# Zephyr SDK
if(DEFINED ENV{ZEPHYR_SDK_INSTALL_DIR})
  	set(ZEPHYR_SDK_INSTALL_DIR "$ENV{ZEPHYR_SDK_INSTALL_DIR}" CACHE PATH "" FORCE)
else()
  	set(ZEPHYR_SDK_INSTALL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../zephyr-sdk-0.16.8" CACHE PATH "")
endif()

# ============================================================================
#
# 子树模块（zephyr_user：framework / cmsis / zephyr_user/drivers）
#
# ============================================================================

# SDK glue（HPM 平台可选）
if(DEFINED ENV{SDK_GLUE_DIR})
  	set(SDK_GLUE_DIR "$ENV{SDK_GLUE_DIR}")
else()
  	set(SDK_GLUE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../../Zephyr_HPMicro/sdk_glue")
endif()
if(DEFINED ENV{SDK_GLUE_USER_DIR})
  	set(SDK_GLUE_USER_DIR "$ENV{SDK_GLUE_USER_DIR}")
else()
  	set(SDK_GLUE_USER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../../Zephyr_HPMicro/sdk_glue_user")
endif()

# BOARD_ROOT / SOC_ROOT / DTS_ROOT 指向 zephyr/（底层）
list(APPEND BOARD_ROOT "${BOTTOM_ROOT}")
list(APPEND DTS_ROOT   "${BOTTOM_ROOT}")
list(APPEND DTS_ROOT   "${BOTTOM_ROOT}/dts")
if(EXISTS "${SDK_GLUE_DIR}")
  	# 用户层与官方并存：同名板卡在用户层加 u 前缀（如 uhpm6e00evk），两边都能构建
  	list(APPEND BOARD_ROOT "${SDK_GLUE_USER_DIR}")
  	list(APPEND SOC_ROOT   "${SDK_GLUE_USER_DIR}")
  	list(APPEND DTS_ROOT   "${SDK_GLUE_USER_DIR}")
  	list(APPEND DTS_ROOT   "${SDK_GLUE_USER_DIR}/dts")
  	list(APPEND BOARD_ROOT "${SDK_GLUE_DIR}")
  	list(APPEND SOC_ROOT   "${SDK_GLUE_DIR}")
  	list(APPEND DTS_ROOT   "${SDK_GLUE_DIR}")
  	list(APPEND DTS_ROOT   "${SDK_GLUE_DIR}/dts")
endif()

# 外来模块加载（module.yml 自动加载 Kconfig）
set(ZEPHYR_EXTRA_MODULES
  "${FW_ROOT}"
  "${MIDLAYER_ROOT}"
  "${BOTTOM_ROOT}/platform/cmsis"
  "${BOTTOM_ROOT}/drivers"
)
# sdk_glue 仅存在时加入——st 板卡无 HPM 树
if(EXISTS "${SDK_GLUE_DIR}")
  list(PREPEND ZEPHYR_EXTRA_MODULES "${SDK_GLUE_DIR}")
endif()
# 用户层 HPM 覆盖模块（只带 drivers，不重复 soc/boards/dts）
if(EXISTS "${SDK_GLUE_USER_DIR}/zephyr/module.yml")
  list(APPEND ZEPHYR_EXTRA_MODULES "${SDK_GLUE_USER_DIR}")
endif()

# 用户工作区模块（用户层六模块；目录空时跳过，填内容后自动加载）
foreach(_app IN ITEMS ${APP_ALGORITHM} ${APP_CMD} ${APP_DRIVERS} ${APP_INIT} ${APP_MODULES} ${APP_TOPIC})
  if(EXISTS "${_app}/CMakeLists.txt")
    list(APPEND ZEPHYR_EXTRA_MODULES "${_app}")
  endif()
endforeach()

# ============================================================================
#
# 接入 Zephyr 构建系统（必须在全部模块加载之后、任何 app 装配之前）
#
# ============================================================================

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(my_project)

# ============================================================================
#
# 装配子树架构（framework 各层 + zephyr_user/drivers）
#
# ============================================================================

if(CONFIG_${CONFIG_SYM})
  	# 三层各自自包含：每层根 CMakeLists 负责自己的子目录，本文件只管顺序
  	# binary 目录名不能叫 zephyr（Zephyr 自己占用 build/zephyr）
  	add_subdirectory(${BOTTOM_ROOT}   ${CMAKE_CURRENT_BINARY_DIR}/bottom)
  	add_subdirectory(${MIDLAYER_ROOT} ${CMAKE_CURRENT_BINARY_DIR}/midlayer)
  	add_subdirectory(${FW_ROOT}       ${CMAKE_CURRENT_BINARY_DIR}/framework)
endif()

# 业务源码与系统入口（main() 由架构层 init 提供，业务项目不再有 src/）
target_include_directories(app PRIVATE
  	${FW_ROOT}/init
  	${FW_ROOT}/cmd
)

# 板卡专属全局 include（由 boards/<board>/board.cmake 的 BOARD_GLOBAL_INCLUDES 提供）
foreach(_dir IN LISTS BOARD_GLOBAL_INCLUDES)
  	zephyr_include_directories(${_dir})
endforeach()
target_compile_options(app PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-fno-threadsafe-statics>)

# 编译期自动注入 Git 版本与短 Hash（供 TxPDO 上报上位机）
set(_fw_version "0x00000000")
set(_git_hash   "0x00000000")
find_package(Git QUIET)
if(GIT_FOUND)
  execute_process(
    COMMAND ${GIT_EXECUTABLE} rev-parse --short=8 HEAD
    WORKING_DIRECTORY ${PROJECT_ROOT}
    OUTPUT_VARIABLE _raw_hash
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  if(_raw_hash MATCHES "^[0-9a-fA-F]+$")
    set(_git_hash "0x${_raw_hash}")
  endif()

  execute_process(
    COMMAND ${GIT_EXECUTABLE} status --porcelain
    WORKING_DIRECTORY ${PROJECT_ROOT}
    OUTPUT_VARIABLE _git_dirty
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  set(_dirty_bit 0)
  if(NOT "${_git_dirty}" STREQUAL "")
    set(_dirty_bit 1)
  endif()

  execute_process(
    COMMAND ${GIT_EXECUTABLE} describe --tags --abbrev=0
    WORKING_DIRECTORY ${PROJECT_ROOT}
    OUTPUT_VARIABLE _raw_tag
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  if(_raw_tag MATCHES "^v?([0-9]+)\\.([0-9]+)\\.([0-9]+)")
    math(EXPR _ver_num "(${_dirty_bit} << 24) | (${CMAKE_MATCH_1} << 16) | (${CMAKE_MATCH_2} << 8) | ${CMAKE_MATCH_3}" OUTPUT_FORMAT HEXADECIMAL)
    set(_fw_version "${_ver_num}")
  elseif(_dirty_bit EQUAL 1)
    set(_fw_version "0x01000000")
  endif()
endif()
target_compile_definitions(app PRIVATE
  APP_FW_VERSION=${_fw_version}U
  APP_GIT_HASH=${_git_hash}U
)

# 装配用户工作区（用户层六模块 + thread；目录空时跳过）
if(CONFIG_${CONFIG_SYM})
  	add_subdirectory(${APP_THREAD})
  	foreach(_app IN ITEMS ${APP_ALGORITHM} ${APP_CMD} ${APP_DRIVERS} ${APP_INIT} ${APP_MODULES} ${APP_TOPIC})
    	if(EXISTS "${_app}/CMakeLists.txt")
      		get_filename_component(_name "${_app}" NAME)
      		add_subdirectory(${_app} ${CMAKE_CURRENT_BINARY_DIR}/${_name})
    	endif()
  	endforeach()
endif()

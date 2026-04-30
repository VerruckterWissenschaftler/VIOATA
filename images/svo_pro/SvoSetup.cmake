SET(CMAKE_BUILD_TYPE Release) # Release, RelWithDebInfo
#SET(CMAKE_BUILD_TYPE Debug) # Release, RelWithDebInfo
SET(CMAKE_VERBOSE_MAKEFILE OFF)

# user build settings
SET(USE_LOOP_CLOSING FALSE)   # compile-time removal of LC code — never needed on Pi
SET(USE_GLOBAL_MAP FALSE)

# Set definitions
IF(USE_LOOP_CLOSING)
  ADD_DEFINITIONS(-DSVO_LOOP_CLOSING)
ENDIF()

IF(USE_GLOBAL_MAP)
  ADD_DEFINITIONS(-DSVO_GLOBAL_MAP)
ENDIF()

ADD_DEFINITIONS(-DSVO_USE_ROS)
ADD_DEFINITIONS(-DSVO_USE_OPENGV)
ADD_DEFINITIONS(-DSVO_DEPTHFILTER_IN_REPROJECTOR)

#############################################################################
# Set build flags
SET(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pthread -Wall -Werror -D_LINUX -D_REENTRANT -Wno-unused-variable -Wno-unused-but-set-variable -Wno-unknown-pragmas -Wno-unused-but-set-parameter -Wno-int-in-bool-context -Wno-maybe-uninitialized -Wno-unused-function")

IF(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  # ARM64: NEON is always available on AArch64. Arch/tune flags are passed
  # from the Dockerfile via CMAKE_CXX_FLAGS_RELEASE so no -march here.
  ADD_DEFINITIONS(-DHAVE_FAST_NEON)
  ADD_DEFINITIONS(-D__ARM_NEON__)
ELSEIF(DEFINED ENV{ARM_ARCHITECTURE})
  # ARMv7 (e.g. Odroid)
  SET(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -mfpu=neon -march=armv7-a")
  ADD_DEFINITIONS(-DHAVE_FAST_NEON)
ELSE()
  # x86_64 — arch/tune flags also passed from Dockerfile
  SET(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -mmmx -msse -msse2 -msse3 -mssse3 -mno-avx")
ENDIF()

SET(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++14")
# Note: CMAKE_CXX_FLAGS_RELEASE (-O3 etc.) is set via Dockerfile cmake-args
# so they apply to the whole workspace, not just SVO packages.

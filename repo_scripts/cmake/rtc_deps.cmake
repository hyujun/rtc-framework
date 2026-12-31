# rtc_deps.cmake — every C++ package's one entry to the source-built dependencies
# (fmt · mimalloc · coal · pinocchio · aligator in <rtc_ws>/deps/stack).
#
# Included right after project() by relative path, before any find_package():
#
#   include("${CMAKE_CURRENT_SOURCE_DIR}/../repo_scripts/cmake/rtc_deps.cmake")
#
# These libraries pass Eigen objects to each other and to this workspace, so all
# of them have to come from ONE build. The ROS distribution ships its own coal
# and pinocchio (its Python bindings use them); a tree that finds those by a
# cached *_DIR or by search order mixes two builds without a word. Hence:
#
#   * the prefix's stamp, written last by build_deps.sh, says which build it
#     holds; without it, or with one made from another deps.repos, configure stops
#   * each <dep>_DIR is forced into the cache, over what an older tree cached
#   * a package installs the variant it was built for, and configure stops on an
#     upstream package of another variant (rtc_deps_check_upstream below)
#
# Sets RTC_DEPS_PREFIX and what the stamp sets (RTC_DEPS_VARIANT, ...).
include_guard(DIRECTORY)

get_filename_component(RTC_DEPS_PREFIX "${CMAKE_CURRENT_LIST_DIR}/../../../../deps/stack" ABSOLUTE)
set(_rtc_deps_repos "${CMAKE_CURRENT_LIST_DIR}/../../deps.repos")
set(_rtc_deps_stamp "${RTC_DEPS_PREFIX}/rtc_deps_stamp.cmake")
set(_rtc_deps_fix "Run repo_scripts/scripts/build_deps.sh, then build again.")

if(NOT EXISTS "${_rtc_deps_stamp}")
  message(FATAL_ERROR
    "The source-built dependencies are missing or incomplete: no ${_rtc_deps_stamp}. ${_rtc_deps_fix}")
endif()
include("${_rtc_deps_stamp}")

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_rtc_deps_repos}")
file(SHA256 "${_rtc_deps_repos}" _rtc_deps_repos_sha256)
if(NOT _rtc_deps_repos_sha256 STREQUAL "${RTC_DEPS_REPOS_SHA256}")
  message(FATAL_ERROR
    "${RTC_DEPS_PREFIX} was built from another deps.repos than this checkout's. ${_rtc_deps_fix}")
endif()

foreach(_dep fmt mimalloc coal pinocchio aligator)
  file(GLOB _rtc_dep_dir LIST_DIRECTORIES true
    "${RTC_DEPS_PREFIX}/lib/cmake/${_dep}" "${RTC_DEPS_PREFIX}/lib/cmake/${_dep}-*")
  list(LENGTH _rtc_dep_dir _n)
  if(NOT _n EQUAL 1)
    message(FATAL_ERROR
      "${_dep}: expected one CMake package under ${RTC_DEPS_PREFIX}/lib/cmake, found ${_n}. ${_rtc_deps_fix}")
  endif()
  set(${_dep}_DIR "${_rtc_dep_dir}" CACHE PATH "source-built (rtc_deps.cmake)" FORCE)
endforeach()

# A dependency's own find_dependency() calls, and headers reached through the
# distribution's include directory, which holds its coal and pinocchio too.
list(PREPEND CMAKE_PREFIX_PATH "${RTC_DEPS_PREFIX}")
include_directories(BEFORE SYSTEM "${RTC_DEPS_PREFIX}/include")

# What is linked by path is found by path: without setup_env.sh the loader
# would not look into the prefix.
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH ON)

# How the variant is compiled — the same options its dependencies were built with.
separate_arguments(_rtc_deps_cxx UNIX_COMMAND "${RTC_DEPS_CXX_FLAGS}")
separate_arguments(_rtc_deps_link UNIX_COMMAND "${RTC_DEPS_LINK_FLAGS}")
add_compile_options(${_rtc_deps_cxx})
# A unit compiled for another Eigen alignment does not link (see the header).
add_compile_options("SHELL:-include \"${CMAKE_CURRENT_LIST_DIR}/rtc_eigen_abi.h\"")
add_link_options(${_rtc_deps_link})
message(STATUS "Source-built dependencies: ${RTC_DEPS_VARIANT} (${RTC_DEPS_PREFIX})")

# The variant this package is built for, next to its CMake config.
set(_rtc_deps_marker "${CMAKE_CURRENT_BINARY_DIR}/rtc_deps_variant.cmake")
file(CONFIGURE OUTPUT "${_rtc_deps_marker}"
  CONTENT "set(_rtc_upstream_variant \"@RTC_DEPS_VARIANT@\")\n" @ONLY)
install(FILES "${_rtc_deps_marker}" DESTINATION "share/${PROJECT_NAME}/cmake")

# Runs at the end of the package's CMakeLists.txt, when every find_package() is
# done. A package without the marker holds no code of this workspace's C++.
function(rtc_deps_check_upstream)
  get_property(_found GLOBAL PROPERTY PACKAGES_FOUND)
  set(_other "")
  foreach(_pkg IN LISTS _found)
    if(_pkg AND EXISTS "${${_pkg}_DIR}/rtc_deps_variant.cmake")
      include("${${_pkg}_DIR}/rtc_deps_variant.cmake")
      if(NOT _rtc_upstream_variant STREQUAL "${RTC_DEPS_VARIANT}")
        list(APPEND _other "${_pkg} (${_rtc_upstream_variant})")
      endif()
    endif()
  endforeach()
  if(_other)
    list(REMOVE_DUPLICATES _other)
    list(JOIN _other ", " _other)
    message(FATAL_ERROR
      "${PROJECT_NAME} is being built for the '${RTC_DEPS_VARIANT}' dependencies, but these installed "
      "packages were built for others: ${_other}. Build them again first — ./build.sh without -p "
      "builds every package in order.")
  endif()
endfunction()
cmake_language(DEFER CALL rtc_deps_check_upstream)

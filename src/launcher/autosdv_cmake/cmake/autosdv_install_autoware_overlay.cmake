# autosdv_install_autoware_overlay()
#
# Install this package's files for an Autoware version other than the base one.
#
# The package's own tree (config/, launch/, ...) is written for the base version,
# 1.5.0, and is what a 1.5.0 workspace installs, alone. A file that must differ on
# another version lives under autoware/<version>/ at the same relative path, and
# is installed over the base file when the workspace is built against that
# version: AUTOWARE_VERSION, which every Autoware setup.bash exports. A file the
# base tree lacks is added. Each version has its own workspace (versions.yaml,
# workspace_suffix), so the choice is made once, at build time.
#
# Call it AFTER ament_auto_package() or the install() calls that install the base
# tree: both write the same destination and the later one wins. That holds with
# --symlink-install too, where ament replaces a link that points elsewhere.
#
# Fails the configure step when AUTOWARE_VERSION is unset, when it names a version
# that is neither the base nor has an overlay here, and when an overlay file sits
# in a top-level directory the base package does not have (nothing would find it).
set(AUTOSDV_AUTOWARE_BASE_VERSION "1.5.0")

macro(autosdv_install_autoware_overlay)
  set(_aw "$ENV{AUTOWARE_VERSION}")
  if(_aw STREQUAL "")
    message(FATAL_ERROR "AUTOWARE_VERSION is not set: source the selected Autoware "
      "(direnv, or scripts/env.sh) before building ${PROJECT_NAME}")
  endif()
  if(_aw STREQUAL AUTOSDV_AUTOWARE_BASE_VERSION)
    message(STATUS "${PROJECT_NAME}: Autoware ${_aw}, the base files")
  else()
    set(_overlay "${CMAKE_CURRENT_SOURCE_DIR}/autoware/${_aw}")
    if(NOT IS_DIRECTORY "${_overlay}")
      message(FATAL_ERROR "${PROJECT_NAME}: built for Autoware ${AUTOSDV_AUTOWARE_BASE_VERSION} "
        "and has no overlay for ${_aw} (${_overlay})")
    endif()
    file(GLOB _dirs RELATIVE "${_overlay}" "${_overlay}/*")
    foreach(_d ${_dirs})
      if(NOT IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/${_d}")
        message(FATAL_ERROR "${PROJECT_NAME}: autoware/${_aw}/${_d} has no ${_d}/ beside it in the package")
      endif()
    endforeach()
    install(DIRECTORY "${_overlay}/" DESTINATION share/${PROJECT_NAME})
    message(STATUS "${PROJECT_NAME}: Autoware ${_aw} overlay")
  endif()
endmacro()

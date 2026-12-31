# nlopt for the pairs ros2 branch on arm64 (runUAV.md section 21).
# pairs_uav_trajectory_generation asks find_package(nlopt) and links nlopt::nlopt. The PAIRS apt repository gives
# that package on amd64 only. Ubuntu's libnlopt-dev names it NLopt with the target NLopt::nlopt. Copy this file to
# /usr/local/lib/cmake/nlopt/nloptConfig.cmake inside the pairs container.
include(CMakeFindDependencyMacro)
find_dependency(NLopt CONFIG)
if(NOT TARGET nlopt::nlopt)
  add_library(nlopt::nlopt INTERFACE IMPORTED)
  set_target_properties(nlopt::nlopt PROPERTIES INTERFACE_LINK_LIBRARIES NLopt::nlopt)
endif()

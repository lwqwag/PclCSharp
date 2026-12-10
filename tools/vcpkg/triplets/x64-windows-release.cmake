# Release-only variant of the x64-windows triplet.
#
# The library and the CI builds only produce Release binaries, so the debug
# half of every dependency (and in particular the debug VTK build) is not
# needed. Skipping it halves the vcpkg build time and avoids the debug VTK
# build that fails on GitHub-hosted runners.
set(VCPKG_TARGET_ARCHITECTURE x64)
set(VCPKG_CRT_LINKAGE dynamic)
set(VCPKG_LIBRARY_LINKAGE dynamic)
set(VCPKG_BUILD_TYPE release)

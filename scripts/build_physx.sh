#!/usr/bin/env bash
# PhysX 5 for the bake-off (scripts/bake.sh): fetched into reference/physx
# (ignored by git; pinned below), built CPU-only as static libraries with
# its supported Windows toolchain, Visual Studio 2022, and the bake program
# bench/bake_physx.cpp linked against them into target/bake_physx.exe, and
# the articulation bench bench/articulation_physx.cpp into
# target/articulation_physx.exe, and the cylinder bench
# bench/cylinder_physx.cpp into target/cylinder_physx.exe, the impact
# scene bench/impact_physx.cpp into target/impact_physx.exe, and the
# ellipsoid bench bench/ellipsoid_physx.cpp into target/ellipsoid_physx.exe,
# the cone bench bench/cone_physx.cpp into target/cone_physx.exe, the
# custom convex wheels bench/custom_convex_physx.cpp into
# target/custom_convex_physx.exe, and the rounded box bench bench/rounded_box_physx.cpp into
# target/rounded_box_physx.exe, and the rounded rays bench
# bench/rounded_rays_physx.cpp into target/rounded_rays_physx.exe, and the
# static friction ramps bench/static_friction_physx.cpp into
# target/static_friction_physx.exe, and the contact modify pile
# bench/contact_modify_physx.cpp into target/contact_modify_physx.exe, and
# the speed caps bench/max_velocity_physx.cpp into
# target/max_velocity_physx.exe, and the contact force reports
# bench/contact_force_physx.cpp into target/contact_force_physx.exe, and
# the penetration queries bench/penetration_physx.cpp into
# target/penetration_physx.exe, the character controllers
# bench/character_physx.cpp into target/character_physx.exe, the voxel ground bench
# bench/triangle_source_physx.cpp into target/triangle_source_physx.exe,
# and the convex decomposition bench
# bench/decompose_vhacd.cpp with Blast's V-HACD sources (as Blast's premake
# compiles them: every source, no OpenMP, no OpenCL) into
# target/decompose_vhacd.exe.
# Windows only: PhysX does not support MinGW.
#
#   scripts/build_physx.sh
#
# PhysX: NVIDIA, C++, BSD-3-Clause.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
PHYSX_REF="${PHYSX_REF:-f87feb8}"
mkdir -p reference target
if [ ! -d reference/physx ]; then
    git clone -q https://github.com/NVIDIA-Omniverse/PhysX.git reference/physx
fi
if ! git -C reference/physx cat-file -e "$PHYSX_REF^{commit}" 2>/dev/null; then
    git -C reference/physx fetch -q origin
fi
git -C reference/physx checkout -q "$PHYSX_REF"

cmake -S reference/physx/physx -B reference/physx/out -G "Visual Studio 17 2022" -A x64 -DPHYSX_PRESET=vc17win64-cpu-only \
      -DPX_BUILDSNIPPETS=OFF -DPX_BUILDPVDRUNTIME=OFF -DPX_GENERATE_STATIC_LIBRARIES=ON \
      -DNV_USE_STATIC_WINCRT=ON -DNV_USE_DEBUG_WINCRT=OFF >/dev/null
cmake --build reference/physx/out --config Release --parallel 6 >/dev/null

# The bake program, with MSVC: vswhere finds Visual Studio, vcvars64 sets
# it up. Paths are Windows paths with forward slashes, which MSVC takes.
vswhere="/c/Program Files (x86)/Microsoft Visual Studio/Installer/vswhere.exe"
vs="$("$vswhere" -latest -version "[17.0,18.0)" -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath | tr -d '\r')"
vs="$(cygpath -m "$vs")"
px="$(cygpath -m "$root/reference/physx/physx")"
lib="$px/lib/bin/win.x86_64.vc143.mt/release"
obj="$(cygpath -m "$root/reference/physx/out/sdk_source_bin")"
vhacd="$(cygpath -m "$root/reference/physx/blast/source/sdk/extensions/authoring/VHACD")"
libs="$lib/PhysXExtensions_static_64.lib $lib/PhysX_static_64.lib $lib/PhysXPvdSDK_static_64.lib $lib/PhysXCommon_static_64.lib $lib/PhysXFoundation_static_64.lib"
for part in LowLevel LowLevelAABB LowLevelDynamics PhysXTask SceneQuery SimulationController; do
    libs="$libs $obj/$part.dir/release/$part.lib"
done
cat > target/build_bake_physx.bat <<BAT
@echo off
call "$vs/VC/Auxiliary/Build/vcvars64.bat" >nul
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/bake_physx.cpp /Fetarget/bake_physx.exe /Fotarget/ /link $libs
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/articulation_physx.cpp /Fetarget/articulation_physx.exe /Fotarget/ /link $libs
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/cylinder_physx.cpp /Fetarget/cylinder_physx.exe /Fotarget/ /link $libs
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/impact_physx.cpp /Fetarget/impact_physx.exe /Fotarget/ /link $libs
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/ellipsoid_physx.cpp /Fetarget/ellipsoid_physx.exe /Fotarget/ /link $libs
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/cone_physx.cpp /Fetarget/cone_physx.exe /Fotarget/ /link $libs
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/custom_convex_physx.cpp /Fetarget/custom_convex_physx.exe /Fotarget/ /link $libs
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/rounded_box_physx.cpp /Fetarget/rounded_box_physx.exe /Fotarget/ /link $libs
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/rounded_rays_physx.cpp /Fetarget/rounded_rays_physx.exe /Fotarget/ /link $libs
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/static_friction_physx.cpp /Fetarget/static_friction_physx.exe /Fotarget/ /link $libs
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/contact_modify_physx.cpp /Fetarget/contact_modify_physx.exe /Fotarget/ /link $libs
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/max_velocity_physx.cpp /Fetarget/max_velocity_physx.exe /Fotarget/ /link $libs
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/contact_force_physx.cpp /Fetarget/contact_force_physx.exe /Fotarget/ /link $libs
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/penetration_physx.cpp /Fetarget/penetration_physx.exe /Fotarget/ /link $libs
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/triangle_source_physx.cpp /Fetarget/triangle_source_physx.exe /Fotarget/ /link $libs
cl /nologo /O2 /MT /EHsc /DNDEBUG /DPX_PHYSX_STATIC_LIB /std:c++17 /I$px/include bench/character_physx.cpp /Fetarget/character_physx.exe /Fotarget/ /link $lib/PhysXCharacterKinematic_static_64.lib $libs
if not exist target\\vhacd mkdir target\\vhacd
cl /nologo /O2 /MT /EHsc /DNDEBUG /std:c++17 /I$vhacd/inc /I$vhacd/public bench/decompose_vhacd.cpp $vhacd/src/*.cpp /Fetarget/decompose_vhacd.exe /Fotarget/vhacd/
BAT
cmd //c "target\build_bake_physx.bat" >/dev/null
echo "physx built: $PHYSX_REF, target/bake_physx.exe, target/articulation_physx.exe"
